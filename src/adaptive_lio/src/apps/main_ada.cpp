#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gflags/gflags.h>
#include <glog/logging.h>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <pcl/common/transforms.h>
#include <tf2_ros/transform_broadcaster.h>
#include <yaml-cpp/yaml.h>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "apps/estimator_startup.h"
#include "apps/frontend_session_bridge.h"
#include "apps/imu_diagnostics.h"
#include "apps/imu_odom_output.h"
#include "common/utility.h"
#include "lio/lidarodom.h"
#include "preprocess/cloud_convert/cloud_convert2.h"
#include "scantext_module/Mapping.hpp"

DEFINE_string(config_file, "", "Path to adaptive_lio config YAML.");
DEFINE_string(trajectory_file, "", "Optional committed LiDAR posterior TUM trajectory.");
DEFINE_double(startup_elapsed_seconds, 0.0, "Startup time already spent before this launch attempt.");

#define DEBUG_FILE_DIR(name) (std::string(std::string(ROOT_DIR) + "Log/" + name))

namespace {

using Startup = zjloc::EstimatorStartup;

enum class FaultKind { None, Discontinuity, ProcessingFailure };

/// Tracks in-flight sensor/timer callbacks so reset drains them deterministically before
/// stopping or replacing estimator objects.
struct ActiveCallbackGuard {
    std::atomic<int>& counter;
    std::mutex& mutex;
    std::condition_variable& cv;
    bool active = false;

    ActiveCallbackGuard(std::atomic<int>& c, std::mutex& m, std::condition_variable& v,
                        const std::atomic<bool>& blocked, const std::atomic<bool>& resetting)
        : counter(c), mutex(m), cv(v) {
        counter.fetch_add(1, std::memory_order_seq_cst);
        if (!blocked.load(std::memory_order_seq_cst) && !resetting.load(std::memory_order_seq_cst)) {
            active = true;
        } else if (counter.fetch_sub(1, std::memory_order_seq_cst) == 1) {
            std::lock_guard<std::mutex> lk(mutex);
            cv.notify_all();
        }
    }

    ~ActiveCallbackGuard() {
        if (active && counter.fetch_sub(1, std::memory_order_seq_cst) == 1) {
            std::lock_guard<std::mutex> lk(mutex);
            cv.notify_all();
        }
    }

    explicit operator bool() const { return active; }
};

class AdaptiveLioApp {
public:
    AdaptiveLioApp(rclcpp::Node::SharedPtr node, const Startup::Clock::time_point process_started)
        : node_(std::move(node)), process_started_(process_started) {
        loadConfiguration();
        initScantext();
        setupPublishers();
        setupServices();
        initSession(true);
        setupSubscriptions();
        publishSession();
    }

    ~AdaptiveLioApp() { shutdown(); }

    int run() {
        const size_t executor_threads =
            std::max<size_t>(2, std::min<size_t>(4, std::thread::hardware_concurrency()));
        executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
            rclcpp::ExecutorOptions(), executor_threads);
        executor_->add_node(node_);

        imu_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        imu_executor_->add_callback_group(imu_callback_group_, node_->get_node_base_interface());

        lifecycle_timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(20),
            [this] { onLifecycleTick(); },
            control_callback_group_);

        std::thread imu_spin([this] {
            try {
                imu_executor_->spin();
            } catch (const std::exception& e) {
                LOG(ERROR) << "IMU executor failed: " << e.what();
                triggerFault("imu_executor", FaultKind::ProcessingFailure);
            }
        });

        executor_->spin();

        if (lifecycle_timer_) {
            lifecycle_timer_->cancel();
        }
        shutdown();

        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        if (imu_spin.joinable()) {
            imu_spin.join();
        }

        zjloc::common::Timer::PrintAll();
        zjloc::common::Timer::DumpIntoFile(DEBUG_FILE_DIR("log_time.txt"));
        std::cout << ANSI_COLOR_GREEN_BOLD << " out done. " << ANSI_COLOR_RESET << std::endl;

        if (imu_trace_.is_open()) {
            imu_trace_.flush();
        }
        if (posterior_trajectory_.is_open()) {
            posterior_trajectory_.flush();
        }

        LOG(INFO) << "All estimator and ROS owners released";
        if (!coordinated_reset_ && startup_ &&
            startup_->GetPhase() == Startup::Phase::StartupFault) {
            return Startup::kRetryStartupExitCode;
        }
        return standalone_failed_exit_ ? 1 : 0;
    }

private:
    void loadConfiguration() {
        const std::string param_config = node_->declare_parameter<std::string>("config_file", "");
        if (!param_config.empty()) {
            config_file_ = param_config;
        } else if (!FLAGS_config_file.empty()) {
            config_file_ = FLAGS_config_file;
        } else {
            const std::string workspace_cfg =
                std::string(ROOT_DIR) + "../../config/adaptive_lio.yaml";
            config_file_ = std::filesystem::exists(workspace_cfg)
                               ? workspace_cfg
                               : std::string(ROOT_DIR) + "config/mapping_m.yaml";
        }
        std::cout << ANSI_COLOR_GREEN << "config_file:" << config_file_ << ANSI_COLOR_RESET
                  << std::endl;

        yaml_cfg_ = YAML::LoadFile(config_file_);
        convert_ = std::make_unique<zjloc::CloudConvert2>();
        convert_->LoadFromYAML(config_file_);

        const std::string param_input_type = node_->declare_parameter<std::string>("input_type", "");
        if (param_input_type == "livox") {
            convert_->lidar_type_ = zjloc::CloudConvert2::LidarType::AVIA;
        } else if (param_input_type == "pointcloud2") {
            if (convert_->lidar_type_ == zjloc::CloudConvert2::LidarType::AVIA) {
                convert_->lidar_type_ = zjloc::CloudConvert2::LidarType::GENERIC_PC2;
            }
        } else if (!param_input_type.empty()) {
            throw std::invalid_argument("input_type must be '', 'livox', or 'pointcloud2'");
        }

        const auto common = yaml_cfg_["common"];
        if (!common) {
            throw std::runtime_error("Missing 'common' section in config YAML");
        }

        laser_topic_ = common["lid_topic"].as<std::string>();
        if (const auto aux_cfg = common["aux_lidar_topic"]) {
            aux_laser_topic_ = aux_cfg.as<std::string>();
        }
        imu_topic_ = common["imu_topic"].as<std::string>();
        gnorm_ = common["gnorm"].as<double>();

        const std::string param_lidar = node_->declare_parameter<std::string>("lidar_topic", "");
        if (!param_lidar.empty()) {
            laser_topic_ = param_lidar;
        }
        const std::string param_aux = node_->declare_parameter<std::string>("aux_lidar_topic", "");
        if (!param_aux.empty()) {
            aux_laser_topic_ = param_aux;
        }
        const std::string param_imu = node_->declare_parameter<std::string>("imu_topic", "");
        if (!param_imu.empty()) {
            imu_topic_ = param_imu;
        }
        const double param_gnorm = node_->declare_parameter<double>("gnorm", 0.0);
        if (param_gnorm > 0.0) {
            gnorm_ = param_gnorm;
        }
        if (!std::isfinite(gnorm_) || gnorm_ <= 0.0) {
            throw std::runtime_error("gnorm must be finite and positive");
        }

        odom_frame_ = node_->declare_parameter<std::string>("odom_frame", "odom");
        sensor_frame_ = node_->declare_parameter<std::string>("sensor_frame", "imu");
        if (odom_frame_.empty() || sensor_frame_.empty()) {
            throw std::invalid_argument("odom_frame and sensor_frame must not be empty");
        }

        body_frame_ = common["fusion_base_link_frame"]
                          ? common["fusion_base_link_frame"].as<std::string>()
                          : std::string("base_link");
        const std::string param_body = node_->declare_parameter<std::string>("body_frame", "");
        if (!param_body.empty()) {
            body_frame_ = param_body;
        }

        if (common["fusion_aft_to_base_xyzrpy"]) {
            const auto arr = common["fusion_aft_to_base_xyzrpy"].as<std::vector<double>>();
            if (arr.size() == 6) {
                aft_to_base_t_ = Eigen::Vector3d(arr[0], arr[1], arr[2]);
                aft_to_base_rpy_ = Eigen::Vector3d(arr[3], arr[4], arr[5]);
            }
        }
        if (common["fusion_max_path_poses"]) {
            fusion_max_path_poses_ = common["fusion_max_path_poses"].as<size_t>();
        }
        if (common["fusion_history_seconds"]) {
            fusion_history_seconds_ = common["fusion_history_seconds"].as<double>();
        }
        if (common["fusion_prediction_limit_s"]) {
            fusion_prediction_limit_s_ = common["fusion_prediction_limit_s"].as<double>();
        }
        if (common["fusion_tf_stale_limit_s"]) {
            fusion_tf_stale_limit_s_ = common["fusion_tf_stale_limit_s"].as<double>();
        }
        if (common["fusion_fault_stale_limit_s"]) {
            fusion_fault_stale_limit_s_ = common["fusion_fault_stale_limit_s"].as<double>();
        }
        if (common["imu_qos_depth"]) {
            imu_qos_depth_ = common["imu_qos_depth"].as<size_t>();
        }
        if (common["imu_qos_reliability"]) {
            imu_qos_reliability_ = common["imu_qos_reliability"].as<std::string>();
        }
        if (imu_qos_depth_ < 1) {
            throw std::runtime_error("common.imu_qos_depth must be >= 1");
        }
        if (imu_qos_reliability_ != "best_effort" && imu_qos_reliability_ != "reliable") {
            throw std::runtime_error("common.imu_qos_reliability must be 'reliable' or 'best_effort'");
        }

        startup_timeout_ = common["startup_timeout_seconds"]
                               ? common["startup_timeout_seconds"].as<double>()
                               : 10.0;
        startup_stable_ = common["imu_startup_stable_seconds"]
                              ? common["imu_startup_stable_seconds"].as<double>()
                              : 0.25;
        if (!std::isfinite(startup_timeout_) || startup_timeout_ <= 0.0 ||
            !std::isfinite(startup_stable_) || startup_stable_ < 0.0 ||
            startup_stable_ >= startup_timeout_ ||
            !std::isfinite(FLAGS_startup_elapsed_seconds) ||
            FLAGS_startup_elapsed_seconds < 0.0) {
            throw std::invalid_argument("Invalid startup timeout or IMU stability window");
        }
        if (startup_timeout_ - FLAGS_startup_elapsed_seconds <= 0.0) {
            throw std::runtime_error("Startup deadline elapsed before this attempt");
        }

        if (const auto iq = yaml_cfg_["imu_quality"]) {
            auto vector_option = [&](const char* key, Vec3d& out) {
                if (!iq[key]) {
                    return;
                }
                const auto values = iq[key].as<std::vector<double>>();
                if (values.size() != 3) {
                    throw std::runtime_error(std::string(key) + " must have three SI values");
                }
                out = Vec3d(values[0], values[1], values[2]);
            };
            vector_option("gyro_limit_rad_s", imu_quality_options_.gyro_limit);
            vector_option("accel_limit_m_s2", imu_quality_options_.accel_limit);
            if (iq["saturation_ratio"]) {
                imu_quality_options_.saturation_ratio = iq["saturation_ratio"].as<double>();
            }
            if (iq["max_gap_seconds"]) {
                imu_quality_options_.max_gap_seconds = iq["max_gap_seconds"].as<double>();
            }
            if (iq["hold_seconds"]) {
                imu_quality_options_.hold_seconds = iq["hold_seconds"].as<double>();
            }
            if (iq["noise_multiplier"]) {
                imu_quality_options_.noise_multiplier = iq["noise_multiplier"].as<double>();
            }
            if (iq["recovery_samples"]) {
                imu_quality_options_.recovery_samples = iq["recovery_samples"].as<int>();
            }
        }
        if (imu_quality_options_.gyro_limit.isZero() || imu_quality_options_.accel_limit.isZero()) {
            LOG(WARNING)
                << "IMU saturation limits unspecified for at least one sensor; configure actual SI ranges";
        }
        timestamp_recovery_wait_ = std::chrono::ceil<Startup::Clock::duration>(
            std::chrono::duration<double>(std::min(0.05, imu_quality_options_.max_gap_seconds)));

        publish_tf_ = node_->declare_parameter<bool>("publish_tf", true);
        publish_base_link_tf_ = node_->declare_parameter<bool>("publish_base_link_tf", true);
        frame_topic_ = node_->declare_parameter<std::string>("frame_topic", "/frontend/frame");
        prediction_topic_ =
            node_->declare_parameter<std::string>("prediction_topic", "/frontend/odometry");
        session_topic_ =
            node_->declare_parameter<std::string>("session_topic", "/frontend/session");
        reset_service_name_ =
            node_->declare_parameter<std::string>("reset_service", "/adaptive_lio/reset_internal");
        reset_mode_ = node_->declare_parameter<std::string>("reset_mode", "warm");
        if (reset_mode_ != "warm" && reset_mode_ != "cold") {
            throw std::invalid_argument("reset_mode must be 'warm' or 'cold'");
        }
        coordinated_reset_ = node_->declare_parameter<bool>("coordinated_reset", true);
        armed_.store(!node_->declare_parameter<bool>("wait_for_start", false));
        frontend_cloud_voxel_ = node_->declare_parameter<double>("frontend_cloud_voxel", 0.0);
        if (!std::isfinite(frontend_cloud_voxel_) || frontend_cloud_voxel_ < 0.0) {
            throw std::invalid_argument("frontend_cloud_voxel must be finite and >= 0");
        }

        if (const char* trace_path = std::getenv("ADAPTIVE_LIO_IMU_TRACE")) {
            if (*trace_path != '\0') {
                imu_trace_.open(trace_path);
            }
        }
        if (!FLAGS_trajectory_file.empty()) {
            posterior_trajectory_.open(FLAGS_trajectory_file);
            if (!posterior_trajectory_) {
                throw std::runtime_error("cannot open trajectory_file");
            }
            posterior_trajectory_ << std::setprecision(17);
        }

        sensor_callback_group_ =
            node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        imu_callback_group_ =
            node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
        control_callback_group_ =
            node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    }

    void initScantext() {
        scantext_mapping_ = std::make_shared<scantext::MappingCore>();
        scantext::SCParams scantext_params;
        try {
            if (yaml_cfg_["mapping_module"]) {
                scantext::MappingCore::Config cfg;
                const auto sc_cfg_node = yaml_cfg_["mapping_module"];
                if (sc_cfg_node["enable_mapping"]) {
                    cfg.enable_mapping = sc_cfg_node["enable_mapping"].as<bool>();
                }
                if (sc_cfg_node["keyframe_dist_thresh"]) {
                    cfg.keyframe_dist_thresh = sc_cfg_node["keyframe_dist_thresh"].as<double>();
                }
                if (sc_cfg_node["keyframe_angle_thresh"]) {
                    cfg.keyframe_angle_thresh = sc_cfg_node["keyframe_angle_thresh"].as<double>();
                }
                if (sc_cfg_node["map_save_path"]) {
                    cfg.map_save_path = sc_cfg_node["map_save_path"].as<std::string>();
                }
                if (sc_cfg_node["auto_save_interval"]) {
                    cfg.auto_save_interval = sc_cfg_node["auto_save_interval"].as<double>();
                }
                scantext_mapping_->setConfig(cfg);
                if (sc_cfg_node["scantext"]) {
                    const auto sc_node = sc_cfg_node["scantext"];
                    if (sc_node["num_ring"]) scantext_params.num_ring = sc_node["num_ring"].as<int>();
                    if (sc_node["num_sector"]) scantext_params.num_sector = sc_node["num_sector"].as<int>();
                    if (sc_node["max_radius"]) scantext_params.max_radius = sc_node["max_radius"].as<double>();
                    if (sc_node["lidar_height"]) scantext_params.lidar_height = sc_node["lidar_height"].as<double>();
                    if (sc_node["use_scpp"]) scantext_params.use_scpp = sc_node["use_scpp"].as<bool>();
                    if (sc_node["scpp_search_ratio"]) {
                        scantext_params.scpp_search_ratio = sc_node["scpp_search_ratio"].as<double>();
                    }
                    if (sc_node["cart_x_unit"]) scantext_params.cart_x_unit = sc_node["cart_x_unit"].as<double>();
                    if (sc_node["cart_y_unit"]) scantext_params.cart_y_unit = sc_node["cart_y_unit"].as<double>();
                    if (sc_node["cart_x_max"]) scantext_params.cart_x_max = sc_node["cart_x_max"].as<double>();
                    if (sc_node["cart_y_max"]) scantext_params.cart_y_max = sc_node["cart_y_max"].as<double>();
                }
                scantext_mapping_->setScanContextParams(scantext_params);
            }
        } catch (const std::exception& e) {
            std::cerr << "Error loading scantext configs: " << e.what() << std::endl;
        }
        sc_extractor_ = std::make_unique<scantext::ScanContext>(scantext_params);
        scantext_enabled_ = scantext_mapping_ && scantext_mapping_->getConfig().enable_mapping;
    }

    void setupPublishers() {
        pub_scan_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/livox/scan", rclcpp::SensorDataQoS().keep_last(1));
        pub_laser_odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom", 100);
        pub_lidar_odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom/lidar", 100);
        pub_odom_status_ = node_->create_publisher<std_msgs::msg::String>(
            "/odom/status", rclcpp::QoS(1).reliable().transient_local());
        pub_odom_path_ = node_->create_publisher<nav_msgs::msg::Path>("/odometry_path", 5);
        pub_vel_ = node_->create_publisher<std_msgs::msg::Float32>("/velocity", 1);
        pub_dist_ = node_->create_publisher<std_msgs::msg::Float32>("/move_dist", 1);

        pub_frontend_frame_ = node_->create_publisher<localization_interfaces::msg::FrontendFrame>(
            frame_topic_, rclcpp::QoS(64));
        pub_frontend_odom_ = node_->create_publisher<localization_interfaces::msg::FrontendOdometry>(
            prediction_topic_, rclcpp::QoS(200));
        pub_frontend_session_ =
            node_->create_publisher<localization_interfaces::msg::FrontendSession>(
                session_topic_, rclcpp::QoS(1).transient_local());

        if (publish_tf_) {
            tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(node_);
        }
    }

    void setupServices() {
        start_service_ = node_->create_service<std_srvs::srv::SetBool>(
            "/localization_start",
            [this](const std_srvs::srv::SetBool::Request::ConstSharedPtr req,
                   std_srvs::srv::SetBool::Response::SharedPtr res) {
                std::lock_guard<std::mutex> lk(control_mutex_);
                if (!req->data) {
                    res->success = false;
                    res->message = "start request requires data=true";
                    return;
                }
                if (stopped_by_service_ || session_failed_ || session_interrupted_) {
                    res->success = false;
                    res->message = "odometry is stopped; reset is required before starting";
                    return;
                }
                const bool was_armed = armed_.exchange(true);
                if (!was_armed && startup_) {
                    startup_->Reset(Startup::Clock::now() +
                                    std::chrono::duration<double>(startup_timeout_));
                }
                res->success = true;
                res->message =
                    was_armed ? "sensor input is already enabled" : "sensor input enabled";
                if (!was_armed) {
                    RCLCPP_INFO(node_->get_logger(), "%s", res->message.c_str());
                }
            },
            rclcpp::ServicesQoS(), control_callback_group_);

        stop_service_ = node_->create_service<std_srvs::srv::Trigger>(
            "stop",
            [this](const std_srvs::srv::Trigger::Request::ConstSharedPtr,
                   std_srvs::srv::Trigger::Response::SharedPtr res) {
                std::lock_guard<std::mutex> lk(control_mutex_);
                stopped_by_service_ = true;
                input_blocked_.store(true);
                stopSessionWorkers();
                res->success = !session_failed_;
                res->message =
                    session_failed_ ? "odometry stopped after an error" : "odometry stopped";
            },
            rclcpp::ServicesQoS(), control_callback_group_);

        reset_service_ = node_->create_service<localization_interfaces::srv::ResetFrontend>(
            reset_service_name_,
            [this](const localization_interfaces::srv::ResetFrontend::Request::SharedPtr req,
                   localization_interfaces::srv::ResetFrontend::Response::SharedPtr res) {
                handleResetService(*req, *res);
            },
            rclcpp::ServicesQoS(), control_callback_group_);

        save_map_srv_ = node_->create_service<std_srvs::srv::Trigger>(
            "save_map_service",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
                if (!scantext_mapping_ || !scantext_enabled_) {
                    res->success = false;
                    res->message = "scantext mapping_module is disabled";
                    return;
                }
                scantext_mapping_->saveMapAsync(scantext_mapping_->getConfig().map_save_path);
                res->success = true;
                res->message = "Map saving started asynchronously";
            },
            rclcpp::ServicesQoS(), control_callback_group_);
    }

    void setupSubscriptions() {
        rclcpp::SubscriptionOptions sensor_sub_options;
        sensor_sub_options.callback_group = sensor_callback_group_;

        if (convert_->lidar_type_ == zjloc::CloudConvert2::LidarType::AVIA) {
            sub_livox_ = node_->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                laser_topic_, 100,
                [this](const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) {
                    onLivoxCloud(msg);
                },
                sensor_sub_options);
        } else {
            sub_pc2_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
                laser_topic_, 100,
                [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
                    onStandardCloud(msg);
                },
                sensor_sub_options);
        }

        if (!aux_laser_topic_.empty()) {
            sub_aux_livox_ = node_->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                aux_laser_topic_, 100,
                [this](const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) {
                    onAuxLivoxCloud(msg);
                },
                sensor_sub_options);
        }

        timestamp_recovery_timer_ = node_->create_wall_timer(
            timestamp_recovery_wait_,
            [this] {
                ActiveCallbackGuard guard(active_callbacks_, drain_mutex_, drain_cv_,
                                          input_blocked_, resetting_);
                if (!guard) {
                    return;
                }
                if (timestamp_recovery_deadline_ &&
                    Startup::Clock::now() >= *timestamp_recovery_deadline_) {
                    expireTimestampRecovery(std::nullopt);
                }
            },
            imu_callback_group_);
        timestamp_recovery_timer_->cancel();

        rclcpp::SubscriptionOptions imu_sub_options;
        imu_sub_options.callback_group = imu_callback_group_;
        rclcpp::QoS imu_qos{rclcpp::KeepLast{imu_qos_depth_}};
        if (imu_qos_reliability_ == "best_effort") {
            imu_qos.best_effort();
        } else {
            imu_qos.reliable();
        }
        sub_imu_ = node_->create_subscription<sensor_msgs::msg::Imu>(
            imu_topic_, imu_qos,
            [this](const sensor_msgs::msg::Imu::ConstSharedPtr msg) { onImu(msg); },
            imu_sub_options);
    }

    std::shared_ptr<ImuOdomOutput> createImuOdomOutput(uint64_t epoch) {
        laser_odo_path_.poses.clear();
        auto out = std::make_shared<ImuOdomOutput>(
            laser_odo_path_, pub_laser_odom_, pub_odom_path_, node_->get_clock(),
            tf_broadcaster_.get(), odom_frame_, sensor_frame_);
        out->SetAftToBaseTransform(aft_to_base_t_, aft_to_base_rpy_);
        out->SetBaseLinkFrame(body_frame_);
        out->SetPublishBaseLinkTf(publish_base_link_tf_);
        out->SetStatusPublisher(pub_odom_status_);
        out->SetFrontendPredictionPublisher(
            pub_frontend_odom_, reset_cache_.frontendInstanceId(), epoch);
        out->SetMaxPathPoses(fusion_max_path_poses_);
        out->SetHistorySeconds(fusion_history_seconds_);
        out->SetPredictionLimit(fusion_prediction_limit_s_);
        out->SetTfStaleLimit(fusion_tf_stale_limit_s_);
        out->SetFaultStaleLimit(fusion_fault_stale_limit_s_);
        out->SetFaultCallback([this] { triggerFault("imu_odom_output", FaultKind::Discontinuity); });
        out->SetFirstPublishGuard([this] {
            return startup_ && startup_->BeginOutput(Startup::Clock::now());
        });
        return out;
    }

    void bindLioCallbacks(uint64_t epoch) {
        lio_->SetFaultCallback([this] { triggerFault("lio", FaultKind::Discontinuity); });
        lio_->SetStateCallback([this](const zjloc::LioStateUpdate& state) {
            if (state.has_lidar_correction && imu_odom_output_) {
                imu_odom_output_->OnState(state);
            }
            const auto projected =
                zjloc::ProjectOdometry(state.state, state.angular_velocity, state.gyro_measurement_variance);
            const auto& p = projected.pose.translation();
            const auto q = projected.pose.unit_quaternion();
            nav_msgs::msg::Odometry odom;
            odom.header.stamp = get_ros_time(state.state.nav.timestamp_);
            odom.header.frame_id = odom_frame_;
            odom.child_frame_id = sensor_frame_;
            odom.pose.pose.position.x = p.x();
            odom.pose.pose.position.y = p.y();
            odom.pose.pose.position.z = p.z();
            odom.pose.pose.orientation.x = q.x();
            odom.pose.pose.orientation.y = q.y();
            odom.pose.pose.orientation.z = q.z();
            odom.pose.pose.orientation.w = q.w();
            for (int r = 0; r < 6; ++r) {
                for (int c = 0; c < 6; ++c) {
                    odom.pose.covariance[static_cast<size_t>(r * 6 + c)] = projected.pose_cov(r, c);
                }
            }
            pub_lidar_odom_->publish(odom);
            if (posterior_trajectory_.is_open()) {
                posterior_trajectory_ << state.state.nav.timestamp_ << ' ' << p.x() << ' ' << p.y()
                                      << ' ' << p.z() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z()
                                      << ' ' << q.w() << '\n';
            }
        });

        lio_->SetFrontendFrameCallback([this, epoch](const zjloc::FrontendFrameData& data) {
            if (epoch != epoch_.load(std::memory_order_acquire) || !pub_frontend_frame_) {
                return;
            }
            const uint64_t seq = frame_sequence_.fetch_add(1, std::memory_order_relaxed) + 1;
            const auto msg = zjloc::MakeFrontendFrameMsg(
                reset_cache_.frontendInstanceId(), epoch, seq, data, odom_frame_, sensor_frame_,
                frontend_cloud_voxel_);
            pub_frontend_frame_->publish(msg);
        });

        lio_->setFunc(
            std::function<bool(std::string&, zjloc::CloudPtr&, double)>(
                [this](std::string& topic_name, zjloc::CloudPtr& cloud, double time) {
                    if (topic_name != "laser" || pub_scan_->get_subscription_count() == 0) {
                        return true;
                    }
                    {
                        std::lock_guard<std::mutex> lock(scan_publish_queue_mutex_);
                        if (scan_publish_queue_.size() >= 2) {
                            scan_publish_queue_.pop_front();
                        }
                        scan_publish_queue_.push_back({cloud, time});
                    }
                    scan_publish_queue_cv_.notify_one();
                    return true;
                }));

        lio_->setFunc(
            std::function<bool(std::string&, double, double)>(
                [this](std::string& topic_name, double time1, double) {
                    std_msgs::msg::Float32 val;
                    val.data = static_cast<float>(time1);
                    if (topic_name == "velocity") {
                        pub_vel_->publish(val);
                    } else {
                        pub_dist_->publish(val);
                    }
                    return true;
                }));

        if (scantext_enabled_) {
            lio_->setFunc(
                std::function<bool(const zjloc::CloudPtr&, const SE3&, double)>(
                    [this](const zjloc::CloudPtr& points_world, const SE3& pose, double time) {
                        if (!scantext_mapping_ || !points_world ||
                            !scantext_mapping_->getConfig().enable_mapping) {
                            return true;
                        }
                        Eigen::Isometry3d eigen_pose = Eigen::Isometry3d::Identity();
                        eigen_pose.linear() = pose.rotationMatrix();
                        eigen_pose.translation() = pose.translation();

                        const double dist_th =
                            scantext_mapping_->getConfig().keyframe_dist_thresh > 1e-6
                                ? scantext_mapping_->getConfig().keyframe_dist_thresh
                                : 1.0;
                        const double ang_th =
                            scantext_mapping_->getConfig().keyframe_angle_thresh > 1e-6
                                ? scantext_mapping_->getConfig().keyframe_angle_thresh
                                : 0.2;
                        const double time_th = 1.0;

                        bool do_sc = !has_last_sc_;
                        if (!do_sc) {
                            const Eigen::Isometry3d delta = last_sc_pose_.inverse() * eigen_pose;
                            const double dist = delta.translation().norm();
                            const double ang = Eigen::AngleAxisd(delta.rotation()).angle();
                            const double dt = time - last_sc_time_;
                            do_sc = (dist >= dist_th) || (ang >= ang_th) || (dt >= time_th);
                        }
                        if (!do_sc) {
                            return true;
                        }
                        has_last_sc_ = true;
                        last_sc_pose_ = eigen_pose;
                        last_sc_time_ = time;

                        auto cloud_local = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
                        if (!points_world->empty()) {
                            const Eigen::Matrix4f t_imu_world =
                                eigen_pose.matrix().cast<float>().inverse();
                            pcl::transformPointCloud(*points_world, *cloud_local, t_imu_world);
                        }
                        auto sc = sc_extractor_->makeScanContext(*cloud_local);
                        auto rk = sc_extractor_->makeRingKey(sc);
                        constexpr size_t kMaxDsPts = 2000;
                        auto cloud_ds = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
                        if (!cloud_local->empty()) {
                            cloud_ds->reserve(std::min(cloud_local->size(), kMaxDsPts));
                            const size_t step =
                                std::max<size_t>(1, cloud_local->size() / kMaxDsPts);
                            for (size_t i = 0; i < cloud_local->size(); i += step) {
                                cloud_ds->push_back(cloud_local->points[i]);
                            }
                        }
                        {
                            std::lock_guard<std::mutex> lock(scantext_queue_mutex_);
                            if (scantext_queue_.size() < 5) {
                                scantext_queue_.push({sc, rk, cloud_ds, eigen_pose, time});
                            }
                        }
                        scantext_queue_cv_.notify_one();
                        return true;
                    }));
        }
    }

    void startAuxiliaryWorkers() {
        {
            std::lock_guard<std::mutex> lk(scan_publish_queue_mutex_);
            stop_scan_publish_thread_ = false;
            scan_publish_queue_.clear();
        }
        scan_publish_worker_ = std::thread([this] {
            while (true) {
                ScanPublishTask task;
                {
                    std::unique_lock<std::mutex> lock(scan_publish_queue_mutex_);
                    scan_publish_queue_cv_.wait(lock, [this] {
                        return stop_scan_publish_thread_ || !scan_publish_queue_.empty();
                    });
                    if (stop_scan_publish_thread_ && scan_publish_queue_.empty()) {
                        break;
                    }
                    task = std::move(scan_publish_queue_.front());
                    scan_publish_queue_.pop_front();
                }
                if (!task.cloud) {
                    continue;
                }
                sensor_msgs::msg::PointCloud2 cloud_output;
                pcl::toROSMsg(*task.cloud, cloud_output);
                cloud_output.header.stamp = get_ros_time(task.time);
                cloud_output.header.frame_id = odom_frame_;
                pub_scan_->publish(cloud_output);
            }
        });

        if (scantext_enabled_) {
            {
                std::lock_guard<std::mutex> lk(scantext_queue_mutex_);
                stop_scantext_thread_ = false;
                while (!scantext_queue_.empty()) {
                    scantext_queue_.pop();
                }
            }
            scantext_worker_ = std::thread([this] {
                while (true) {
                    ScantextTask task;
                    {
                        std::unique_lock<std::mutex> lock(scantext_queue_mutex_);
                        scantext_queue_cv_.wait(lock, [this] {
                            return !scantext_queue_.empty() || stop_scantext_thread_;
                        });
                        if (stop_scantext_thread_ && scantext_queue_.empty()) {
                            break;
                        }
                        task = scantext_queue_.front();
                        scantext_queue_.pop();
                    }
                    if (scantext_mapping_ && scantext_mapping_->getConfig().enable_mapping) {
                        std::shared_ptr<scantext::KeyFrame> new_kf;
                        scantext_mapping_->addFrameWithSC(
                            task.cloud_ds, task.odom_pose, task.time, task.sc, task.rk, &new_kf);
                    }
                }
            });
        }
    }

    void startEstimatorWorkers() {
        startAuxiliaryWorkers();
        imu_odom_output_->Start();
        measurement_thread_ = std::thread([this] {
            try {
                lio_->run();
            } catch (const std::exception& e) {
                LOG(ERROR) << "LIO worker failed: " << e.what();
                triggerFault("lio_worker_exception", FaultKind::ProcessingFailure);
            }
        });
    }

    void stopSessionWorkers() {
        if (lio_) {
            lio_->RequestStop();
        }
        if (measurement_thread_.joinable()) {
            measurement_thread_.join();
        }
        if (imu_odom_output_) {
            imu_odom_output_->Stop();
        }
        {
            std::lock_guard<std::mutex> lk(scantext_queue_mutex_);
            stop_scantext_thread_ = true;
        }
        scantext_queue_cv_.notify_all();
        if (scantext_worker_.joinable()) {
            scantext_worker_.join();
        }
        {
            std::lock_guard<std::mutex> lk(scan_publish_queue_mutex_);
            stop_scan_publish_thread_ = true;
        }
        scan_publish_queue_cv_.notify_all();
        if (scan_publish_worker_.joinable()) {
            scan_publish_worker_.join();
        }
    }

    void teardownSessionObjects() {
        stopSessionWorkers();
        if (lio_) {
            lio_->SetStateCallback({});
            lio_->SetFrontendFrameCallback({});
            lio_->SetFaultCallback({});
            lio_->setFunc(std::function<bool(std::string&, zjloc::CloudPtr&, double)>{});
            lio_->setFunc(std::function<bool(std::string&, double, double)>{});
            lio_->setFunc(std::function<bool(const zjloc::CloudPtr&, const SE3&, double)>{});
        }
        if (imu_odom_output_) {
            imu_odom_output_->SetFaultCallback({});
            imu_odom_output_->SetFirstPublishGuard({});
            imu_odom_output_.reset();
        }
        lio_.reset();
    }

    void resetImuGateState() {
        imu_quality_gate_ = std::make_unique<zjloc::ImuQualityGate>(imu_quality_options_);
        startup_imu_ = std::make_unique<zjloc::StartupImuWindow>(
            startup_stable_, imu_quality_options_.max_gap_seconds);
        first_forwarded_imu_stamp_.store(std::numeric_limits<double>::infinity());
        timestamp_recovery_deadline_.reset();
        if (timestamp_recovery_timer_) {
            timestamp_recovery_timer_->cancel();
        }
        last_raw_imu_stamp_ = std::numeric_limits<double>::quiet_NaN();
        last_raw_imu_receive_time_.reset();
        consecutive_imu_drops_ = 0;
        isolated_imu_ = zjloc::ImuDiagnosticSample{};
    }

    void initSession(bool initial_startup) {
        const uint64_t current_epoch = epoch_.load();
        const auto now = Startup::Clock::now();
        const double budget =
            initial_startup ? (startup_timeout_ - FLAGS_startup_elapsed_seconds) : startup_timeout_;
        const auto deadline = (initial_startup ? process_started_ : now) +
                              std::chrono::duration<double>(budget);
        if (!startup_) {
            startup_ = std::make_unique<Startup>(deadline);
        } else {
            startup_->Reset(deadline);
        }

        resetImuGateState();
        has_last_sc_ = false;
        last_sc_pose_.setIdentity();
        last_sc_time_ = 0.0;
        frame_sequence_.store(0);
        {
            std::lock_guard<std::mutex> lk(fault_mutex_);
            pending_fault_ = FaultKind::None;
            fault_pending_.store(false);
        }

        lio_ = std::make_unique<zjloc::lidarodom_m>();
        if (!lio_->init(config_file_)) {
            throw std::runtime_error("Failed to initialize Adaptive-LIO estimator");
        }
        imu_odom_output_ = createImuOdomOutput(current_epoch);
        bindLioCallbacks(current_epoch);

        session_interrupted_ = false;
        session_failed_ = false;
        stopped_by_service_ = false;
        input_blocked_.store(false);
        startEstimatorWorkers();
    }

    void drainCallbacksAndBlock() {
        input_blocked_.store(true, std::memory_order_seq_cst);
        std::unique_lock<std::mutex> lk(drain_mutex_);
        drain_cv_.wait(lk, [this] { return active_callbacks_.load(std::memory_order_seq_cst) == 0; });
    }

    void triggerFault(const char* source, FaultKind kind) {
        if (fault_shutting_down_.load()) {
            return;
        }
        {
            std::lock_guard<std::mutex> lk(fault_mutex_);
            if (kind == FaultKind::ProcessingFailure || pending_fault_ == FaultKind::None) {
                pending_fault_ = kind;
            }
            fault_pending_.store(true);
        }
        input_blocked_.store(true);
        if (startup_ && startup_->Fail(Startup::Clock::now())) {
            const auto phase = startup_->GetPhase();
            LOG(ERROR) << "Adaptive-LIO fault from " << source << ", "
                       << (phase == Startup::Phase::RuntimeFault
                               ? "odometry origin already in use"
                               : phase == Startup::Phase::TimedOut
                                     ? "startup deadline elapsed"
                                     : "before first odometry output");
        }
        if (lio_) {
            lio_->RequestStop();
        }
        if (imu_odom_output_) {
            imu_odom_output_->Fail();
        }
    }

    void onLifecycleTick() {
        if (armed_.load() && !stopped_by_service_ && !session_interrupted_ && !session_failed_ &&
            startup_ && startup_->Expire(Startup::Clock::now())) {
            LOG(ERROR) << "Adaptive-LIO startup timed out waiting for "
                       << (std::isfinite(first_forwarded_imu_stamp_.load())
                               ? "static IMU initialization and the first fresh LiDAR-corrected odometry"
                               : "a stable IMU stream");
            triggerFault("startup_timeout", FaultKind::Discontinuity);
        }

        if (!fault_pending_.load()) {
            return;
        }

        std::unique_lock<std::mutex> lock(control_mutex_, std::try_to_lock);
        if (!lock.owns_lock()) {
            return;
        }
        if (!fault_pending_.exchange(false)) {
            return;
        }
        FaultKind kind = FaultKind::Discontinuity;
        {
            std::lock_guard<std::mutex> flk(fault_mutex_);
            kind = pending_fault_;
        }

        drainCallbacksAndBlock();
        stopSessionWorkers();

        if (stopped_by_service_) {
            return;
        }

        const auto phase = startup_ ? startup_->GetPhase() : Startup::Phase::StartupFault;
        if (!coordinated_reset_) {
            standalone_failed_exit_ = true;
            if (executor_) {
                executor_->cancel();
            }
            return;
        }

        if (kind == FaultKind::ProcessingFailure) {
            session_failed_ = true;
            session_interrupted_ = false;
            publishSession();
            return;
        }

        if (phase == Startup::Phase::StartupFault || phase == Startup::Phase::TimedOut) {
            RCLCPP_WARN(node_->get_logger(),
                        "Startup interrupted in epoch %lu; retrying clean internal session",
                        static_cast<unsigned long>(epoch_.load()));
            teardownSessionObjects();
            initSession(false);
            publishSession();
            return;
        }

        // Runtime discontinuity: keep process alive and ask backend for coordinated cold reset.
        session_interrupted_ = true;
        session_failed_ = false;
        publishSession();
    }

    void publishSession() {
        if (!pub_frontend_session_) {
            return;
        }
        localization_interfaces::msg::FrontendSession msg;
        msg.instance_id = reset_cache_.frontendInstanceId();
        msg.epoch = epoch_.load();
        msg.reset_required = session_interrupted_;
        msg.failed = session_failed_;
        try {
            pub_frontend_session_->publish(msg);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(node_->get_logger(), "session notification failed: %s", e.what());
        }
    }

    void handleResetService(
        const localization_interfaces::srv::ResetFrontend::Request& request,
        localization_interfaces::srv::ResetFrontend::Response& response) {
        using Cache = localization_interfaces::ResetTransactionCache;
        using Response = localization_interfaces::srv::ResetFrontend::Response;

        std::lock_guard<std::mutex> lock(control_mutex_);
        if (reset_cache_.begin(request, &response) != Cache::BeginResult::Execute) {
            return;
        }

        bool touched = false;
        try {
            const uint64_t current_epoch = epoch_.load();
            if (request.target_epoch <= current_epoch) {
                reset_cache_.finish(request, Response::REJECTED,
                                    "target_epoch must advance", &response);
                return;
            }

            {
                std::lock_guard<std::mutex> slk(stage_mutex_);
                staged_imu_.clear();
                resetting_.store(true, std::memory_order_seq_cst);
            }

            // Drain any in-flight sensor/timer callbacks before touching session workers.
            {
                std::unique_lock<std::mutex> dlk(drain_mutex_);
                drain_cv_.wait(dlk, [this] {
                    return active_callbacks_.load(std::memory_order_seq_cst) == 0;
                });
            }

            touched = true;
            stopSessionWorkers();

            const bool can_attempt_warm =
                reset_mode_ == "warm" && !stopped_by_service_ && !session_interrupted_ &&
                !session_failed_ && !fault_pending_.load() &&
                imu_quality_gate_ && !imu_quality_gate_->Faulted() &&
                lio_ && lio_->CanWarmReset();

            bool warm_done = false;
            Response result;
            result.outcome = Response::COMPLETED;

            if (can_attempt_warm) {
                zjloc::WarmResetResult warm;
                IMUPtr anchor_imu;
                std::vector<IMUPtr> remaining_imus;
                if (lio_->ExecuteWarmReset(&warm, &anchor_imu, &remaining_imus)) {
                    const double max_gap = imu_quality_options_.max_gap_seconds;
                    bool gap_ok = true;
                    {
                        std::lock_guard<std::mutex> slk(stage_mutex_);
                        double prev_ts = anchor_imu->timestamp_;
                        if (!remaining_imus.empty()) {
                            gap_ok = (remaining_imus.front()->timestamp_ - prev_ts) <=
                                     max_gap + 1e-12;
                            prev_ts = remaining_imus.back()->timestamp_;
                        }
                        if (gap_ok && !staged_imu_.empty()) {
                            gap_ok = (staged_imu_.front()->timestamp_ - prev_ts) <=
                                     max_gap + 1e-12;
                        }
                    }

                    if (gap_ok) {
                        const uint64_t next_epoch = request.target_epoch;
                        epoch_.store(next_epoch, std::memory_order_release);
                        frame_sequence_.store(0);
                        startup_->MarkRunning();

                        if (imu_odom_output_) {
                            imu_odom_output_->SetFaultCallback({});
                            imu_odom_output_->SetFirstPublishGuard({});
                            imu_odom_output_.reset();
                        }
                        imu_odom_output_ = createImuOdomOutput(next_epoch);

                        zjloc::LioStateUpdate seed_update;
                        seed_update.state = warm.current;
                        seed_update.sequence = 1;
                        seed_update.last_accepted_lidar_stamp = warm.current.nav.timestamp_;
                        seed_update.gyro_measurement_variance = lio_->GyroMeasurementVariance();
                        seed_update.has_lidar_correction = true;
                        seed_update.angular_velocity =
                            anchor_imu->gyro_ - warm.current.nav.bg_;
                        imu_odom_output_->SetWarmSeed(seed_update, *anchor_imu);

                        for (const auto& imu : remaining_imus) {
                            imu_odom_output_->OnImu(imu);
                        }

                        lio_->SetFrontendFrameCallback(
                            [this, next_epoch](const zjloc::FrontendFrameData& data) {
                                if (next_epoch != epoch_.load(std::memory_order_acquire) ||
                                    !pub_frontend_frame_) {
                                    return;
                                }
                                const uint64_t seq =
                                    frame_sequence_.fetch_add(1, std::memory_order_relaxed) + 1;
                                const auto msg = zjloc::MakeFrontendFrameMsg(
                                    reset_cache_.frontendInstanceId(), next_epoch, seq, data,
                                    odom_frame_, sensor_frame_, frontend_cloud_voxel_);
                                pub_frontend_frame_->publish(msg);
                            });

                        lio_->ClearStop();
                        startEstimatorWorkers();
                        zjloc::FillWarmResetBoundary(result, current_epoch, warm);
                        result.message =
                            "Adaptive-LIO warm reset; velocity, gravity and biases preserved in the new odom frame";

                        // Replay staged IMUs arrived during reset before re-opening live ingress.
                        {
                            std::lock_guard<std::mutex> slk(stage_mutex_);
                            for (const auto& staged : staged_imu_) {
                                if (!staged) {
                                    continue;
                                }
                                const auto decision = imu_quality_gate_->Process(*staged, false);
                                if (decision == zjloc::ImuQualityGate::Decision::Fault) {
                                    const bool time_fault =
                                        (staged->quality_.reasons & zjloc::ImuQuality::TimeFault) != 0;
                                    triggerFault(time_fault ? "staged_imu_time_fault"
                                                            : "staged_imu_quality_fault",
                                                 time_fault ? FaultKind::Discontinuity
                                                            : FaultKind::ProcessingFailure);
                                    break;
                                }
                                if (decision == zjloc::ImuQualityGate::Decision::Forward) {
                                    if (imu_odom_output_) {
                                        imu_odom_output_->TraceIngress(staged->timestamp_);
                                        imu_odom_output_->OnImu(staged);
                                    }
                                    lio_->pushData(staged);
                                }
                            }
                            staged_imu_.clear();
                            resetting_.store(false, std::memory_order_seq_cst);
                        }
                        warm_done = true;
                    }
                }
            }

            if (!warm_done) {
                {
                    std::lock_guard<std::mutex> slk(stage_mutex_);
                    staged_imu_.clear();
                }
                teardownSessionObjects();
                epoch_.store(request.target_epoch, std::memory_order_release);
                initSession(false);
                resetting_.store(false, std::memory_order_seq_cst);
                result.has_boundary = false;
                result.message = "Adaptive-LIO cold-start session activated";
            }

            reset_cache_.finish(request, std::move(result), &response);
            publishSession();
        } catch (const std::exception& e) {
            {
                std::lock_guard<std::mutex> slk(stage_mutex_);
                staged_imu_.clear();
                resetting_.store(false, std::memory_order_seq_cst);
            }
            if (touched) {
                epoch_.store(request.target_epoch, std::memory_order_release);
                session_interrupted_ = false;
                session_failed_ = true;
                input_blocked_.store(true);
                teardownSessionObjects();
            }
            reset_cache_.finish(
                request, touched ? Response::INDETERMINATE : Response::REJECTED, e.what(),
                &response);
            if (touched) {
                publishSession();
            }
        }
    }

    std::string imuDiagnosticPhase(Startup::Phase phase) const {
        switch (phase) {
            case Startup::Phase::Starting:
                return std::isfinite(first_forwarded_imu_stamp_.load())
                           ? "STARTUP_ESTIMATOR"
                           : "STARTUP_IMU_WINDOW";
            case Startup::Phase::Running:
                return "RUNNING";
            case Startup::Phase::StartupFault:
                return "STARTUP_FAULT";
            case Startup::Phase::RuntimeFault:
                return "RUNTIME_FAULT";
            case Startup::Phase::TimedOut:
                return "STARTUP_TIMEOUT";
        }
        return "UNKNOWN";
    }

    std::string formatImuDiagnostic(const zjloc::ImuDiagnosticSample& sample,
                                    Startup::Phase phase) const {
        return std::string(" phase=") + imuDiagnosticPhase(phase) + ' ' +
               sample.Format(imu_quality_options_.max_gap_seconds);
    }

    void clearTimestampRecovery() {
        timestamp_recovery_deadline_.reset();
        if (timestamp_recovery_timer_) {
            timestamp_recovery_timer_->cancel();
        }
    }

    void expireTimestampRecovery(std::optional<double> late_stamp) {
        clearTimestampRecovery();
        auto diagnostic = isolated_imu_;
        diagnostic.consecutive_drops = consecutive_imu_drops_;
        const double recovery_wait_ms =
            std::chrono::duration<double, std::milli>(timestamp_recovery_wait_).count();
        const auto phase = startup_ ? startup_->GetPhase() : Startup::Phase::Starting;
        LOG(ERROR) << "IMU time outlier was not followed by a continuous sample before the deadline"
                   << " [IMU_TIME_FAULT]" << formatImuDiagnostic(diagnostic, phase)
                   << " action=FAULT trigger=RECOVERY_TIMEOUT recovery_wait_ms=" << recovery_wait_ms
                   << " deadline_source=" << (late_stamp ? "IMU_CALLBACK" : "TIMER")
                   << std::fixed << std::setprecision(9)
                   << " last_seen_raw_stamp=" << late_stamp.value_or(last_raw_imu_stamp_);
        triggerFault("imu_time_recovery_timeout", FaultKind::Discontinuity);
    }

    bool lidarInputReady(const std_msgs::msg::Header& header) const {
        const double stamp = header.stamp.sec + header.stamp.nanosec * 1e-9;
        return armed_.load() && !input_blocked_.load() && !resetting_.load() &&
               startup_ && !startup_->Failed() &&
               stamp >= first_forwarded_imu_stamp_.load();
    }

    void onLivoxCloud(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& msg) {
        ActiveCallbackGuard guard(active_callbacks_, drain_mutex_, drain_cv_,
                                  input_blocked_, resetting_);
        if (!guard || !lidarInputReady(msg->header)) {
            return;
        }
        try {
            if (msg->point_num != msg->points.size()) {
                throw std::invalid_argument("Livox point_num does not match points array size");
            }
            const auto ingress_time = std::chrono::steady_clock::now();
            std::vector<std::vector<point3D>> cloud_vec;
            std::vector<double> t_out;
            zjloc::common::Timer::Evaluate(
                [&] { convert_->Process(msg, cloud_vec, t_out, false); }, "laser convert");
            if (cloud_vec.empty() || t_out.empty()) {
                return;
            }
            const size_t segment_count = std::min(cloud_vec.size(), t_out.size());
            const double msg_stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
            for (size_t i = 0; i < segment_count; ++i) {
                auto& cloud_out = cloud_vec[i];
                zjloc::common::Timer::Evaluate(
                    [&] { random_voxel_sampling(cloud_out, 0.01); }, "laser ds");
                lio_->pushData(std::move(cloud_out),
                               std::make_pair(msg_stamp + t_out[i] - t_out[0], t_out[0]),
                               false, ingress_time);
            }
        } catch (const std::exception& e) {
            LOG(ERROR) << "Livox input failed: " << e.what();
            triggerFault("livox_input", FaultKind::ProcessingFailure);
        }
    }

    void onAuxLivoxCloud(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& msg) {
        ActiveCallbackGuard guard(active_callbacks_, drain_mutex_, drain_cv_,
                                  input_blocked_, resetting_);
        if (!guard || !lidarInputReady(msg->header)) {
            return;
        }
        try {
            std::vector<std::vector<point3D>> cloud_vec;
            std::vector<double> t_out;
            zjloc::common::Timer::Evaluate(
                [&] { convert_->Process(msg, cloud_vec, t_out, true); }, "laser convert");
            if (cloud_vec.empty() || t_out.empty()) {
                return;
            }
            auto& cloud_out = cloud_vec[0];
            zjloc::common::Timer::Evaluate(
                [&] { random_voxel_sampling(cloud_out, 0.01); }, "laser ds");
            const double msg_stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
            lio_->pushData(std::move(cloud_out), std::make_pair(msg_stamp, t_out[0]), true);
        } catch (const std::exception& e) {
            LOG(ERROR) << "Aux Livox input failed: " << e.what();
            triggerFault("aux_livox_input", FaultKind::ProcessingFailure);
        }
    }

    void onStandardCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
        ActiveCallbackGuard guard(active_callbacks_, drain_mutex_, drain_cv_,
                                  input_blocked_, resetting_);
        if (!guard || !lidarInputReady(msg->header)) {
            return;
        }
        try {
            const auto ingress_time = std::chrono::steady_clock::now();
            std::vector<std::vector<point3D>> cloud_vec;
            std::vector<double> t_out;
            zjloc::common::Timer::Evaluate(
                [&] { convert_->Process(msg, cloud_vec, t_out); }, "laser convert");
            const size_t segment_count = std::min(cloud_vec.size(), t_out.size());
            const double msg_stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
            for (size_t i = 0; i < segment_count; ++i) {
                auto& cloud_out = cloud_vec[i];
                const double sample_size = lio_->getIndex() < 30 ? 0.02 : 0.1;
                zjloc::common::Timer::Evaluate(
                    [&] { random_voxel_sampling(cloud_out, sample_size); }, "laser ds");
                lio_->pushData(std::move(cloud_out),
                               std::make_pair(msg_stamp + t_out[i] - t_out[0], t_out[0]),
                               false, ingress_time);
            }
        } catch (const std::exception& e) {
            LOG(ERROR) << "PointCloud2 input failed: " << e.what();
            triggerFault("pointcloud2_input", FaultKind::ProcessingFailure);
        }
    }

    void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
        if (!armed_.load()) {
            return;
        }
        if (resetting_.load(std::memory_order_seq_cst)) {
            std::lock_guard<std::mutex> slk(stage_mutex_);
            if (resetting_.load(std::memory_order_seq_cst) && !input_blocked_.load()) {
                const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
                if (staged_imu_.size() < 2000) {
                    staged_imu_.push_back(std::make_shared<zjloc::IMU>(
                        stamp,
                        Vec3d(msg->angular_velocity.x, msg->angular_velocity.y,
                              msg->angular_velocity.z),
                        Vec3d(msg->linear_acceleration.x, msg->linear_acceleration.y,
                              msg->linear_acceleration.z) *
                            gnorm_));
                }
                return;
            }
        }

        ActiveCallbackGuard guard(active_callbacks_, drain_mutex_, drain_cv_,
                                  input_blocked_, resetting_);
        if (!guard || !startup_ || startup_->Failed()) {
            return;
        }

        const auto received = Startup::Clock::now();
        const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        if (timestamp_recovery_deadline_ && received >= *timestamp_recovery_deadline_) {
            expireTimestampRecovery(stamp);
            return;
        }

        zjloc::ImuDiagnosticSample diagnostic;
        diagnostic.raw_stamp = stamp;
        diagnostic.last_raw_stamp = last_raw_imu_stamp_;
        diagnostic.last_accepted_stamp = imu_quality_gate_->LastAcceptedStamp();
        if (last_raw_imu_receive_time_) {
            diagnostic.receive_dt_ms =
                std::chrono::duration<double, std::milli>(received - *last_raw_imu_receive_time_)
                    .count();
        }
        last_raw_imu_stamp_ = stamp;
        last_raw_imu_receive_time_ = received;
        if (imu_odom_output_) {
            imu_odom_output_->TraceIngress(stamp);
        }

        IMUPtr imu = std::make_shared<zjloc::IMU>(
            stamp,
            Vec3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z),
            Vec3d(msg->linear_acceleration.x, msg->linear_acceleration.y,
                  msg->linear_acceleration.z) *
                gnorm_);

        const auto phase_at_check = startup_->GetPhase();
        const bool probe_time_outlier =
            phase_at_check == Startup::Phase::Running && !timestamp_recovery_deadline_;
        const auto decision = imu_quality_gate_->Process(*imu, probe_time_outlier);
        const bool waiting_for_imu = !std::isfinite(first_forwarded_imu_stamp_.load());

        if (decision == zjloc::ImuQualityGate::Decision::Forward) {
            diagnostic.consecutive_drops = consecutive_imu_drops_;
            consecutive_imu_drops_ = 0;
        } else {
            diagnostic.consecutive_drops = ++consecutive_imu_drops_;
        }
        diagnostic.RecordQuality(imu->quality_);

        const auto diagnostic_fields = [&] {
            return formatImuDiagnostic(diagnostic, phase_at_check);
        };
        if (imu_trace_.is_open()) {
            imu_trace_ << std::setprecision(17) << imu->timestamp_ << ' ' << int(decision) << ' '
                       << imu->quality_.reasons << ' '
                       << std::chrono::duration<double>(received.time_since_epoch()).count() << '\n';
        }

        if (decision == zjloc::ImuQualityGate::Decision::Fault) {
            const bool recovering = timestamp_recovery_deadline_.has_value();
            if (timestamp_recovery_deadline_) {
                clearTimestampRecovery();
            }
            const bool is_time_fault = diagnostic.IsTimeFault();
            const char* event = is_time_fault ? " [IMU_TIME_FAULT]" : " [IMU_QUALITY_FAULT]";
            if (waiting_for_imu && is_time_fault) {
                LOG_EVERY_N(WARNING, 50)
                    << "Restarting startup IMU stability window." << event << diagnostic_fields()
                    << " action=RESET_STARTUP_WINDOW";
                imu_quality_gate_ = std::make_unique<zjloc::ImuQualityGate>(imu_quality_options_);
                startup_imu_->Reset();
                if (coordinated_reset_) {
                    publishSession();
                }
                return;
            }
            LOG_FIRST_N(ERROR, 1) << "IMU quality/time fault; stopped both chains." << event
                                  << diagnostic_fields() << " action=FAULT"
                                  << " recovery_pending=" << (recovering ? "true" : "false");
            triggerFault(is_time_fault ? "imu_time_fault" : "imu_quality_fault",
                         is_time_fault ? FaultKind::Discontinuity
                                       : FaultKind::ProcessingFailure);
            return;
        }

        if (decision == zjloc::ImuQualityGate::Decision::Drop) {
            if (probe_time_outlier && (imu->quality_.reasons & zjloc::ImuQuality::TimeFault)) {
                timestamp_recovery_deadline_ = received + timestamp_recovery_wait_;
                timestamp_recovery_timer_->reset();
                isolated_imu_ = diagnostic;
                LOG_EVERY_N(WARNING, 50)
                    << "Discarded IMU time outlier; checking continuity of the next sample"
                    << " [IMU_TIME_FAULT]" << diagnostic_fields() << " action=DROP recovery_wait_ms="
                    << std::chrono::duration<double, std::milli>(timestamp_recovery_wait_).count();
                return;
            }
            if (waiting_for_imu) {
                startup_imu_->Reset();
            }
            LOG_EVERY_N(WARNING, 200) << "drop invalid/stale IMU [IMU_DROP]"
                                      << diagnostic_fields() << " action=DROP";
            return;
        }

        if (timestamp_recovery_deadline_) {
            clearTimestampRecovery();
            LOG_EVERY_N(WARNING, 50)
                << "IMU timestamp continuity recovered on the existing odometry origin"
                << " [IMU_TIME_RECOVERY]" << diagnostic_fields()
                << " action=RECOVERED outlier_type=" << isolated_imu_.Type() << std::fixed
                << std::setprecision(9) << " outlier_stamp=" << isolated_imu_.raw_stamp;
        }
        if (imu->quality_.degraded) {
            if (waiting_for_imu) {
                startup_imu_->Reset();
                return;
            }
            LOG_EVERY_N(WARNING, 20) << "IMU degraded held_mask=" << int(imu->quality_.held_mask)
                                     << " saturation_mask=" << int(imu->quality_.saturation_mask)
                                     << " accumulated_s=" << imu->quality_.degraded_total_seconds;
        }
        if (waiting_for_imu && !startup_imu_->Observe(stamp, received)) {
            return;
        }
        if (imu_odom_output_) {
            imu_odom_output_->OnImu(imu);
        }
        lio_->pushData(imu);
        if (waiting_for_imu) {
            first_forwarded_imu_stamp_.store(stamp);
            LOG(INFO)
                << "Startup IMU stream stable; waiting for static initialization and LiDAR correction";
        }
    }

    void shutdown() {
        if (fault_shutting_down_.exchange(true)) {
            return;
        }
        input_blocked_.store(true);
        resetting_.store(false);
        sub_imu_.reset();
        sub_livox_.reset();
        sub_aux_livox_.reset();
        sub_pc2_.reset();
        if (timestamp_recovery_timer_) {
            timestamp_recovery_timer_->cancel();
        }
        drainCallbacksAndBlock();
        teardownSessionObjects();
        tf_broadcaster_.reset();
        scantext_mapping_.reset();
        convert_.reset();
    }

    struct ScanPublishTask {
        zjloc::CloudPtr cloud;
        double time = 0.0;
    };

    struct ScantextTask {
        scantext::ScanContext::SCDescriptor sc;
        scantext::ScanContext::RingKey rk;
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ds;
        Eigen::Isometry3d odom_pose;
        double time = 0.0;
    };

    rclcpp::Node::SharedPtr node_;
    const Startup::Clock::time_point process_started_;

    std::string config_file_;
    YAML::Node yaml_cfg_;
    std::string laser_topic_;
    std::string aux_laser_topic_;
    std::string imu_topic_;
    double gnorm_ = 9.805;
    std::string odom_frame_ = "odom";
    std::string sensor_frame_ = "imu";
    std::string body_frame_ = "base_link";
    Eigen::Vector3d aft_to_base_t_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d aft_to_base_rpy_ = Eigen::Vector3d::Zero();
    size_t fusion_max_path_poses_ = 300;
    double fusion_history_seconds_ = 2.0;
    double fusion_prediction_limit_s_ = 0.5;
    double fusion_tf_stale_limit_s_ = 0.0;
    double fusion_fault_stale_limit_s_ = 0.0;
    size_t imu_qos_depth_ = 2000;
    std::string imu_qos_reliability_ = "reliable";
    double startup_timeout_ = 10.0;
    double startup_stable_ = 0.25;
    zjloc::ImuQualityOptions imu_quality_options_;
    Startup::Clock::duration timestamp_recovery_wait_{};
    bool publish_tf_ = true;
    bool publish_base_link_tf_ = true;
    std::string frame_topic_ = "/frontend/frame";
    std::string prediction_topic_ = "/frontend/odometry";
    std::string session_topic_ = "/frontend/session";
    std::string reset_service_name_ = "/adaptive_lio/reset_internal";
    std::string reset_mode_ = "warm";
    bool coordinated_reset_ = true;
    double frontend_cloud_voxel_ = 0.0;

    std::unique_ptr<zjloc::CloudConvert2> convert_;
    std::shared_ptr<scantext::MappingCore> scantext_mapping_;
    std::unique_ptr<scantext::ScanContext> sc_extractor_;
    bool scantext_enabled_ = false;
    bool has_last_sc_ = false;
    Eigen::Isometry3d last_sc_pose_ = Eigen::Isometry3d::Identity();
    double last_sc_time_ = 0.0;

    rclcpp::CallbackGroup::SharedPtr sensor_callback_group_;
    rclcpp::CallbackGroup::SharedPtr imu_callback_group_;
    rclcpp::CallbackGroup::SharedPtr control_callback_group_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_scan_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_laser_odom_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_lidar_odom_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_odom_status_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_odom_path_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_vel_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_dist_;
    rclcpp::Publisher<localization_interfaces::msg::FrontendFrame>::SharedPtr pub_frontend_frame_;
    rclcpp::Publisher<localization_interfaces::msg::FrontendOdometry>::SharedPtr pub_frontend_odom_;
    rclcpp::Publisher<localization_interfaces::msg::FrontendSession>::SharedPtr pub_frontend_session_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_livox_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_aux_livox_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pc2_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::TimerBase::SharedPtr timestamp_recovery_timer_;
    rclcpp::TimerBase::SharedPtr lifecycle_timer_;

    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr start_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
    rclcpp::Service<localization_interfaces::srv::ResetFrontend>::SharedPtr reset_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_map_srv_;

    std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> imu_executor_;

    std::unique_ptr<zjloc::lidarodom_m> lio_;
    std::shared_ptr<ImuOdomOutput> imu_odom_output_;
    nav_msgs::msg::Path laser_odo_path_;
    std::unique_ptr<Startup> startup_;
    std::unique_ptr<zjloc::ImuQualityGate> imu_quality_gate_;
    std::unique_ptr<zjloc::StartupImuWindow> startup_imu_;
    std::atomic<double> first_forwarded_imu_stamp_{std::numeric_limits<double>::infinity()};

    std::optional<Startup::Clock::time_point> timestamp_recovery_deadline_;
    double last_raw_imu_stamp_ = std::numeric_limits<double>::quiet_NaN();
    std::optional<Startup::Clock::time_point> last_raw_imu_receive_time_;
    std::uint64_t consecutive_imu_drops_ = 0;
    zjloc::ImuDiagnosticSample isolated_imu_;

    std::thread measurement_thread_;
    std::deque<ScanPublishTask> scan_publish_queue_;
    std::mutex scan_publish_queue_mutex_;
    std::condition_variable scan_publish_queue_cv_;
    bool stop_scan_publish_thread_ = false;
    std::thread scan_publish_worker_;

    std::queue<ScantextTask> scantext_queue_;
    std::mutex scantext_queue_mutex_;
    std::condition_variable scantext_queue_cv_;
    bool stop_scantext_thread_ = false;
    std::thread scantext_worker_;

    std::ofstream imu_trace_;
    std::ofstream posterior_trajectory_;

    localization_interfaces::ResetTransactionCache reset_cache_;
    std::atomic<std::uint64_t> epoch_{0};
    std::atomic<std::uint64_t> frame_sequence_{0};
    std::atomic<bool> armed_{true};
    std::atomic<bool> resetting_{false};
    std::atomic<bool> input_blocked_{false};
    std::atomic<bool> fault_shutting_down_{false};
    bool session_interrupted_ = false;
    bool session_failed_ = false;
    bool stopped_by_service_ = false;
    bool standalone_failed_exit_ = false;

    std::mutex control_mutex_;
    std::mutex stage_mutex_;
    std::deque<IMUPtr> staged_imu_;
    std::mutex drain_mutex_;
    std::condition_variable drain_cv_;
    std::atomic<int> active_callbacks_{0};

    std::mutex fault_mutex_;
    FaultKind pending_fault_ = FaultKind::None;
    std::atomic<bool> fault_pending_{false};
};

}  // namespace

int main(int argc, char** argv) {
    const auto process_started = Startup::Clock::now();
    std::cout << "[adaptive_lio] argv before init:";
    for (int i = 0; i < argc; ++i) {
        std::cout << " '" << (argv[i] ? argv[i] : std::string("(null)")) << "'";
    }
    std::cout << std::endl;

    google::InitGoogleLogging(argv[0]);
    FLAGS_stderrthreshold = google::INFO;
    FLAGS_colorlogtostderr = true;

    rclcpp::init(argc, argv);

    std::vector<char*> gflags_argv;
    gflags_argv.push_back(argv[0]);
    for (int i = 1; i < argc; ++i) {
        const std::string a(argv[i]);
        if (a == "--ros-args" || a.rfind("--ros", 0) == 0 || a == "-r" || a.rfind("__", 0) == 0) {
            continue;
        }
        if (a == "--params-file") {
            ++i;
            continue;
        }
        gflags_argv.push_back(argv[i]);
    }
    int gflags_argc = static_cast<int>(gflags_argv.size());
    char** gflags_argv_ptr = gflags_argv.data();
    google::ParseCommandLineFlags(&gflags_argc, &gflags_argv_ptr, true);

    auto node = rclcpp::Node::make_shared("adaptive_lio_node");
    try {
        AdaptiveLioApp app(node, process_started);
        return app.run();
    } catch (const std::exception& e) {
        LOG(ERROR) << "adaptive_lio fatal error: " << e.what();
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 1;
    }
}

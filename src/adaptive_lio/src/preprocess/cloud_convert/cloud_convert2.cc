#include "cloud_convert2.h"

#include <glog/logging.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
// #include <execution>

namespace zjloc
{

    void CloudConvert2::Process(
        const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg,
        std::vector<std::vector<point3D>> &pcl_out,
        std::vector<double> &v_t,
        bool is_aux_lidar )
    {
        reset();
        if (is_aux_lidar)
        {
            AuxAviaHandler(msg);
        }
        else
        {
            AviaHandler(msg);
        }
        pcl_out = std::move(v_cloud);
        v_t = std::move(v_timestamp);
    }

    void CloudConvert2::Process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg,
                                std::vector<std::vector<point3D>> &pcl_out,
                                std::vector<double> &v_t)
    {
        reset();

        switch (lidar_type_)
        {
        case LidarType::OUST64:
            Oust64Handler(msg);
            break;

        case LidarType::VELO32:
            VelodyneHandler(msg);
            break;

        case LidarType::ROBOSENSE16:
            RobosenseHandler(msg);
            break;

        case LidarType::PANDAR:
            PandarHandler(msg);
            break;

        case LidarType::GENERIC_PC2:
            GenericPointCloud2Handler(msg);
            break;

        default:
            LOG(ERROR) << "Error LiDAR Type: " << int(lidar_type_);
            break;
        }
        pcl_out = std::move(v_cloud);
        v_t = std::move(v_timestamp);
    }

    void CloudConvert2::AviaHandler(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg)
    {
        const int plsize = std::min<int>(msg->point_num, msg->points.size());
        if (plsize <= 0 || sweep_cut_num <= 0)
        {
            return;
        }

        static double tm_scale = 1e9;

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        timespan_ = msg->points[plsize - 1].offset_time / tm_scale;
        if (timespan_ <= 0.0)
        {
            return;
        }

        if (sweep_cut_num == 1)
        {
            v_cloud[0].reserve(1 + (plsize - 1) / point_filter_num_);
        }

        delta_time = timespan_ / sweep_cut_num;
        // 每一个小片段结束时的相对时间
        v_timestamp.resize(sweep_cut_num);
        for (int i = 0; i < sweep_cut_num; i++)
            v_timestamp[i] = /*msg->header.stamp.toSec() +*/ (i + 1) * delta_time; //  delta time

        for (int i = 0; i < plsize; i++)
        {
            const auto &pt = msg->points[i];
            if (!(std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)))
                continue;

            const double relative_time = pt.offset_time / tm_scale;
            if (relative_time > timespan_)
            {
                std::cout << "------" << __FUNCTION__ << ", " << __LINE__ << ", error timespan:" << timespan_ << " < " << pt.offset_time << std::endl;
                continue;
            }
            if (i % point_filter_num_ != 0)
                continue;

            const double range = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
            if (range > 250 * 250 || range < blind * blind)
                continue;

            if ((pt.tag & 0x30) == 0x10 || (pt.tag & 0x30) == 0x00)
            {
                const int id = std::clamp(static_cast<int>(relative_time / delta_time), 0, sweep_cut_num - 1);
                auto &point = v_cloud[id].emplace_back();
                point.raw_point = Eigen::Vector3d(pt.x, pt.y, pt.z);
                point.point = point.raw_point;
                point.relative_time = relative_time;
                point.intensity = pt.reflectivity;
                point.timestamp = headertime + relative_time;
                point.alpha_time = relative_time / delta_time - id;
                point.timespan = delta_time;
                point.ring = pt.line;
            }
        }
    }

    void CloudConvert2::AuxAviaHandler(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg)
    {
        const int plsize = std::min<int>(msg->point_num, msg->points.size());
        if (plsize <= 0)
        {
            return;
        }

        static double tm_scale = 1e9;

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        timespan_ = msg->points[plsize - 1].offset_time / tm_scale;
        if (timespan_ <= 0.0)
        {
            return;
        }

        v_cloud[0].reserve(1 + (plsize - 1) / point_filter_num_);
        v_timestamp.resize(1);
        v_timestamp[0] = timespan_;

        for (int i = 0; i < plsize; i++)
        {
            const auto &pt = msg->points[i];

            if (i % point_filter_num_ != 0)
                continue;
            if (!(std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)))
                continue;

            double range = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
            if (range > 250 * 250 || range < blind * blind)
                continue;

            if ((pt.tag & 0x30) == 0x10 || (pt.tag & 0x30) == 0x00)
            {
                auto &point = v_cloud[0].emplace_back();
                point.raw_point = Eigen::Vector3d(pt.x, pt.y, pt.z);
                point.point = point.raw_point;
                point.intensity = pt.reflectivity;
                point.ring = pt.line;
                point.relative_time = pt.offset_time / tm_scale;
                point.timestamp = headertime + point.relative_time;
                point.timespan = timespan_;
                point.alpha_time = point.relative_time / timespan_;
            }
        }
    }

    void CloudConvert2::Oust64Handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        pcl::PointCloud<ouster_ros::Point> pl_orig;
        pcl::fromROSMsg(*msg, pl_orig);
        int plsize = static_cast<int>(pl_orig.size());
        if (plsize <= 0 || sweep_cut_num <= 0)
        {
            return;
        }

        static double tm_scale = 1e9;

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        timespan_ = pl_orig.points.back().t / tm_scale;
        if (!std::isfinite(timespan_) || timespan_ <= 0.0)
        {
            return;
        }
        delta_time = timespan_ / sweep_cut_num;

        v_timestamp.resize(sweep_cut_num);
        for (int i = 0; i < sweep_cut_num; i++)
            v_timestamp[i] = /*msg->header.stamp.toSec() +*/ (i + 1) * delta_time; //  delta time

        // std::cout << "span:" << timespan_ << ",0: " << pl_orig.points[0].t / tm_scale
        //           << " , 100: " << pl_orig.points[100].t / tm_scale
        //           << std::endl;

        for (int i = 0; i < pl_orig.points.size(); i++)
        {
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            if (i % point_filter_num_ != 0)
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].t / tm_scale; // seconds after conversion by tm_scale
            point_temp.intensity = pl_orig.points[i].intensity;

            point_temp.timestamp = headertime + point_temp.relative_time;

            int id = std::clamp(static_cast<int>((pl_orig.points[i].t / tm_scale) / delta_time), 0, sweep_cut_num - 1);

            point_temp.alpha_time = point_temp.relative_time / delta_time - id;
            point_temp.timespan = delta_time;
            point_temp.ring = pl_orig.points[i].ring;

            v_cloud[id].push_back(point_temp);
            // cloud_out_.push_back(point_temp);
        }
    }

    void CloudConvert2::RobosenseHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        if (!msg || sweep_cut_num <= 0) return;
        pcl::PointCloud<robosense_ros::Point> pl_orig;
        pcl::fromROSMsg(*msg, pl_orig);
        // NaN timestamps violate the ordering required by std::sort.
        auto &points = pl_orig.points;
        points.erase(std::remove_if(points.begin(), points.end(), [](const auto &p) {
            return !std::isfinite(p.timestamp);
        }), points.end());
        if (points.empty()) return;

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        //  FIXME:  时间戳大于0.1
        auto time_list_robosense = [&](robosense_ros::Point &point_1, robosense_ros::Point &point_2)
        {
            return (point_1.timestamp < point_2.timestamp);
        };
        sort(pl_orig.points.begin(), pl_orig.points.end(), time_list_robosense);
        while (!points.empty() && points.back().timestamp - points[0].timestamp >= 0.1)
        {
            pl_orig.points.pop_back();
        }

        if (points.empty()) return;
        timespan_ = pl_orig.points.back().timestamp - pl_orig.points[0].timestamp;
        if (!std::isfinite(timespan_) || timespan_ <= 0.0) return;
        delta_time = timespan_ / sweep_cut_num;
        if (!std::isfinite(delta_time) || delta_time <= 0.0) return;

        v_timestamp.resize(sweep_cut_num);
        for (int i = 0; i < sweep_cut_num; i++)
            v_timestamp[i] = /*msg->header.stamp.toSec() +*/ (i + 1) * delta_time; //  delta time

        // std::cout << timespan_ << std::endl;

        // std::cout << pl_orig.points[1].timestamp - pl_orig.points[0].timestamp << ", "
        //           << msg->header.stamp.toSec() - pl_orig.points[0].timestamp << ", "
        //           << msg->header.stamp.toSec() - pl_orig.points.back().timestamp << std::endl;

        for (int i = 0; i < pl_orig.points.size(); i++)
        {
            // if (i % point_filter_num_ != 0)
            //     continue;
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].timestamp - pl_orig.points[0].timestamp; // curvature unit: s
            point_temp.intensity = pl_orig.points[i].intensity;

            point_temp.timestamp = pl_orig.points[i].timestamp;

            if (!std::isfinite(point_temp.relative_time) ||
                point_temp.relative_time < 0.0 || point_temp.relative_time > timespan_) continue;
            // Clamp in floating point before narrowing, including the scan-end sample.
            const double segment = point_temp.relative_time / delta_time;
            const int id = static_cast<int>(std::clamp(segment, 0.0, double(sweep_cut_num - 1)));
            point_temp.alpha_time = std::clamp(segment - id, 0.0, 1.0);
            point_temp.timespan = delta_time;
            point_temp.ring = pl_orig.points[i].ring;
            if (point_temp.alpha_time > 1 || point_temp.alpha_time < 0)
                std::cout << point_temp.alpha_time << ", this may error." << std::endl;

            v_cloud[id].push_back(point_temp);
        }
    }

    void CloudConvert2::VelodyneHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        if (!msg || sweep_cut_num <= 0) return;
        pcl::PointCloud<velodyne_ros::Point> pl_orig;
        pcl::fromROSMsg(*msg, pl_orig);
        // NaN timestamps violate the ordering required by std::sort.
        auto &points = pl_orig.points;
        points.erase(std::remove_if(points.begin(), points.end(), [](const auto &p) {
            return !std::isfinite(p.time) || p.time < 0.0;
        }), points.end());
        if (points.empty()) return;

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

        static double tm_scale = 1; //   1e6 - nclt  or 1

        //  FIXME:  nclt 及kaist时间戳大于0.1
        auto time_list_velodyne = [&](velodyne_ros::Point &point_1, velodyne_ros::Point &point_2)
        {
            return (point_1.time < point_2.time);
        };
        sort(pl_orig.points.begin(), pl_orig.points.end(), time_list_velodyne);
        while (!points.empty() && points.back().time / tm_scale >= 0.1)
        {
            pl_orig.points.pop_back();
        }
        if (points.empty()) return;
        timespan_ = pl_orig.points.back().time / tm_scale;
        if (!std::isfinite(timespan_) || timespan_ <= 0.0) return;
        delta_time = timespan_ / sweep_cut_num;
        if (!std::isfinite(delta_time) || delta_time <= 0.0) return;

        v_timestamp.resize(sweep_cut_num);
        for (int i = 0; i < sweep_cut_num; i++)
            v_timestamp[i] = /*msg->header.stamp.toSec() +*/ (i + 1) * delta_time; //  delta time

        // std::cout << "span:" << timespan_ << ",0: " << pl_orig.points[0].time / tm_scale
        //           << " , 300: " << pl_orig.points[300].time / tm_scale
        //           << ", 1300: " << pl_orig.points[1300].time / tm_scale << std::endl;

        for (size_t i = 0; i < points.size(); i++)
        {
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            if (i % point_filter_num_ != 0)
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].time / tm_scale; // curvature unit: s
            point_temp.intensity = pl_orig.points[i].intensity;

            point_temp.timestamp = headertime + point_temp.relative_time;

            if (!std::isfinite(point_temp.relative_time) ||
                point_temp.relative_time < 0.0 || point_temp.relative_time > timespan_) continue;
            // Clamp in floating point before narrowing, including the scan-end sample.
            const double segment = point_temp.relative_time / delta_time;
            const int id = static_cast<int>(std::clamp(segment, 0.0, double(sweep_cut_num - 1)));
            point_temp.alpha_time = std::clamp(segment - id, 0.0, 1.0);
            point_temp.timespan = delta_time;
            point_temp.ring = pl_orig.points[i].ring;

            v_cloud[id].push_back(point_temp);
        }
    }

    void CloudConvert2::PandarHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        if (!msg || sweep_cut_num <= 0) return;
        pcl::PointCloud<pandar_ros::Point> pl_orig;
        pcl::fromROSMsg(*msg, pl_orig);
        // NaN timestamps violate the ordering required by std::sort.
        auto &points = pl_orig.points;
        points.erase(std::remove_if(points.begin(), points.end(), [](const auto &p) {
            return !std::isfinite(p.timestamp);
        }), points.end());
        if (points.empty()) return;

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

        static double tm_scale = 1; //   1e6

        auto time_list_pandar = [&](pandar_ros::Point &point_1, pandar_ros::Point &point_2)
        {
            return (point_1.timestamp < point_2.timestamp);
        };
        sort(pl_orig.points.begin(), pl_orig.points.end(), time_list_pandar);
        while (!points.empty() && points.back().timestamp - points[0].timestamp >= 0.1)
        {
            pl_orig.points.pop_back();
        }
        if (points.empty()) return;
        timespan_ = pl_orig.points.back().timestamp - pl_orig.points[0].timestamp;
        if (!std::isfinite(timespan_) || timespan_ <= 0.0) return;
        delta_time = timespan_ / sweep_cut_num;
        if (!std::isfinite(delta_time) || delta_time <= 0.0) return;

        v_timestamp.resize(sweep_cut_num);
        for (int i = 0; i < sweep_cut_num; i++)
            v_timestamp[i] = /*msg->header.stamp.toSec() +*/ (i + 1) * delta_time; //  delta time

        // std::cout << "span:" << timespan_ << ",0: " << pl_orig.points[1].timestamp - pl_orig.points[0].timestamp
        //           << " , 100: " << pl_orig.points[100].timestamp - pl_orig.points[0].timestamp
        //           << msg->header.stamp.toSec() - pl_orig.points[0].timestamp << ", "
        //           << msg->header.stamp.toSec() - pl_orig.points.back().timestamp << std::endl;

        for (size_t i = 0; i < points.size(); i++)
        {
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            if (i % point_filter_num_ != 0)
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].timestamp - pl_orig.points[0].timestamp;
            point_temp.intensity = pl_orig.points[i].intensity;

            point_temp.timestamp = headertime + point_temp.relative_time;

            if (!std::isfinite(point_temp.relative_time) ||
                point_temp.relative_time < 0.0 || point_temp.relative_time > timespan_) continue;
            // Clamp in floating point before narrowing, including the scan-end sample.
            const double segment = point_temp.relative_time / delta_time;
            const int id = static_cast<int>(std::clamp(segment, 0.0, double(sweep_cut_num - 1)));
            point_temp.alpha_time = std::clamp(segment - id, 0.0, 1.0);
            point_temp.timespan = delta_time;
            point_temp.ring = pl_orig.points[i].ring;

            v_cloud[id].push_back(point_temp);
        }
    }

    void CloudConvert2::GenericPointCloud2Handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        if (!msg || msg->is_bigendian || msg->point_step == 0 || sweep_cut_num <= 0)
        {
            return;
        }
        // Validate in uint64_t before allocating or forming any data pointer.
        const uint64_t row_bytes = uint64_t(msg->width) * msg->point_step;
        const uint64_t storage_bytes = uint64_t(msg->row_step) * msg->height;
        if (msg->width == 0 || msg->height == 0 || msg->row_step < row_bytes ||
            storage_bytes > msg->data.size())
        {
            return;
        }

        const size_t total_points = static_cast<size_t>(msg->width) * msg->height;
        auto point_base = [&](size_t i) {
            return msg->data.data() + (i / msg->width) * size_t(msg->row_step)
                                   + (i % msg->width) * size_t(msg->point_step);
        };
        auto fits = [&](const sensor_msgs::msg::PointField *field, uint32_t bytes) {
            return field && field->count == 1 && bytes <= msg->point_step &&
                   field->offset <= msg->point_step - bytes;
        };

        auto find_field = [&](const char *name) -> const sensor_msgs::msg::PointField *
        {
            for (const auto &f : msg->fields)
            {
                if (f.name == name)
                {
                    return &f;
                }
            }
            return nullptr;
        };

        const auto *fx = find_field("x");
        const auto *fy = find_field("y");
        const auto *fz = find_field("z");
        if (!fx || !fy || !fz ||
            fx->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
            fy->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
            fz->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
            !fits(fx, 4) ||
            !fits(fy, 4) ||
            !fits(fz, 4))
        {
            throw std::invalid_argument("PointCloud2 missing FLOAT32 x/y/z fields");
        }

        const auto *f_intensity = find_field("intensity");
        if (!f_intensity)
        {
            f_intensity = find_field("reflectivity");
        }
        const auto *f_ring = find_field("ring");
        if (!f_ring)
        {
            f_ring = find_field("line");
        }

        enum class TimeFieldKind { None, OffsetTime, OusterT, VelodyneTime, AbsTimestamp };
        TimeFieldKind time_kind = TimeFieldKind::None;
        const sensor_msgs::msg::PointField *f_time = nullptr;
        if ((f_time = find_field("offset_time")) != nullptr)
        {
            time_kind = TimeFieldKind::OffsetTime;
        }
        else if ((f_time = find_field("t")) != nullptr)
        {
            time_kind = TimeFieldKind::OusterT;
        }
        else if ((f_time = find_field("time")) != nullptr)
        {
            time_kind = TimeFieldKind::VelodyneTime;
        }
        else if ((f_time = find_field("timestamp")) != nullptr)
        {
            time_kind = TimeFieldKind::AbsTimestamp;
        }

        auto read_numeric = [&](const uint8_t *base, const sensor_msgs::msg::PointField *field) -> double
        {
            if (!field || field->offset >= msg->point_step || field->count != 1)
            {
                return 0.0;
            }
            const uint8_t *ptr = base + field->offset;
            switch (field->datatype)
            {
            case sensor_msgs::msg::PointField::UINT8:
                if (fits(field, 1)) { return static_cast<double>(*ptr); }
                break;
            case sensor_msgs::msg::PointField::UINT16:
                if (fits(field, 2)) { uint16_t v = 0; std::memcpy(&v, ptr, 2); return static_cast<double>(v); }
                break;
            case sensor_msgs::msg::PointField::INT32:
                if (fits(field, 4)) { int32_t v = 0; std::memcpy(&v, ptr, 4); return static_cast<double>(v); }
                break;
            case sensor_msgs::msg::PointField::UINT32:
                if (fits(field, 4)) { uint32_t v = 0; std::memcpy(&v, ptr, 4); return static_cast<double>(v); }
                break;
            case sensor_msgs::msg::PointField::FLOAT32:
                if (fits(field, 4)) { float v = 0.0f; std::memcpy(&v, ptr, 4); return static_cast<double>(v); }
                break;
            case sensor_msgs::msg::PointField::FLOAT64:
                if (fits(field, 8)) { double v = 0.0; std::memcpy(&v, ptr, 8); return v; }
                break;
            default:
                break;
            }
            return 0.0;
        };

        const double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        std::vector<double> raw_times(total_points, 0.0);
        double min_raw_t = std::numeric_limits<double>::infinity();
        double max_raw_t = -std::numeric_limits<double>::infinity();

        if (f_time != nullptr)
        {
            for (size_t i = 0; i < total_points; ++i)
            {
                const uint8_t *base = point_base(i);
                const double v = read_numeric(base, f_time);
                raw_times[i] = v;
                if (std::isfinite(v))
                {
                    min_raw_t = std::min(min_raw_t, v);
                    max_raw_t = std::max(max_raw_t, v);
                }
            }
        }

        auto to_relative_seconds = [&](double raw_t) -> double
        {
            if (f_time == nullptr || !std::isfinite(raw_t))
            {
                return 0.0;
            }
            switch (time_kind)
            {
            case TimeFieldKind::OffsetTime:
            case TimeFieldKind::OusterT:
                if (f_time->datatype == sensor_msgs::msg::PointField::UINT32 ||
                    f_time->datatype == sensor_msgs::msg::PointField::INT32 ||
                    max_raw_t > 100.0)
                {
                    return raw_t * 1e-9;
                }
                return raw_t;
            case TimeFieldKind::VelodyneTime:
                return (max_raw_t > 100.0) ? (raw_t * 1e-9) : raw_t;
            case TimeFieldKind::AbsTimestamp:
            {
                const double t_sec = (max_raw_t > 1e12) ? (raw_t * 1e-9) : raw_t;
                const double min_sec = (max_raw_t > 1e12) ? (min_raw_t * 1e-9) : min_raw_t;
                const double origin = (std::abs(min_sec - headertime) <= 1.0) ? headertime : min_sec;
                return std::max(0.0, t_sec - origin);
            }
            case TimeFieldKind::None:
            default:
                return 0.0;
            }
        };

        timespan_ = 0.0;
        for (size_t i = 0; i < total_points; ++i)
        {
            const double rel = to_relative_seconds(raw_times[i]);
            if (std::isfinite(rel) && rel > timespan_)
            {
                timespan_ = rel;
            }
        }
        if (!std::isfinite(timespan_) || timespan_ <= 0.0)
        {
            return;
        }

        delta_time = timespan_ / sweep_cut_num;
        if (!std::isfinite(delta_time) || delta_time <= 0.0) return;
        v_timestamp.resize(sweep_cut_num);
        for (int i = 0; i < sweep_cut_num; ++i)
        {
            v_timestamp[i] = (i + 1) * delta_time;
        }
        if (sweep_cut_num == 1)
        {
            v_cloud[0].reserve(1 + (total_points - 1) / static_cast<size_t>(point_filter_num_));
        }

        const double blind_sq = blind * blind;
        for (size_t i = 0; i < total_points; ++i)
        {
            if (i % static_cast<size_t>(point_filter_num_) != 0)
            {
                continue;
            }
            const uint8_t *base = point_base(i);
            float x = 0.0f, y = 0.0f, z = 0.0f;
            std::memcpy(&x, base + fx->offset, 4);
            std::memcpy(&y, base + fy->offset, 4);
            std::memcpy(&z, base + fz->offset, 4);
            if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(z)))
            {
                continue;
            }
            const double range_sq = static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z;
            if (range_sq > 250.0 * 250.0 || range_sq < blind_sq)
            {
                continue;
            }
            const double rel = to_relative_seconds(raw_times[i]);
            if (!std::isfinite(rel) || rel < 0.0 || rel > timespan_ + 1e-9)
            {
                continue;
            }
            const int id = std::clamp(static_cast<int>(rel / delta_time), 0, sweep_cut_num - 1);
            auto &pt = v_cloud[id].emplace_back();
            pt.raw_point = Eigen::Vector3d(x, y, z);
            pt.point = pt.raw_point;
            pt.relative_time = rel;
            pt.timestamp = headertime + rel;
            pt.timespan = delta_time;
            pt.alpha_time = std::clamp(rel / delta_time - id, 0.0, 1.0);
            pt.intensity = static_cast<double>(read_numeric(base, f_intensity));
            pt.ring = static_cast<int>(read_numeric(base, f_ring));
        }
    }

    void CloudConvert2::reset()
    {
        if (sweep_cut_num <= 0)
        {
            sweep_cut_num = 1;
        }

        if (v_cloud.size() != static_cast<size_t>(sweep_cut_num))
        {
            v_cloud.clear();
            v_cloud.resize(sweep_cut_num);
        }
        else
        {
            for (auto &cloud : v_cloud)
            {
                cloud.clear(); // keep capacity to avoid per-frame reallocation
            }
        }
        v_timestamp.clear();
        timespan_ = 0.0;
        delta_time = 0.0;
    }

    void CloudConvert2::LoadFromYAML(const std::string &yaml_file)
    {
        auto yaml = YAML::LoadFile(yaml_file);
        int lidar_type = yaml["preprocess"]["lidar_type"].as<int>();

        const int point_filter_num = yaml["preprocess"]["point_filter_num"].as<int>();
        if (point_filter_num <= 0)
        {
            throw std::runtime_error("preprocess.point_filter_num must be positive");
        }
        point_filter_num_ = point_filter_num;
        sweep_cut_num = yaml["preprocess"]["sweep_cut_num"].as<int>();
        blind = yaml["preprocess"]["blind"].as<double>();
        if(yaml["preprocess"]["degenerate_window_num"])
            throw std::runtime_error("Retired preprocess.degenerate_window_num; geometry diagnostic is frame-local");


        if (lidar_type == 1)
        {
            lidar_type_ = LidarType::AVIA;
            LOG(INFO) << "Using AVIA Lidar";
        }
        else if (lidar_type == 2)
        {
            lidar_type_ = LidarType::VELO32;
            LOG(INFO) << "Using Velodyne 32 Lidar";
        }
        else if (lidar_type == 3)
        {
            lidar_type_ = LidarType::OUST64;
            LOG(INFO) << "Using OUST 64 Lidar";
        }
        else if (lidar_type == 4)
        {
            lidar_type_ = LidarType::ROBOSENSE16;
            LOG(INFO) << "Using Robosense 16 LIdar";
        }
        else if (lidar_type == 5)
        {
            lidar_type_ = LidarType::PANDAR;
            LOG(INFO) << "Using Pandar LIdar";
        }
        else
        {
            LOG(WARNING) << "unknown lidar_type";
        }
    }

} // namespace zjloc

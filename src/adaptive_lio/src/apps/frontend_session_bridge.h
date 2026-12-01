#pragma once

#include <cmath>
#include <cstdint>
#include <string>

#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#if __has_include(<pcl_conversions/pcl_conversions.h>)
#include <pcl_conversions/pcl_conversions.h>
#else
#include <pcl_conversions/pcl_conversions/pcl_conversions.h>
#endif

#include <localization_interfaces/msg/frontend_frame.hpp>
#include <localization_interfaces/msg/frontend_odometry.hpp>
#include <localization_interfaces/msg/frontend_session.hpp>
#include <localization_interfaces/reset_transaction_cache.hpp>
#include <localization_interfaces/srv/reset_frontend.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "algo/odom_projection.h"
#include "apps/imu_odom_output.h"
#include "lio/lidarodom.h"

namespace zjloc {

/// Builds a ROS Odometry message in odom_frame -> sensor_frame with pose, twist, and 6x6 covariances.
inline nav_msgs::msg::Odometry MakeOdometryMsg(const ESKFD::Snapshot& snapshot,
                                               const Vec3d& omega,
                                               const Vec3d& gyro_variance,
                                               const std::string& odom_frame,
                                               const std::string& sensor_frame) {
    const auto projected = ProjectOdometry(snapshot, omega, gyro_variance);
    const auto& pos = projected.pose.translation();
    const auto q = projected.pose.unit_quaternion();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = get_ros_time(snapshot.nav.timestamp_);
    odom.header.frame_id = odom_frame;
    odom.child_frame_id = sensor_frame;
    odom.pose.pose.position.x = pos.x();
    odom.pose.pose.position.y = pos.y();
    odom.pose.pose.position.z = pos.z();
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom.twist.twist.linear.x = projected.linear.x();
    odom.twist.twist.linear.y = projected.linear.y();
    odom.twist.twist.linear.z = projected.linear.z();
    odom.twist.twist.angular.x = projected.angular.x();
    odom.twist.twist.angular.y = projected.angular.y();
    odom.twist.twist.angular.z = projected.angular.z();
    for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) {
            odom.pose.covariance[static_cast<size_t>(r * 6 + c)] = projected.pose_cov(r, c);
            odom.twist.covariance[static_cast<size_t>(r * 6 + c)] = projected.twist_cov(r, c);
        }
    }
    return odom;
}

/// Builds an atomic FrontendFrame message sharing the exact posterior timestamp and sensor_frame cloud.
inline localization_interfaces::msg::FrontendFrame MakeFrontendFrameMsg(
    const uint64_t instance_id, const uint64_t epoch, const uint64_t sequence,
    const FrontendFrameData& data, const std::string& odom_frame, const std::string& sensor_frame,
    const double optional_voxel_leaf = 0.0) {
    localization_interfaces::msg::FrontendFrame msg;
    msg.instance_id = instance_id;
    msg.epoch = epoch;
    msg.sequence = sequence;
    msg.begin = get_ros_time(data.begin_time);
    msg.odometry = MakeOdometryMsg(data.posterior, data.angular_velocity,
                                   data.gyro_measurement_variance, odom_frame, sensor_frame);
    msg.odometry.header.stamp = get_ros_time(data.end_time);
    msg.matches = data.matches;
    msg.lidar_updated = data.lidar_updated;

    pcl::PointCloud<pcl::PointXYZI>::ConstPtr export_cloud = data.cloud_local;
    if (std::isfinite(optional_voxel_leaf) && optional_voxel_leaf > 0.0 &&
        data.cloud_local && !data.cloud_local->empty()) {
        auto filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        pcl::VoxelGrid<pcl::PointXYZI> vg;
        vg.setInputCloud(data.cloud_local);
        vg.setLeafSize(static_cast<float>(optional_voxel_leaf),
                       static_cast<float>(optional_voxel_leaf),
                       static_cast<float>(optional_voxel_leaf));
        vg.filter(*filtered);
        if (!filtered->empty()) {
            export_cloud = filtered;
        }
    }

    if (export_cloud) {
        pcl::toROSMsg(*export_cloud, msg.cloud);
    }
    msg.cloud.header.stamp = msg.odometry.header.stamp;
    msg.cloud.header.frame_id = sensor_frame;
    return msg;
}

/// Populates the rigid coordinate boundary old_from_new for a completed warm reset.
inline void FillWarmResetBoundary(
    localization_interfaces::srv::ResetFrontend::Response& response,
    const uint64_t source_epoch, const WarmResetResult& warm) {
    const Eigen::Quaterniond q = warm.old_from_new_q.normalized();
    response.has_boundary = true;
    response.source_epoch = source_epoch;
    response.boundary_stamp = get_ros_time(warm.previous.nav.timestamp_);
    response.old_from_new.translation.x = warm.old_from_new_t.x();
    response.old_from_new.translation.y = warm.old_from_new_t.y();
    response.old_from_new.translation.z = warm.old_from_new_t.z();
    response.old_from_new.rotation.x = q.x();
    response.old_from_new.rotation.y = q.y();
    response.old_from_new.rotation.z = q.z();
    response.old_from_new.rotation.w = q.w();
}

}  // namespace zjloc

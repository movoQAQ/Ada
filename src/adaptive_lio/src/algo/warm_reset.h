#pragma once

#include "algo/eskf.hpp"
#include <cmath>

namespace zjloc {

/// Gravity-preserving warm reset result for the 18-DoF ESKF.
/// Moves position to origin and removes world yaw around +Z while keeping
/// physical body-frame velocity, gravity alignment, IMU biases, and joint covariance.
struct WarmResetResult {
    ESKFD::Snapshot previous;
    ESKFD::Snapshot current;
    Eigen::Quaterniond old_from_new_q = Eigen::Quaterniond::Identity();
    Eigen::Vector3d old_from_new_t = Eigen::Vector3d::Zero();
};

// A local heading chart, not a globally continuous Euler yaw. Keeping the X
// projection above 1/2 bounds its derivative; otherwise the orthogonal Y axis
// has squared horizontal projection >= 3/4. Chart changes can change the gauge,
// but old_from_new always preserves the physical pose across the boundary.
inline constexpr double kWarmResetMinXHeadingSquared = 0.25;

/// Computes an exact 18-state ESKF warm reset and the rigid boundary old_from_new.
inline bool ComputeWarmReset(const ESKFD::Snapshot& previous, WarmResetResult* out,
                             double gauge_pos_var = 1e-4, double gauge_yaw_var = 1e-4) {
    if (!out || !ESKFD::ValidSnapshot(previous) ||
        !std::isfinite(gauge_pos_var) || gauge_pos_var <= 0.0 ||
        !std::isfinite(gauge_yaw_var) || gauge_yaw_var <= 0.0) {
        return false;
    }

    const Mat3d R_old = previous.nav.R_.matrix();
    // Switch charts before the heading derivative becomes ill-conditioned.
    const bool use_x = R_old.col(0).head<2>().squaredNorm() >= kWarmResetMinXHeadingSquared;
    const Vec3d heading = R_old.col(use_x ? 0 : 1);
    const double denom = heading.head<2>().squaredNorm();
    if (!std::isfinite(denom) || denom <= 1e-12) {
        return false;
    }
    const double yaw = use_x ? std::atan2(heading.y(), heading.x())
                             : std::atan2(-heading.x(), heading.y());
    const Vec3d yaw_grad(-heading.z() * heading.x() / denom,
                         -heading.z() * heading.y() / denom, 1.0);
    const Mat3d Rz_neg = Eigen::AngleAxisd(-yaw, Vec3d::UnitZ()).toRotationMatrix();
    const Mat3d R_new = Rz_neg * R_old;
    const Vec3d v_new = Rz_neg * previous.nav.v_;

    ESKFD::Snapshot current = previous;
    current.nav.p_.setZero();
    current.nav.v_ = v_new;
    current.nav.R_ = SO3(Eigen::Quaterniond(R_new).normalized());
    current.nav.bg_ = previous.nav.bg_;
    current.nav.ba_ = previous.nav.ba_;
    current.gravity = Rz_neg * previous.gravity;

    // 18-DoF error-state Jacobian: [p(0:2), v(3:5), theta_right(6:8), bg(9:11), ba(12:14), g(15:17)]
    Mat18d J = Mat18d::Zero();
    const Eigen::RowVector3d dpsi_dtheta = yaw_grad.transpose() * R_old;
    const Vec3d z_in_old_body = R_old.transpose() * Vec3d::UnitZ();

    J.block<3, 3>(3, 3) = Rz_neg;
    J.block<3, 3>(3, 6) = -(Vec3d::UnitZ().cross(v_new)) * dpsi_dtheta;
    J.block<3, 3>(6, 6) = Mat3d::Identity() - z_in_old_body * dpsi_dtheta;
    J.block<3, 3>(9, 9) = Mat3d::Identity();
    J.block<3, 3>(12, 12) = Mat3d::Identity();
    if (current.options.update_gravity_) {
        J.block<3, 3>(15, 6) = -(Vec3d::UnitZ().cross(current.gravity)) * dpsi_dtheta;
        J.block<3, 3>(15, 15) = Rz_neg;
    }

    Mat18d cov = J * previous.covariance * J.transpose();
    cov.block<3, 3>(0, 0) += gauge_pos_var * Mat3d::Identity();
    const Vec3d z_in_new_body = current.nav.R_.matrix().transpose() * Vec3d::UnitZ();
    cov.block<3, 3>(6, 6) += gauge_yaw_var * (z_in_new_body * z_in_new_body.transpose());
    cov = 0.5 * (cov + cov.transpose());
    if (!current.options.update_gravity_) {
        cov.block<3, 18>(15, 0).setZero();
        cov.block<18, 3>(0, 15).setZero();
    }
    current.covariance = cov;

    if (!ESKFD::ValidSnapshot(current)) {
        return false;
    }

    out->previous = previous;
    out->current = current;
    out->old_from_new_q = Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Vec3d::UnitZ())).normalized();
    out->old_from_new_t = previous.nav.p_;
    return true;
}

}  // namespace zjloc

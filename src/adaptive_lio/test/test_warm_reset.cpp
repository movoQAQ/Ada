#include "algo/imu_odom_predictor.h"
#include "algo/warm_reset.h"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace zjloc;

namespace {

void require(bool ok, const char* msg) {
    if (!ok) {
        throw std::runtime_error(msg);
    }
}

void near(double a, double b, double eps = 1e-9, const char* msg = "numeric mismatch") {
    if (!std::isfinite(a) || !std::isfinite(b) || std::abs(a - b) >= eps) {
        throw std::runtime_error(msg);
    }
}

ESKFD::Snapshot makeCoupledSnapshot(const SO3& rot, const Vec3d& pos, const Vec3d& vel,
                                    bool update_gravity = false) {
    ESKFD filter;
    ESKFD::Options opts;
    opts.update_gravity_ = update_gravity;
    filter.SetInitialConditions(opts, Vec3d(0.01, -0.02, 0.015),
                                Vec3d(-0.03, 0.04, -0.02),
                                Vec3d(0.0, 0.0, -9.81), rot);
    filter.SetInitialTime(10.0);
    auto snap = filter.ExportSnapshot();
    snap.nav.p_ = pos;
    snap.nav.v_ = vel;

    // Construct a dense symmetric positive-definite 18x18 covariance with non-zero cross blocks.
    Mat18d A = Mat18d::Zero();
    for (int i = 0; i < 18; ++i) {
        for (int j = 0; j < 18; ++j) {
            A(i, j) = 0.01 * std::sin(0.37 * (i + 1) + 0.71 * (j + 1));
        }
        A(i, i) += 0.35 + 0.02 * i;
    }
    snap.covariance = 0.5 * (A * A.transpose());
    if (!update_gravity) {
        snap.covariance.block<3, 18>(15, 0).setZero();
        snap.covariance.block<18, 3>(0, 15).setZero();
    }
    require(ESKFD::ValidSnapshot(snap), "fixture snapshot invalid");
    return snap;
}

Vec18d stateDifference(const ESKFD::Snapshot& a, const ESKFD::Snapshot& b) {
    Vec18d diff = Vec18d::Zero();
    diff.segment<3>(0) = a.nav.p_ - b.nav.p_;
    diff.segment<3>(3) = a.nav.v_ - b.nav.v_;
    diff.segment<3>(6) = (b.nav.R_.inverse() * a.nav.R_).log();
    diff.segment<3>(9) = a.nav.bg_ - b.nav.bg_;
    diff.segment<3>(12) = a.nav.ba_ - b.nav.ba_;
    diff.segment<3>(15) = a.gravity - b.gravity;
    return diff;
}

ESKFD::Snapshot perturbRight(const ESKFD::Snapshot& base, const Vec18d& delta) {
    ESKFD::Snapshot out = base;
    out.nav.p_ += delta.segment<3>(0);
    out.nav.v_ += delta.segment<3>(3);
    out.nav.R_ = base.nav.R_ * SO3::exp(delta.segment<3>(6));
    out.nav.bg_ += delta.segment<3>(9);
    out.nav.ba_ += delta.segment<3>(12);
    out.gravity += delta.segment<3>(15);
    return out;
}

void verifyWarmResetCase(const SO3& rot, const Vec3d& pos, const Vec3d& vel,
                         bool update_gravity, const char* label,
                         const Vec3d& gravity = Vec3d(0.0, 0.0, -9.81)) {
    auto prev = makeCoupledSnapshot(rot, pos, vel, update_gravity);
    prev.gravity = gravity;
    const double gauge_p = 1e-4;
    const double gauge_yaw = 1e-4;
    WarmResetResult res;
    require(ComputeWarmReset(prev, &res, gauge_p, gauge_yaw), label);

    // 1. Origin & yaw zeroing invariants
    near(res.current.nav.p_.norm(), 0.0, 1e-12, "new position not zero");
    const Mat3d R_new = res.current.nav.R_.matrix();
    const bool use_x = R_new.col(0).head<2>().squaredNorm() >= kWarmResetMinXHeadingSquared;
    const Vec3d h_new = R_new.col(use_x ? 0 : 1);
    const double new_yaw = use_x ? std::atan2(h_new.y(), h_new.x())
                                 : std::atan2(-h_new.x(), h_new.y());
    near(new_yaw, 0.0, 1e-12, "new yaw not zero");

    // 2. Gravity alignment & physical body velocity preservation
    near((res.current.nav.R_.inverse() * res.current.gravity -
          prev.nav.R_.inverse() * prev.gravity).norm(), 0.0, 1e-12, "body gravity changed");
    const Vec3d v_body_old = prev.nav.R_.inverse() * prev.nav.v_;
    const Vec3d v_body_new = res.current.nav.R_.inverse() * res.current.nav.v_;
    near((v_body_new - v_body_old).norm(), 0.0, 1e-12, "body velocity not preserved");
    near((res.current.nav.bg_ - prev.nav.bg_).norm(), 0.0, 1e-12, "bg changed");
    near((res.current.nav.ba_ - prev.nav.ba_).norm(), 0.0, 1e-12, "ba changed");

    // 3. Exact rigid boundary old_from_new * T_new == T_old
    const SE3 T_old_from_new(SO3(res.old_from_new_q), res.old_from_new_t);
    const SE3 T_reconstructed = T_old_from_new * res.current.nav.GetSE3();
    near((T_reconstructed.translation() - prev.nav.p_).norm(), 0.0, 1e-12, "boundary translation mismatch");
    near((T_reconstructed.so3().inverse() * prev.nav.R_).log().norm(), 0.0, 1e-12, "boundary rotation mismatch");

    // 4. Finite-difference verification of all 18 error-state Jacobian columns
    Mat18d J_fd = Mat18d::Zero();
    const double step = 1e-6;
    for (int col = 0; col < 18; ++col) {
        if (!update_gravity && col >= 15) {
            continue;
        }
        Vec18d d = Vec18d::Zero();
        d(col) = step;
        WarmResetResult plus_res, minus_res;
        require(ComputeWarmReset(perturbRight(prev, d), &plus_res, gauge_p, gauge_yaw), "fd plus failed");
        require(ComputeWarmReset(perturbRight(prev, -d), &minus_res, gauge_p, gauge_yaw), "fd minus failed");
        J_fd.col(col) = stateDifference(plus_res.current, minus_res.current) / (2.0 * step);
    }

    Mat18d expected_cov = J_fd * prev.covariance * J_fd.transpose();
    expected_cov.block<3, 3>(0, 0) += gauge_p * Mat3d::Identity();
    const Vec3d z_in_new_body = R_new.transpose() * Vec3d::UnitZ();
    expected_cov.block<3, 3>(6, 6) += gauge_yaw * (z_in_new_body * z_in_new_body.transpose());
    expected_cov = 0.5 * (expected_cov + expected_cov.transpose());
    if (!update_gravity) {
        expected_cov.block<3, 18>(15, 0).setZero();
        expected_cov.block<18, 3>(0, 15).setZero();
    }

    const double cov_err = (res.current.covariance - expected_cov).norm();
    require(cov_err < 1e-6 * std::max(1.0, expected_cov.norm()),
            "warm reset covariance does not match 18-DoF finite-difference Jacobian");
    std::cout << "PASS warm_reset [" << label << "] cov_err=" << cov_err << "\n";
}

void verifyPredictorWarmSeed() {
    const auto prev = makeCoupledSnapshot(
        SO3::exp(Vec3d(0.15, -0.1, 1.3)), Vec3d(3.0, -2.0, 0.5), Vec3d(1.2, -0.4, 0.05), false);
    WarmResetResult warm;
    require(ComputeWarmReset(prev, &warm), "warm reset for predictor failed");

    // Anchor IMU lies slightly before posterior timestamp (realistic scan-end interpolation bracket).
    IMU anchor_imu(9.998, Vec3d(0.05, -0.02, 0.2), Vec3d(0.1, -0.2, 9.81));
    LioStateUpdate seed_update;
    seed_update.state = warm.current;
    seed_update.sequence = 1;
    seed_update.last_accepted_lidar_stamp = warm.current.nav.timestamp_;
    seed_update.gyro_measurement_variance = Vec3d::Constant(1e-5);
    seed_update.has_lidar_correction = true;
    seed_update.angular_velocity = anchor_imu.gyro_ - warm.current.nav.bg_;

    ImuOdomPredictor predictor(2.0, 0.5);
    require(predictor.SeedWarmReset(seed_update, anchor_imu), "SeedWarmReset rejected valid state");
    require(predictor.Publishable(), "seeded predictor not immediately publishable");

    // Feed 200Hz IMU samples across and past the boundary.
    for (int i = 1; i <= 40; ++i) {
        const double t = 10.0 + i * 0.005;
        IMU sample(t, Vec3d(0.05, -0.02, 0.2), Vec3d(0.1, -0.2, 9.81));
        require(predictor.Append(sample), "200Hz sample rejected after SeedWarmReset");
        predictor.Advance();
        require(predictor.Publishable() && !predictor.Faulted(),
                "predictor faulted during post-warm-reset propagation");
        near(predictor.Snapshot().nav.timestamp_, t, 1e-12, "timestamp did not advance");
    }
    require(predictor.Snapshot().nav.p_.norm() > 0.05, "seeded predictor did not integrate velocity");
    std::cout << "PASS SeedWarmReset 200Hz continuity verified\n";
}

}  // namespace

int main() {
    try {
        verifyWarmResetCase(SO3::exp(Vec3d(0.25, -0.35, 1.85)),
                            Vec3d(4.2, -1.7, 0.8),
                            Vec3d(1.5, -0.8, 0.25),
                            false, "general_3d_attitude");
        verifyWarmResetCase(SO3::exp(Vec3d(0.1, -0.15, -2.4)),
                            Vec3d(-2.5, 3.1, -0.4),
                            Vec3d(-0.6, 1.1, -0.1),
                            true, "with_gravity_covariance");
        // Near +90 deg pitch triggers fallback to body +Y axis for heading extraction.
        const Mat3d R_pitch90 = (Eigen::AngleAxisd(0.75, Vec3d::UnitZ()) *
                                 Eigen::AngleAxisd(M_PI * 0.5, Vec3d::UnitY()) *
                                 Eigen::AngleAxisd(0.2, Vec3d::UnitX()))
                                    .toRotationMatrix();
        verifyWarmResetCase(SO3(Eigen::Quaterniond(R_pitch90).normalized()),
                            Vec3d(1.0, 2.0, -0.5),
                            Vec3d(0.4, -0.3, 0.9),
                            false, "near_vertical_pitch_y_fallback");
        verifyPredictorWarmSeed();
        verifyWarmResetCase(SO3::exp(Vec3d(0.2, -0.3, 0.8)), Vec3d::Zero(),
                            Vec3d(1.0, 0.2, 0.3), true, "nonvertical_gravity",
                            Vec3d(0.4, 0.2, -9.81));
        // Both sides of the local chart boundary, and a neighborhood of each pole.
        // The finite-difference step remains 1e-6, as in the original regression.
        for (double pitch : {M_PI / 3 - 1e-3, M_PI / 3 + 1e-3,
                             M_PI / 2 - 1e-4, M_PI / 2 + 1e-4,
                             -M_PI / 2 - 1e-4, -M_PI / 2, -M_PI / 2 + 1e-4}) {
            const auto q = Eigen::AngleAxisd(0.75, Vec3d::UnitZ()) *
                           Eigen::AngleAxisd(pitch, Vec3d::UnitY()) *
                           Eigen::AngleAxisd(0.2, Vec3d::UnitX());
            verifyWarmResetCase(SO3(q), Vec3d(1, 2, 3), Vec3d(0.4, -0.3, 0.9),
                                true, "heading_chart_neighborhood", Vec3d(0.4, 0.2, -9.81));
            auto prev = makeCoupledSnapshot(SO3(q), Vec3d::Zero(), Vec3d(1, 2, 3), true);
            WarmResetResult result;
            require(ComputeWarmReset(prev, &result), "chart reset failed");
            require(result.current.covariance.norm() < 100 * prev.covariance.norm(),
                    "ill-conditioned heading covariance");
        }
        std::cout << "ALL WARM RESET TESTS PASSED\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    return 0;
}

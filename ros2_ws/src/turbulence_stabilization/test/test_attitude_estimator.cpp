#include <gtest/gtest.h>

#include <numbers>  // C++20; cpplint does not know it and wants it before the C++ headers.
#include <algorithm>
#include <cmath>

#include "turbulence_stabilization/attitude_estimator.hpp"

using turbulence_stabilization::AttitudeEstimator;

namespace
{

constexpr double kG = 9.80665;
constexpr double kDt = 1.0 / 250.0;  // Gazebo IMU rate
constexpr double kDeg = std::numbers::pi / 180.0;

/// What the accelerometer reads (body axes) for body -> world rotation q and
/// world acceleration a_world: specific force a - g, g = (0, 0, -9.8).
Eigen::Vector3d accel_reading(
  const Eigen::Quaterniond & q, const Eigen::Vector3d & a_world = Eigen::Vector3d::Zero())
{
  return q.conjugate() * (a_world + Eigen::Vector3d(0.0, 0.0, kG));
}

/// Tilt error (rad): angle between the true and the estimated world up,
/// both seen in body axes. Yaw does not enter.
double tilt_error(const Eigen::Quaterniond & truth, const Eigen::Quaterniond & estimate)
{
  const Eigen::Vector3d up_true = truth.conjugate() * Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d up_est = estimate.conjugate() * Eigen::Vector3d::UnitZ();
  return std::acos(std::clamp(up_true.dot(up_est), -1.0, 1.0));
}

double yaw_of(const Eigen::Quaterniond & q)
{
  const Eigen::Vector3d x = q * Eigen::Vector3d::UnitX();
  return std::atan2(x.y(), x.x());
}

/// Feeds `seconds` of samples at rest in orientation q.
void hold(
  AttitudeEstimator & est, const Eigen::Quaterniond & q, double seconds,
  const Eigen::Vector3d & gyro = Eigen::Vector3d::Zero(),
  const Eigen::Vector3d & a_world = Eigen::Vector3d::Zero())
{
  for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) {
    est.update(gyro, accel_reading(q, a_world), kDt);
  }
}

}  // namespace

TEST(AttitudeEstimator, InitializesRollAndPitchFromGravity)
{
  AttitudeEstimator est(3.0, 0.15);
  EXPECT_FALSE(est.initialized());
  const Eigen::Quaterniond truth(
    Eigen::AngleAxisd(-5.0 * kDeg, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(10.0 * kDeg, Eigen::Vector3d::UnitX()));
  est.update(Eigen::Vector3d::Zero(), accel_reading(truth), 0.0);
  ASSERT_TRUE(est.initialized());
  EXPECT_LT(tilt_error(truth, est.orientation()), 1e-6);  // acos resolution near 1 is ~1e-8
}

TEST(AttitudeEstimator, WaitsForAUsableAccelerometerToInitialize)
{
  AttitudeEstimator est(3.0, 0.15);
  // |a| = 1.5 g is outside the 15% tolerance: not used, not initialized.
  est.update(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, 1.5 * kG), kDt);
  EXPECT_FALSE(est.initialized());
}

TEST(AttitudeEstimator, LevelAtRestStaysLevel)
{
  AttitudeEstimator est(3.0, 0.15);
  hold(est, Eigen::Quaterniond::Identity(), 30.0);
  EXPECT_LT(tilt_error(Eigen::Quaterniond::Identity(), est.orientation()), 1e-6);
  EXPECT_LT(est.gyro_bias_rad_s().norm(), 1e-6);
}

TEST(AttitudeEstimator, FollowsAGyroRotation)
{
  AttitudeEstimator est(3.0, 0.15);
  hold(est, Eigen::Quaterniond::Identity(), 1.0);
  // 20 deg/s roll for 1 s with consistent accelerometer readings.
  const double rate = 20.0 * kDeg;
  Eigen::Quaterniond truth = Eigen::Quaterniond::Identity();
  for (int i = 0; i < 250; ++i) {
    truth = truth * Eigen::Quaterniond(Eigen::AngleAxisd(rate * kDt, Eigen::Vector3d::UnitX()));
    est.update(Eigen::Vector3d(rate, 0.0, 0.0), accel_reading(truth), kDt);
  }
  // Not exact: like MahonyAHRS, each update compares the new accelerometer
  // sample with the attitude of the previous sample, so a rotation at rate w
  // shows as a fake tilt error of ~w * dt that the filter partly follows
  // (0.07 deg after this 1 s). A slow error, small against the sway.
  EXPECT_LT(tilt_error(truth, est.orientation()), 0.1 * kDeg);
}

TEST(AttitudeEstimator, LearnsRollAndPitchGyroBias)
{
  AttitudeEstimator est(3.0, 0.15);
  const Eigen::Vector3d bias(0.01, -0.02, 0.0);
  hold(est, Eigen::Quaterniond::Identity(), 60.0, bias);
  EXPECT_NEAR(est.gyro_bias_rad_s().x(), bias.x(), 1e-3);
  EXPECT_NEAR(est.gyro_bias_rad_s().y(), bias.y(), 1e-3);
  EXPECT_LT(tilt_error(Eigen::Quaterniond::Identity(), est.orientation()), 0.1 * kDeg);
}

TEST(AttitudeEstimator, IgnoresAccelerometerOutsideTolerance)
{
  AttitudeEstimator est(1.0, 0.15);
  hold(est, Eigen::Quaterniond::Identity(), 1.0);
  // Reading tilted by 20 deg but with |a| = 1.5 g: must not pull the estimate.
  const Eigen::Vector3d tilted =
    1.5 * kG * Eigen::Vector3d(std::sin(20.0 * kDeg), 0.0, std::cos(20.0 * kDeg));
  for (int i = 0; i < 2500; ++i) {
    est.update(Eigen::Vector3d::Zero(), tilted, kDt);
  }
  EXPECT_LT(tilt_error(Eigen::Quaterniond::Identity(), est.orientation()), 1e-6);
}

// Known limitations (docs/ablation_plan.md section 10). These tests pin the
// current behaviour so a change to it is noticed; they are not goals.

TEST(AttitudeEstimator, KnownLimitationH3YawBiasIsNotObservable)
{
  AttitudeEstimator est(3.0, 0.15);
  const double yaw_bias = 0.01;  // rad/s
  hold(est, Eigen::Quaterniond::Identity(), 60.0, Eigen::Vector3d(0.0, 0.0, yaw_bias));
  // The bias is not learned and the heading drifts by bias * time.
  EXPECT_NEAR(est.gyro_bias_rad_s().z(), 0.0, 1e-6);
  EXPECT_NEAR(yaw_of(est.orientation()), yaw_bias * 60.0, 0.02);
  EXPECT_LT(tilt_error(Eigen::Quaterniond::Identity(), est.orientation()), 1e-3);
}

TEST(AttitudeEstimator, KnownLimitationH4SidewaysAccelerationLeaksIntoTilt)
{
  AttitudeEstimator est(3.0, 0.15);
  hold(est, Eigen::Quaterniond::Identity(), 10.0);
  // 1 m/s^2 sideways for 20 s (a long gust): |a| changes by only 0.5%, so
  // the gate keeps the samples and the estimate tilts towards
  // atan(1 / 9.8) = 5.8 deg although the drone stays level.
  hold(est, Eigen::Quaterniond::Identity(), 20.0, Eigen::Vector3d::Zero(),
    Eigen::Vector3d(1.0, 0.0, 0.0));
  const double err = tilt_error(Eigen::Quaterniond::Identity(), est.orientation());
  EXPECT_GT(err, 4.0 * kDeg);
  EXPECT_LT(err, 6.5 * kDeg);
}

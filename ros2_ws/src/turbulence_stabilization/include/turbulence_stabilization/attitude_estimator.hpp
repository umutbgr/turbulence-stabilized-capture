#pragma once

#include <Eigen/Geometry>

namespace turbulence_stabilization
{

/// 3-axis attitude of the drone body from the IMU (Mahony complementary
/// filter). The gyro is integrated on all three axes (fast, low latency,
/// drifts); the accelerometer gravity vector slowly pulls roll and pitch to
/// the true level and, through the integral term, estimates the gyro bias
/// on those axes. Yaw has no gravity reference: it follows the gyro, and the
/// stabilizer only uses it relative to its own smoothed trajectory.
///
/// Frames: body = IMU frame (FLU in Gazebo/PX4 SITL), world = z up.
class AttitudeEstimator
{
public:
  /// time_constant_s: time constant of the accelerometer correction (s).
  /// accel_tolerance: accelerometer samples with |a| outside
  /// g * (1 +/- tolerance) are not used (the drone is accelerating).
  AttitudeEstimator(double time_constant_s, double accel_tolerance);

  /// gyro_rad_s and accel_m_s2 in body axes. dt: time since the last sample (s).
  /// The first call only initializes roll and pitch from the accelerometer.
  void update(const Eigen::Vector3d & gyro_rad_s, const Eigen::Vector3d & accel_m_s2, double dt);

  bool initialized() const { return initialized_; }

  /// Rotation body -> world.
  const Eigen::Quaterniond & orientation() const { return q_world_body_; }

  const Eigen::Vector3d & gyro_bias_rad_s() const { return bias_; }

private:
  double kp_;
  double ki_;
  double accel_tolerance_;
  bool initialized_;
  double elapsed_s_;
  Eigen::Quaterniond q_world_body_;
  Eigen::Vector3d bias_;
};

}  // namespace turbulence_stabilization

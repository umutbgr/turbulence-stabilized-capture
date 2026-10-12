#include "turbulence_stabilization/attitude_estimator.hpp"

#include <cmath>

namespace turbulence_stabilization
{

namespace
{
constexpr double kGravity = 9.80665;
// For the first seconds the gains are raised, so the gyro bias is learned
// quickly (with the normal gains it takes about 30 s). Wind accelerations
// leak more into the attitude in this phase; the drone is usually still on
// the ground then.
constexpr double kStartupS = 5.0;
constexpr double kStartupGainScale = 4.0;
}

AttitudeEstimator::AttitudeEstimator(double time_constant_s, double accel_tolerance)
// The tilt error decays with rate kp, so kp = 1 / time constant. ki = kp^2 / 4
// makes the error dynamics (a 2nd-order loop) critically damped.
: kp_(1.0 / time_constant_s),
  ki_(0.25 / (time_constant_s * time_constant_s)),
  accel_tolerance_(accel_tolerance),
  initialized_(false),
  elapsed_s_(0.0),
  q_world_body_(Eigen::Quaterniond::Identity()),
  bias_(Eigen::Vector3d::Zero())
{
}

void AttitudeEstimator::update(
  const Eigen::Vector3d & gyro_rad_s, const Eigen::Vector3d & accel_m_s2, double dt)
{
  const double accel_norm = accel_m_s2.norm();
  const bool accel_usable = std::abs(accel_norm - kGravity) <= accel_tolerance_ * kGravity;

  if (!initialized_) {
    if (!accel_usable) {
      return;
    }
    // Roll and pitch from gravity (the accelerometer reads +g along up at
    // rest), ZYX convention. Yaw starts at 0.
    const double roll = std::atan2(accel_m_s2.y(), accel_m_s2.z());
    const double pitch = std::atan2(-accel_m_s2.x(), accel_m_s2.tail<2>().norm());
    q_world_body_ = Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
    initialized_ = true;
    return;
  }
  if (dt <= 0.0) {
    return;
  }
  elapsed_s_ += dt;
  const double scale = elapsed_s_ < kStartupS ? kStartupGainScale : 1.0;

  Eigen::Vector3d omega = gyro_rad_s - bias_;
  if (accel_usable) {
    // World up in body axes, predicted by the current estimate, against the
    // measured one. The cross product is the small rotation (body axes)
    // that takes the estimate to the measurement.
    const Eigen::Vector3d up_estimated = q_world_body_.conjugate() * Eigen::Vector3d::UnitZ();
    const Eigen::Vector3d error = (accel_m_s2 / accel_norm).cross(up_estimated);
    // The integral term is the (negative) gyro bias. Yaw bias is not
    // observable from gravity; the error has no component that drives it
    // when the drone is level.
    bias_ -= scale * scale * ki_ * error * dt;
    omega += scale * kp_ * error;
  }

  const Eigen::Vector3d delta = omega * dt;
  const double angle = delta.norm();
  if (angle > 0.0) {
    q_world_body_ *= Eigen::Quaterniond(Eigen::AngleAxisd(angle, delta / angle));
    q_world_body_.normalize();
  }
}

}  // namespace turbulence_stabilization

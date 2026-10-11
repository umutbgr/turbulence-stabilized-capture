#pragma once

#include <Eigen/Dense>

namespace turbulence_stabilization
{

/// 2-state Kalman filter that estimates the camera rotation about its
/// optical axis (roll) by fusing the gyro (high frequency, low latency, but
/// drifts over time due to bias) with an image-based rotation measurement
/// (low frequency, bias-free but noisy): [theta (roll angle), bias (gyro bias)].
///
/// Gyro integration alone drifts over time; the image measurement alone is
/// noisy and low-rate. Fusing the two (with bias estimation) is the standard
/// method used in real EIS/gimbal systems.
class RollRateFusionFilter
{
public:
  RollRateFusionFilter();

  /// Propagates the state with the roll-axis angular rate (rad/s) from the
  /// IMU. dt: time since the last call to predict (s).
  void predict(double gyro_roll_rate_rad_s, double dt);

  /// Corrects the state with the image-based CUMULATIVE rotation measurement
  /// (sum of frame-to-frame deltas since node start). The filter state is
  /// also cumulative since start, so the two are compared directly.
  /// measurement_variance: noise variance of the measurement (rad^2) -
  /// increase it for noisier / less reliable frames.
  void update(double vision_cumulative_roll_rad, double measurement_variance);

  /// Fused roll estimate accumulated since filter start (rad).
  double accumulated_roll_rad() const { return theta_since_reference_; }

  double gyro_bias_rad_s() const { return bias_; }

private:
  double theta_since_reference_;  // estimated roll (cumulative, since start)
  double bias_;                   // estimated gyro bias (rad/s)
  Eigen::Matrix2d covariance_;
  Eigen::Matrix2d process_noise_;
};

}  // namespace turbulence_stabilization

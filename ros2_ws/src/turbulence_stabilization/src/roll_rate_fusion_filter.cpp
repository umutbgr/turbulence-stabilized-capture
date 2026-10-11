#include "turbulence_stabilization/roll_rate_fusion_filter.hpp"

namespace turbulence_stabilization
{

RollRateFusionFilter::RollRateFusionFilter()
: theta_since_reference_(0.0),
  bias_(0.0)
{
  covariance_ = Eigen::Matrix2d::Identity() * 1e-2;
  // Gyro noise drives theta (scaled by dt); the bias does a slow
  // random walk.
  process_noise_ = Eigen::Matrix2d::Zero();
  process_noise_(0, 0) = 1e-4;  // effect of gyro measurement noise on theta
  process_noise_(1, 1) = 1e-6;  // bias random-walk noise
}

void RollRateFusionFilter::predict(double gyro_roll_rate_rad_s, double dt)
{
  if (dt <= 0.0) {
    return;
  }

  const double corrected_rate = gyro_roll_rate_rad_s - bias_;
  theta_since_reference_ += corrected_rate * dt;

  // State transition: [theta; bias] -> [theta + (rate-bias)*dt; bias]
  // d(theta_next)/d(theta) = 1, d(theta_next)/d(bias) = -dt
  Eigen::Matrix2d f = Eigen::Matrix2d::Identity();
  f(0, 1) = -dt;

  covariance_ = f * covariance_ * f.transpose() + process_noise_ * dt;
}

void RollRateFusionFilter::update(double vision_cumulative_roll_rad, double measurement_variance)
{
  // The measurement observes theta_since_reference_ directly: H = [1, 0].
  const double innovation = vision_cumulative_roll_rad - theta_since_reference_;
  const double s = covariance_(0, 0) + measurement_variance;

  const Eigen::Vector2d kalman_gain(covariance_(0, 0) / s, covariance_(1, 0) / s);

  theta_since_reference_ += kalman_gain(0) * innovation;
  bias_ += kalman_gain(1) * innovation;

  // P = (I - K H) P with H = [1, 0]: subtract K times the first row of P.
  covariance_.noalias() -= kalman_gain * covariance_.row(0);
  // Rounding errors would otherwise make P slightly asymmetric over a long run.
  covariance_(0, 1) = covariance_(1, 0) = 0.5 * (covariance_(0, 1) + covariance_(1, 0));
}

}  // namespace turbulence_stabilization

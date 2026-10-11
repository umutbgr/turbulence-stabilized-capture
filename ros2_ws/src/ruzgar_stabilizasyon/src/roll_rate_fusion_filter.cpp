#include "ruzgar_stabilizasyon/roll_rate_fusion_filter.hpp"

namespace ruzgar_stabilizasyon
{

RollRateFusionFilter::RollRateFusionFilter()
: theta_since_reference_(0.0),
  bias_(0.0)
{
  covariance_ = Eigen::Matrix2d::Identity() * 1e-2;
  // theta surecinde gyro gurultusu (dt ile olceklenir), bias ise yavas
  // random-walk yapar.
  process_noise_ = Eigen::Matrix2d::Zero();
  process_noise_(0, 0) = 1e-4;  // gyro olcum gurultusunun theta'ya etkisi
  process_noise_(1, 1) = 1e-6;  // bias random-walk gurultusu
}

void RollRateFusionFilter::predict(double gyro_roll_rate_rad_s, double dt)
{
  if (dt <= 0.0) {
    return;
  }

  const double corrected_rate = gyro_roll_rate_rad_s - bias_;
  theta_since_reference_ += corrected_rate * dt;

  // Durum gecisi: [theta; bias] -> [theta + (rate-bias)*dt; bias]
  // d(theta_next)/d(theta) = 1, d(theta_next)/d(bias) = -dt
  Eigen::Matrix2d f = Eigen::Matrix2d::Identity();
  f(0, 1) = -dt;

  covariance_ = f * covariance_ * f.transpose() + process_noise_ * dt;
}

void RollRateFusionFilter::update(double vision_cumulative_roll_rad, double measurement_variance)
{
  // Olcum, theta_since_reference_'i direkt gozler: H = [1, 0].
  const double innovation = vision_cumulative_roll_rad - theta_since_reference_;
  const double s = covariance_(0, 0) + measurement_variance;

  const Eigen::Vector2d kalman_gain(covariance_(0, 0) / s, covariance_(1, 0) / s);

  theta_since_reference_ += kalman_gain(0) * innovation;
  bias_ += kalman_gain(1) * innovation;

  Eigen::Matrix2d h = Eigen::Matrix2d::Zero();
  h(0, 0) = 1.0;
  covariance_ = (Eigen::Matrix2d::Identity() - kalman_gain * h.row(0)) * covariance_;
}

}  // namespace ruzgar_stabilizasyon

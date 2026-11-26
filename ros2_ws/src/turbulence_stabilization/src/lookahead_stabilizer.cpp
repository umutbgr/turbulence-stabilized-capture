#include "turbulence_stabilization/lookahead_stabilizer.hpp"

#include <cmath>
#include <stdexcept>

#include "turbulence_stabilization/rotation_stabilizer.hpp"

namespace turbulence_stabilization
{

namespace
{

Eigen::Vector3d log_map(const Eigen::Quaterniond & q)
{
  const Eigen::AngleAxisd aa(q);
  return aa.angle() * aa.axis();
}

Eigen::Quaterniond exp_map(const Eigen::Vector3d & v)
{
  const double angle = v.norm();
  if (angle < 1e-12) {
    return Eigen::Quaterniond::Identity();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, v / angle));
}

}  // namespace

LookaheadStabilizer::LookaheadStabilizer(const LookaheadStabilizerConfig & config)
: config_(config),
  sigma_(config.sigma_frames > 0.0 ? config.sigma_frames : config.delay_frames / 2.0)
{
  if (config_.delay_frames < 1) {
    throw std::invalid_argument("delay_frames must be >= 1");
  }
  if (!(config_.crop > 0.0 && config_.crop <= 1.0)) {
    throw std::invalid_argument("crop must be in (0, 1]");
  }
}

void LookaheadStabilizer::reset()
{
  window_.clear();
  pushed_ = 0;
}

std::optional<LookaheadStabilizer::Output> LookaheadStabilizer::push(
  const Eigen::Quaterniond & camera_orientation, const cv::Matx33d & k,
  const cv::Size & image_size)
{
  const size_t delay = static_cast<size_t>(config_.delay_frames);
  window_.push_back(camera_orientation.normalized());
  ++pushed_;
  if (window_.size() > 2 * delay + 1) {
    window_.pop_front();
  }
  if (pushed_ <= delay) {
    return std::nullopt;
  }
  // The center frame has `delay` frames after it; before it there are
  // `delay` frames once the window is full, fewer at the start.
  const size_t center = window_.size() - 1 - delay;
  const Eigen::Quaterniond & camera = window_[center];

  // Weighted mean in the tangent space at the center frame (small angles).
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  double weight_sum = 0.0;
  for (size_t i = 0; i < window_.size(); ++i) {
    const double d = static_cast<double>(i) - static_cast<double>(center);
    const double w = std::exp(-0.5 * d * d / (sigma_ * sigma_));
    sum += w * log_map(camera.conjugate() * window_[i]);
    weight_sum += w;
  }
  Eigen::Quaterniond target = (camera * exp_map(sum / weight_sum)).normalized();

  bool clamped = false;
  target = fit_in_crop(camera, target, k, image_size, config_.crop, &clamped);
  const double overshoot = crop_overshoot_px(camera, target, k, image_size, config_.crop);
  return Output{pushed_ - 1 - delay, camera, target, overshoot, clamped};
}

}  // namespace turbulence_stabilization

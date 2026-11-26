#include "turbulence_stabilization/rotation_stabilizer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace turbulence_stabilization
{

namespace
{

cv::Matx33d to_cv(const Eigen::Matrix3d & m)
{
  return {m(0, 0), m(0, 1), m(0, 2), m(1, 0), m(1, 1), m(1, 2), m(2, 0), m(2, 1), m(2, 2)};
}

/// Corners of the centered crop window (pixels). A homography maps the
/// rectangle to a quadrilateral, so its corners decide whether it fits.
std::array<cv::Vec3d, 4> crop_corners(const cv::Size & size, double crop)
{
  const double mx = size.width * (1.0 - crop) / 2.0;
  const double my = size.height * (1.0 - crop) / 2.0;
  return {{{mx, my, 1.0}, {size.width - mx, my, 1.0}, {size.width - mx, size.height - my, 1.0},
    {mx, size.height - my, 1.0}}};
}

/// Pixel of the real image that the target camera sees at pixel p.
cv::Point2d to_real_image(const cv::Matx33d & target_to_real, const cv::Vec3d & p)
{
  const cv::Vec3d q = target_to_real * p;
  return {q[0] / q[2], q[1] / q[2]};
}

cv::Matx33d target_to_real(
  const Eigen::Quaterniond & real, const Eigen::Quaterniond & target, const cv::Matx33d & k)
{
  return k * to_cv((real.conjugate() * target).toRotationMatrix()) * k.inv();
}

}  // namespace

double crop_overshoot_px(
  const Eigen::Quaterniond & real, const Eigen::Quaterniond & target, const cv::Matx33d & k,
  const cv::Size & size, double crop)
{
  const cv::Matx33d h = target_to_real(real, target, k);
  double overshoot = -std::numeric_limits<double>::infinity();
  for (const auto & corner : crop_corners(size, crop)) {
    const cv::Point2d p = to_real_image(h, corner);
    overshoot = std::max({overshoot, -p.x, p.x - size.width, -p.y, p.y - size.height});
  }
  return overshoot;
}

Eigen::Quaterniond fit_in_crop(
  const Eigen::Quaterniond & real, const Eigen::Quaterniond & target, const cv::Matx33d & k,
  const cv::Size & size, double crop, bool * clamped)
{
  if (clamped != nullptr) {
    *clamped = false;
  }
  if (crop_overshoot_px(real, target, k, size, crop) <= 0.0) {
    return target;
  }
  // target.slerp(t, real): t = 0 the target, t = 1 the real view (fits).
  double lo = 0.0;
  double hi = 1.0;
  for (int it = 0; it < 30; ++it) {
    const double mid = 0.5 * (lo + hi);
    if (crop_overshoot_px(real, target.slerp(mid, real), k, size, crop) > 0.0) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  if (clamped != nullptr) {
    *clamped = true;
  }
  return target.slerp(hi, real).normalized();
}

cv::Matx33d stabilizing_homography(
  const Eigen::Quaterniond & real, const Eigen::Quaterniond & target, const cv::Matx33d & k,
  const cv::Size & size, double crop)
{
  // A pixel p of the real image sees the world ray R_real * K^-1 * p; the
  // target camera images that ray at K * R_target^T * R_real * K^-1 * p.
  // The crop window is then scaled to the full frame about the image center.
  const Eigen::Quaterniond correction = target.conjugate() * real;
  const double s = 1.0 / crop;
  const cv::Matx33d zoom(
    s, 0, size.width / 2.0 * (1.0 - s),
    0, s, size.height / 2.0 * (1.0 - s),
    0, 0, 1);
  return zoom * k * to_cv(correction.toRotationMatrix()) * k.inv();
}

Eigen::Quaterniond body_from_optical(double mount_roll, double mount_pitch, double mount_yaw)
{
  // SDF pose rotation: R = Rz(yaw) * Ry(pitch) * Rx(roll).
  const Eigen::Quaterniond body_from_link =
    Eigen::AngleAxisd(mount_yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(mount_pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(mount_roll, Eigen::Vector3d::UnitX());
  // Columns: optical x (right) = link -y, optical y (down) = link -z,
  // optical z (forward) = link +x.
  Eigen::Matrix3d link_from_optical;
  link_from_optical << 0, 0, 1,
    -1, 0, 0,
    0, -1, 0;
  return body_from_link * Eigen::Quaterniond(link_from_optical);
}

RotationStabilizer::RotationStabilizer(const RotationStabilizerConfig & config)
: config_(config)
{
  if (!(config_.crop > 0.0 && config_.crop <= 1.0)) {
    throw std::invalid_argument("crop must be in (0, 1]");
  }
  // The inner region is only used by the crop-aware filter.
  if (config_.smoothing == RotationStabilizerConfig::Smoothing::kCropAware &&
    !(config_.inner_region >= config_.crop && config_.inner_region <= 1.0))
  {
    throw std::invalid_argument("inner_region must be in [crop, 1]");
  }
  if (!(config_.decay >= 0.0 && config_.decay <= 1.0)) {
    throw std::invalid_argument("decay must be in [0, 1]");
  }
  if (!(config_.beta > 0.0)) {
    throw std::invalid_argument("beta must be > 0");
  }
  if (!(config_.ema_alpha > 0.0 && config_.ema_alpha <= 1.0)) {
    throw std::invalid_argument("ema_alpha must be in (0, 1]");
  }
}

void RotationStabilizer::reset()
{
  smoothed_.reset();
  virtual_.reset();
  velocity_ = Eigen::Quaterniond::Identity();
  band_weight_ = 0.0;
}

Eigen::Quaterniond RotationStabilizer::leveled(const Eigen::Quaterniond & orientation) const
{
  if (!config_.level_horizon) {
    return orientation;
  }
  // Keep the optical axis, but turn the image about it so that image "down"
  // points as close to world down as possible.
  const Eigen::Vector3d z = orientation.toRotationMatrix().col(2);
  const Eigen::Vector3d down = -Eigen::Vector3d::UnitZ();
  // Looking (almost) straight up or down there is no horizon to level.
  if (std::abs(z.dot(down)) >= 0.95) {
    return orientation;
  }
  const Eigen::Vector3d y = (down - down.dot(z) * z).normalized();
  Eigen::Matrix3d level;
  level.col(0) = y.cross(z);
  level.col(1) = y;
  level.col(2) = z;
  return Eigen::Quaterniond(level);
}

Eigen::Quaterniond RotationStabilizer::update_crop_aware(
  const Eigen::Quaterniond & camera, const cv::Matx33d & k, const cv::Size & size)
{
  if (!virtual_.has_value()) {
    virtual_ = camera;
    velocity_ = Eigen::Quaterniond::Identity();
    previous_camera_ = camera;
    band_weight_ = 0.0;
    return *virtual_;
  }
  // Hypothesis: the virtual camera keeps its angular velocity.
  const Eigen::Quaterniond hypothesis = *virtual_ * velocity_;
  // Protrusion w of its crop window beyond the inner region, as a fraction
  // of the outer band: 0 inside, 1 at the frame edge.
  const double band_x = std::max(size.width * (1.0 - config_.inner_region) / 2.0, 1e-9);
  const double band_y = std::max(size.height * (1.0 - config_.inner_region) / 2.0, 1e-9);
  const cv::Matx33d h = target_to_real(camera, hypothesis, k);
  double w = 0.0;
  for (const auto & corner : crop_corners(size, config_.crop)) {
    const cv::Point2d p = to_real_image(h, corner);
    w = std::max({w, (band_x - p.x) / band_x, (p.x - (size.width - band_x)) / band_x,
          (band_y - p.y) / band_y, (p.y - (size.height - band_y)) / band_y});
  }
  w = std::clamp(w, 0.0, 1.0);
  band_weight_ = w;

  if (w <= 0.0) {
    // Inside the inner region: let the motion die out (tripod-like).
    velocity_ = Eigen::Quaterniond::Identity().slerp(config_.decay, velocity_);
  } else {
    // The change that keeps the crop window fixed relative to the real
    // image, mixed in more strongly the closer the window gets to the edge.
    const Eigen::Quaterniond follow =
      virtual_->conjugate() * camera * previous_camera_.conjugate() * *virtual_;
    velocity_ = follow.slerp(1.0 - std::pow(w, config_.beta), velocity_);
  }
  virtual_ = (*virtual_ * velocity_).normalized();
  previous_camera_ = camera;
  return *virtual_;
}

cv::Matx33d RotationStabilizer::update(
  const Eigen::Quaterniond & camera_orientation, const cv::Matx33d & k,
  const cv::Size & image_size)
{
  using Smoothing = RotationStabilizerConfig::Smoothing;
  if (config_.smoothing == Smoothing::kCropAware) {
    target_ = update_crop_aware(camera_orientation, k, image_size);
  } else {
    // Same low-pass as the translation smoother, on the rotation group:
    // jitter = real orientation minus its smoothed trajectory.
    smoothed_ = smoothed_.has_value() ?
      smoothed_->slerp(config_.ema_alpha, camera_orientation).normalized() :
      camera_orientation;
    target_ = leveled(*smoothed_);
  }

  correction_angle_rad_ =
    Eigen::AngleAxisd(target_.conjugate() * camera_orientation).angle();
  edge_overshoot_px_ =
    crop_overshoot_px(camera_orientation, target_, k, image_size, config_.crop);
  return stabilizing_homography(camera_orientation, target_, k, image_size, config_.crop);
}

}  // namespace turbulence_stabilization

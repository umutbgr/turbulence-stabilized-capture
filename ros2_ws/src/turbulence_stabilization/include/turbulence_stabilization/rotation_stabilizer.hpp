#pragma once

#include <optional>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace turbulence_stabilization
{

/// Rotation camera optical frame -> body, for a camera link mounted with
/// roll/pitch/yaw (SDF convention, rad) on the body. The Gazebo camera looks
/// along its link +x with image up = link +z; the optical frame is
/// x right, y down, z forward (the frame of the camera matrix K).
Eigen::Quaterniond body_from_optical(double mount_roll, double mount_pitch, double mount_yaw);

/// How far (px) the centered crop window (fraction `crop` of the frame) of a
/// camera at `target` reaches beyond the real image taken at `real`
/// (orientations optical -> world). <= 0: inside; > 0: border visible.
[[nodiscard]] double crop_overshoot_px(
  const Eigen::Quaterniond & real, const Eigen::Quaterniond & target, const cv::Matx33d & k,
  const cv::Size & size, double crop);

/// `target` pulled toward `real` (SLERP) just enough that the crop window
/// fits inside the real image (bisection, ~1e-9 of the way); `target`
/// itself if it already fits. Sets `clamped` (if given) to whether it moved.
[[nodiscard]] Eigen::Quaterniond fit_in_crop(
  const Eigen::Quaterniond & real, const Eigen::Quaterniond & target, const cv::Matx33d & k,
  const cv::Size & size, double crop, bool * clamped = nullptr);

/// Homography real image -> stabilized output: re-projects the image taken at
/// `real` as seen from `target` (H = Z * K * R_target^T * R_real * K^-1) and
/// scales the centered crop window to the full frame (Z).
[[nodiscard]] cv::Matx33d stabilizing_homography(
  const Eigen::Quaterniond & real, const Eigen::Quaterniond & target, const cv::Matx33d & k,
  const cv::Size & size, double crop);

struct RotationStabilizerConfig
{
  enum class Smoothing
  {
    /// Per-frame SLERP low-pass of the camera orientation (the older method).
    kEma,
    /// Crop-aware non-linear filter of Bell, Troccoli and Pulli, "A
    /// Non-Linear Filter for Gyroscope-Based Video Stabilization", ECCV 2014.
    kCropAware,
  };

  Smoothing smoothing = Smoothing::kCropAware;
  /// kEma: smoothing factor per frame, lower = smoother (more lag).
  double ema_alpha = 0.15;
  /// kEma: keep the image horizon level (turn the target about its optical
  /// axis so that image "down" is world down). Not used by kCropAware: in a
  /// crosswind lean the levelling turn uses up the crop margin that holds
  /// the view still (see LOG.md, 2026-10-16); the horizon then follows the
  /// drone's slow lean without shaking.
  bool level_horizon = true;
  /// Output = this centered fraction of the input frame, scaled back to the
  /// full size. 1 = no crop. The rest is the margin the correction can use.
  double crop = 0.8;
  /// kCropAware: inner (static) region as a fraction of the frame, between
  /// crop and 1. While the crop window stays inside it, the virtual camera
  /// slows down to a stop; in the outer band it is pulled to the real motion.
  double inner_region = 0.9;
  /// kCropAware: per-frame decay of the virtual camera's angular change
  /// inside the inner region.
  double decay = 0.95;
  /// kCropAware: sharpness of the pull in the outer band (alpha = 1 - w^beta).
  double beta = 2.0;
};

/// 3-axis rotation stabilization (the method of gyro-based EIS such as
/// Gyroflow): the camera orientation from the gyro is smoothed, and each
/// frame is re-projected from its real orientation to the smoothed one with
/// the homography H = Z * K * R_target^T * R_real * K^-1 (Z: crop zoom).
/// Unlike a 2D roll + shift correction, this also removes pitch/yaw sway
/// correctly (with the perspective of a wide-angle lens), and needs no
/// image texture.
class RotationStabilizer
{
public:
  /// Throws std::invalid_argument for an inconsistent config.
  explicit RotationStabilizer(const RotationStabilizerConfig & config);

  /// camera_orientation: optical frame -> world at the frame time.
  /// Returns the homography (real image -> stabilized image) for K.
  [[nodiscard]] cv::Matx33d update(
    const Eigen::Quaterniond & camera_orientation, const cv::Matx33d & k,
    const cv::Size & image_size);

  /// Orientation the last output image was rendered from (optical -> world).
  [[nodiscard]] const Eigen::Quaterniond & target_orientation() const { return target_; }

  /// Rotation angle (rad) between the real and the target orientation of the
  /// last frame: the size of the applied correction.
  [[nodiscard]] double correction_angle_rad() const { return correction_angle_rad_; }

  /// How far (px) the crop window of the last frame reaches beyond the input
  /// frame. <= 0: inside; > 0: replicated border pixels are visible.
  [[nodiscard]] double edge_overshoot_px() const { return edge_overshoot_px_; }
  /// kCropAware: how far the crop window of the last frame's hypothesis
  /// reached into the outer band: 0 = inside the inner region (view held
  /// still), 1 = at the frame edge (view follows the real motion fully).
  /// Always 0 for kEma. Diagnostic for the ablation study.
  [[nodiscard]] double band_weight() const { return band_weight_; }

  void reset();

private:
  [[nodiscard]] Eigen::Quaterniond leveled(const Eigen::Quaterniond & orientation) const;
  [[nodiscard]] Eigen::Quaterniond update_crop_aware(
    const Eigen::Quaterniond & camera, const cv::Matx33d & k, const cv::Size & size);

  RotationStabilizerConfig config_;
  std::optional<Eigen::Quaterniond> smoothed_;  // kEma: low-passed orientation
  std::optional<Eigen::Quaterniond> virtual_;   // kCropAware: virtual camera
  Eigen::Quaterniond velocity_ = Eigen::Quaterniond::Identity();  // per-frame change of virtual_
  Eigen::Quaterniond previous_camera_ = Eigen::Quaterniond::Identity();
  Eigen::Quaterniond target_ = Eigen::Quaterniond::Identity();
  double correction_angle_rad_ = 0.0;
  double edge_overshoot_px_ = 0.0;
  double band_weight_ = 0.0;
};

}  // namespace turbulence_stabilization

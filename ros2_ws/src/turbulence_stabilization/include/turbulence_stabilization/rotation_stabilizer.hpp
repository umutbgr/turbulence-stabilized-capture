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

/// 3-axis rotation stabilization (the method of gyro-based EIS such as
/// Gyroflow): the camera orientation from the gyro is smoothed (SLERP
/// low-pass), and each frame is re-projected from its real orientation to
/// the smoothed one with the homography H = K * R_target^T * R_real * K^-1.
/// Unlike a 2D roll + shift correction, this also removes pitch/yaw sway
/// correctly (with the perspective of a wide-angle lens), and needs no
/// image texture.
class RotationStabilizer
{
public:
  /// smoothing_alpha: 0-1 per frame, lower = smoother (more lag).
  /// level_horizon: keep the image horizon level (removes the roll of the
  /// smoothed orientation about the optical axis, relative to world up).
  RotationStabilizer(double smoothing_alpha, bool level_horizon);

  /// camera_orientation: optical frame -> world at the frame time.
  /// Returns the homography (real image -> stabilized image) for K.
  cv::Matx33d update(const Eigen::Quaterniond & camera_orientation, const cv::Matx33d & k);

  /// Orientation the last output image was rendered from (optical -> world).
  const Eigen::Quaterniond & target_orientation() const { return target_; }

  /// Rotation angle (rad) between the real and the target orientation of the
  /// last frame: the size of the applied correction.
  double correction_angle_rad() const { return correction_angle_rad_; }

  void reset() { smoothed_.reset(); }

private:
  double alpha_;
  bool level_horizon_;
  std::optional<Eigen::Quaterniond> smoothed_;
  Eigen::Quaterniond target_;
  double correction_angle_rad_;
};

}  // namespace turbulence_stabilization

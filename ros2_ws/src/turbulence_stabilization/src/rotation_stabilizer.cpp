#include "turbulence_stabilization/rotation_stabilizer.hpp"

#include <cmath>

namespace turbulence_stabilization
{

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

RotationStabilizer::RotationStabilizer(double smoothing_alpha, bool level_horizon)
: alpha_(smoothing_alpha),
  level_horizon_(level_horizon),
  target_(Eigen::Quaterniond::Identity()),
  correction_angle_rad_(0.0)
{
}

cv::Matx33d RotationStabilizer::update(
  const Eigen::Quaterniond & camera_orientation, const cv::Matx33d & k)
{
  // Same low-pass as the translation smoother, on the rotation group:
  // jitter = real orientation minus its smoothed trajectory.
  if (!smoothed_.has_value()) {
    smoothed_ = camera_orientation;
  } else {
    smoothed_ = smoothed_->slerp(alpha_, camera_orientation).normalized();
  }
  target_ = *smoothed_;

  if (level_horizon_) {
    // Keep the smoothed optical axis, but turn the image about it so that
    // image "down" points as close to world down as possible.
    const Eigen::Matrix3d smoothed = smoothed_->toRotationMatrix();
    const Eigen::Vector3d z = smoothed.col(2);
    const Eigen::Vector3d down = -Eigen::Vector3d::UnitZ();
    // Looking (almost) straight up or down there is no horizon to level.
    if (std::abs(z.dot(down)) < 0.95) {
      const Eigen::Vector3d y = (down - down.dot(z) * z).normalized();
      Eigen::Matrix3d level;
      level.col(0) = y.cross(z);
      level.col(1) = y;
      level.col(2) = z;
      target_ = Eigen::Quaterniond(level);
    }
  }

  // A pixel p of the real image sees the world ray R_real * K^-1 * p; the
  // target camera images that ray at K * R_target^T * R_real * K^-1 * p.
  const Eigen::Quaterniond correction = target_.conjugate() * camera_orientation;
  correction_angle_rad_ = Eigen::AngleAxisd(correction).angle();
  const Eigen::Matrix3d r = correction.toRotationMatrix();
  const cv::Matx33d r_cv(
    r(0, 0), r(0, 1), r(0, 2),
    r(1, 0), r(1, 1), r(1, 2),
    r(2, 0), r(2, 1), r(2, 2));
  return k * r_cv * k.inv();
}

}  // namespace turbulence_stabilization

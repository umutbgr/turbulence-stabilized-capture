#include <gtest/gtest.h>

#include <numbers>  // C++20; cpplint does not know it and wants it before the C++ headers.
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>
#include <vector>

#include "turbulence_stabilization/rotation_stabilizer.hpp"

namespace
{

using turbulence_stabilization::RotationStabilizer;
using turbulence_stabilization::RotationStabilizerConfig;

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kFps = 30.0;
const cv::Size kSize{1280, 960};

cv::Matx33d camera_matrix()
{
  const double f = kSize.width / (2.0 * std::tan(1.74 / 2.0));
  return {f, 0, kSize.width / 2.0, 0, f, kSize.height / 2.0, 0, 0, 1};
}

/// Forward-looking camera (optical -> world) with a body yaw/pitch/roll.
Eigen::Quaterniond camera_at(double yaw_rad, double pitch_rad, double roll_rad = 0.0)
{
  const Eigen::Quaterniond body = Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch_rad, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll_rad, Eigen::Vector3d::UnitX());
  return body * turbulence_stabilization::body_from_optical(0.0, 0.0, 0.0);
}

double rms_step_deg(const std::vector<Eigen::Quaterniond> & orientations, size_t skip)
{
  double sum = 0.0;
  size_t count = 0;
  for (size_t i = skip + 1; i < orientations.size(); ++i) {
    const double a = Eigen::AngleAxisd(orientations[i - 1].conjugate() * orientations[i]).angle();
    sum += a * a;
    ++count;
  }
  return std::sqrt(sum / static_cast<double>(count)) / kDeg;
}

}  // namespace

// A sway that fits in the crop margin is held still (tripod-like), and the
// crop window never leaves the input frame.
TEST(RotationStabilizerCropAware, SmallSwayIsHeldStill)
{
  RotationStabilizer stabilizer({});
  std::vector<Eigen::Quaterniond> real;
  std::vector<Eigen::Quaterniond> output;
  for (int i = 0; i < 300; ++i) {
    const double t = i / kFps;
    real.push_back(camera_at(
      2.0 * kDeg * std::sin(2 * std::numbers::pi * 0.5 * t),
      1.0 * kDeg * std::sin(2 * std::numbers::pi * 1.1 * t)));
    std::ignore = stabilizer.update(real.back(), camera_matrix(), kSize);
    output.push_back(stabilizer.target_orientation());
    EXPECT_LE(stabilizer.edge_overshoot_px(), 0.0) << "frame " << i;
  }
  EXPECT_LT(rms_step_deg(output, 60), 0.1 * rms_step_deg(real, 60));
}

// A large, smoothly starting pan is followed: the correction stays within
// the crop margin and the crop window stays inside the input frame.
TEST(RotationStabilizerCropAware, LargePanIsFollowedInsideTheFrame)
{
  RotationStabilizer stabilizer({});
  double yaw = 0.0;
  for (int i = 0; i < 180; ++i) {
    const double rate = 30.0 * kDeg * std::min(1.0, i / kFps);  // ramps up to 30 deg/s in 1 s
    yaw += rate / kFps;
    std::ignore = stabilizer.update(camera_at(yaw, 0.0), camera_matrix(), kSize);
    EXPECT_LE(stabilizer.edge_overshoot_px(), 0.0) << "frame " << i;
  }
  EXPECT_GT(yaw, 70.0 * kDeg);
  EXPECT_LT(stabilizer.correction_angle_rad(), 15.0 * kDeg);
}

// A steady crosswind lean with sway is held still like a level camera:
// the horizon keeps the lean (no levelling in this mode) but does not shake,
// and the border stays hidden.
TEST(RotationStabilizerCropAware, LeanWithSwayIsHeldStill)
{
  RotationStabilizer stabilizer({});
  std::vector<Eigen::Quaterniond> real;
  std::vector<Eigen::Quaterniond> output;
  for (int i = 0; i < 300; ++i) {
    const double t = i / kFps;
    real.push_back(camera_at(
        1.0 * kDeg * std::sin(2 * std::numbers::pi * 0.5 * t),
        0.5 * kDeg * std::sin(2 * std::numbers::pi * 1.1 * t),
        7.0 * kDeg + 0.5 * kDeg * std::sin(2 * std::numbers::pi * 0.7 * t)));
    std::ignore = stabilizer.update(real.back(), camera_matrix(), kSize);
    output.push_back(stabilizer.target_orientation());
    EXPECT_LE(stabilizer.edge_overshoot_px(), 0.0) << "frame " << i;
  }
  EXPECT_LT(rms_step_deg(output, 60), 0.1 * rms_step_deg(real, 60));
}

// band_weight() tells whether the view is held still (0) or follows (> 0):
// a small sway stays in the inner region, a large pan reaches the band.
TEST(RotationStabilizerCropAware, BandWeightShowsHoldOrFollow)
{
  RotationStabilizer small({});
  double max_small = 0.0;
  for (int i = 0; i < 300; ++i) {
    const double t = i / kFps;
    std::ignore = small.update(
      camera_at(2.0 * kDeg * std::sin(2 * std::numbers::pi * 0.5 * t), 0.0),
      camera_matrix(), kSize);
    max_small = std::max(max_small, small.band_weight());
  }
  EXPECT_EQ(max_small, 0.0);

  RotationStabilizer pan({});
  double yaw = 0.0;
  double max_pan = 0.0;
  for (int i = 0; i < 180; ++i) {
    yaw += 30.0 * kDeg / kFps;
    std::ignore = pan.update(camera_at(yaw, 0.0), camera_matrix(), kSize);
    max_pan = std::max(max_pan, pan.band_weight());
    EXPECT_GE(pan.band_weight(), 0.0);
    EXPECT_LE(pan.band_weight(), 1.0);
  }
  EXPECT_GT(max_pan, 0.5);
}

// The output is the crop window scaled to the full frame: with no rotation,
// the window's corner maps to the output corner and the center stays.
TEST(RotationStabilizer, CropIsZoomedToTheFullFrame)
{
  RotationStabilizer stabilizer({.smoothing = RotationStabilizerConfig::Smoothing::kEma});
  const cv::Matx33d h = stabilizer.update(camera_at(0.0, 0.0), camera_matrix(), kSize);
  const auto map = [&h](double x, double y) {
      const cv::Vec3d p = h * cv::Vec3d(x, y, 1.0);
      return cv::Point2d(p[0] / p[2], p[1] / p[2]);
    };
  const cv::Point2d corner = map(0.1 * kSize.width, 0.1 * kSize.height);
  const cv::Point2d center = map(kSize.width / 2.0, kSize.height / 2.0);
  EXPECT_NEAR(corner.x, 0.0, 1e-6);
  EXPECT_NEAR(corner.y, 0.0, 1e-6);
  EXPECT_NEAR(center.x, kSize.width / 2.0, 1e-6);
  EXPECT_NEAR(center.y, kSize.height / 2.0, 1e-6);
}

TEST(RotationStabilizer, RejectsInvalidConfig)
{
  EXPECT_THROW(RotationStabilizer({.crop = 0.0}), std::invalid_argument);
  EXPECT_THROW(RotationStabilizer({.crop = 0.8, .inner_region = 0.7}), std::invalid_argument);
  EXPECT_THROW(RotationStabilizer({.decay = 1.5}), std::invalid_argument);
  EXPECT_THROW(RotationStabilizer({.beta = 0.0}), std::invalid_argument);
}

// The inner region only matters for the crop-aware filter: the EMA without
// crop (the demo's setting) must be accepted with the default inner region.
TEST(RotationStabilizer, EmaWithoutCropIsValid)
{
  EXPECT_NO_THROW(
    RotationStabilizer({.smoothing = RotationStabilizerConfig::Smoothing::kEma, .crop = 1.0}));
}

// Camera mount axes: optical x right, y down, z forward (SDF link x forward).
TEST(BodyFromOptical, ForwardAndDownwardMounts)
{
  using turbulence_stabilization::body_from_optical;
  const Eigen::Matrix3d fwd = body_from_optical(0.0, 0.0, 0.0).toRotationMatrix();
  EXPECT_TRUE(fwd.col(0).isApprox(-Eigen::Vector3d::UnitY(), 1e-12));  // right = body -y (FLU)
  EXPECT_TRUE(fwd.col(1).isApprox(-Eigen::Vector3d::UnitZ(), 1e-12));  // down = body -z
  EXPECT_TRUE(fwd.col(2).isApprox(Eigen::Vector3d::UnitX(), 1e-12));   // forward = body +x
  // x500_mono_cam_down: pitch +90 deg about link y looks straight down.
  const Eigen::Matrix3d down =
    body_from_optical(0.0, std::numbers::pi / 2.0, 0.0).toRotationMatrix();
  EXPECT_TRUE(down.col(2).isApprox(-Eigen::Vector3d::UnitZ(), 1e-12));
  EXPECT_TRUE(down.col(0).isApprox(-Eigen::Vector3d::UnitY(), 1e-12));  // image right = body right
}

TEST(FitInCrop, KeepsAFittingTargetAndClampsALargeOne)
{
  using turbulence_stabilization::crop_overshoot_px;
  using turbulence_stabilization::fit_in_crop;
  const Eigen::Quaterniond real = camera_at(0.0, 0.0);
  bool clamped = true;
  const Eigen::Quaterniond small = camera_at(1.0 * kDeg, 0.0);
  EXPECT_TRUE(fit_in_crop(real, small, camera_matrix(), kSize, 0.8, &clamped).isApprox(small));
  EXPECT_FALSE(clamped);
  // 15 deg is far beyond the ~6.8 deg margin of the 80% crop.
  const Eigen::Quaterniond large = camera_at(15.0 * kDeg, 0.0, 10.0 * kDeg);
  const Eigen::Quaterniond fitted = fit_in_crop(real, large, camera_matrix(), kSize, 0.8, &clamped);
  EXPECT_TRUE(clamped);
  const double overshoot = crop_overshoot_px(real, fitted, camera_matrix(), kSize, 0.8);
  EXPECT_LE(overshoot, 0.0);
  EXPECT_GT(overshoot, -1.0);  // at the edge, not pulled further than needed
}

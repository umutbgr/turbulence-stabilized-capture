#include <gtest/gtest.h>

#include <numbers>  // C++20; cpplint does not know it and wants it before the C++ headers.
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

#include "turbulence_stabilization/lookahead_stabilizer.hpp"
#include "turbulence_stabilization/rotation_stabilizer.hpp"

namespace
{

using turbulence_stabilization::LookaheadStabilizer;
using turbulence_stabilization::LookaheadStabilizerConfig;

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kFps = 30.0;
const cv::Size kSize{1280, 960};

cv::Matx33d camera_matrix()
{
  const double f = kSize.width / (2.0 * std::tan(1.74 / 2.0));
  return {f, 0, kSize.width / 2.0, 0, f, kSize.height / 2.0, 0, 0, 1};
}

Eigen::Quaterniond camera_at(double yaw_rad, double pitch_rad, double roll_rad = 0.0)
{
  const Eigen::Quaterniond body = Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch_rad, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll_rad, Eigen::Vector3d::UnitX());
  return body * turbulence_stabilization::body_from_optical(0.0, 0.0, 0.0);
}

}  // namespace

// Frame i comes out when frame i + delay has been pushed, in order.
TEST(LookaheadStabilizer, OutputIsDelayedAndInOrder)
{
  LookaheadStabilizer s({.delay_frames = 4});
  for (size_t i = 0; i < 20; ++i) {
    const auto out = s.push(camera_at(0.01 * i, 0.0), camera_matrix(), kSize);
    if (i < 4) {
      EXPECT_FALSE(out.has_value()) << i;
    } else {
      ASSERT_TRUE(out.has_value()) << i;
      EXPECT_EQ(out->index, i - 4);
      EXPECT_TRUE(out->camera.isApprox(camera_at(0.01 * (i - 4), 0.0)));
    }
  }
}

// A steady pan is linear in the window, so the centered mean is the frame
// itself: no lag, no correction.
TEST(LookaheadStabilizer, SteadyPanHasNoLag)
{
  LookaheadStabilizer s({.delay_frames = 6});
  for (int i = 0; i < 90; ++i) {
    const auto out = s.push(camera_at(20.0 * kDeg * i / kFps, 0.0), camera_matrix(), kSize);
    if (out.has_value() && out->index >= 6) {
      EXPECT_LT(Eigen::AngleAxisd(out->target.conjugate() * out->camera).angle(), 0.01 * kDeg)
        << "frame " << out->index;
    }
  }
}

// Fast jitter on a slow sway: the output follows the slow sway (no lag, the
// Gaussian only slightly shrinks it), the jitter is gone, and the crop
// window stays inside the frame.
TEST(LookaheadStabilizer, FastJitterIsRemoved)
{
  LookaheadStabilizer s({.delay_frames = 6});
  std::vector<Eigen::Quaterniond> slow;
  double sum_sq = 0.0;
  int count = 0;
  for (int i = 0; i < 300; ++i) {
    const double t = i / kFps;
    const double yaw = 3.0 * kDeg * std::sin(2 * std::numbers::pi * 0.3 * t);
    const double pitch = 4.0 * kDeg * std::sin(2 * std::numbers::pi * 0.2 * t);
    const double jitter = 0.4 * kDeg * ((i % 2 == 0) ? 1.0 : -1.0);
    slow.push_back(camera_at(yaw, pitch));
    const auto out = s.push(camera_at(yaw + jitter, pitch - jitter), camera_matrix(), kSize);
    if (out.has_value()) {
      EXPECT_LE(out->overshoot_px, 1e-6) << "frame " << out->index;
      if (out->index >= 6) {
        const double e = Eigen::AngleAxisd(slow[out->index].conjugate() * out->target).angle();
        sum_sq += e * e;
        ++count;
      }
    }
  }
  ASSERT_GT(count, 200);
  EXPECT_LT(std::sqrt(sum_sq / count), 0.1 * kDeg);  // the jitter itself is 0.57 deg
}

// A jitter larger than the crop margin is clamped: the window ends exactly
// at the frame edge instead of showing the border.
TEST(LookaheadStabilizer, LargeJitterIsClampedInsideTheFrame)
{
  LookaheadStabilizer s({.delay_frames = 6});
  int clamped = 0;
  for (int i = 0; i < 120; ++i) {
    const double jitter = 12.0 * kDeg * ((i % 2 == 0) ? 1.0 : -1.0);
    const auto out = s.push(camera_at(jitter, 0.0), camera_matrix(), kSize);
    if (out.has_value()) {
      EXPECT_LE(out->overshoot_px, 1e-3) << "frame " << out->index;
      clamped += out->clamped ? 1 : 0;
    }
  }
  EXPECT_GT(clamped, 50);
}

TEST(LookaheadStabilizer, RejectsInvalidConfig)
{
  EXPECT_THROW(LookaheadStabilizer({.delay_frames = 0}), std::invalid_argument);
  EXPECT_THROW(LookaheadStabilizer({.crop = 1.5}), std::invalid_argument);
}

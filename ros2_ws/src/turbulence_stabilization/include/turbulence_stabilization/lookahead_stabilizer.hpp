#pragma once

#include <cstddef>
#include <deque>
#include <optional>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace turbulence_stabilization
{

struct LookaheadStabilizerConfig
{
  /// Output delay in frames. Frame i is rendered when frame i + delay_frames
  /// has arrived, so its smoothed orientation can use that many future
  /// frames. Latency added = delay_frames / fps.
  int delay_frames = 6;
  /// Standard deviation of the Gaussian weights, frames. <= 0: delay / 2.
  double sigma_frames = 0.0;
  /// Output = this centered fraction of the input frame (as RotationStabilizer).
  double crop = 0.8;
};

/// Look-ahead (delayed, non-causal) rotation smoothing: the target
/// orientation of a frame is the Gaussian-weighted mean of the camera
/// orientations around it, using `delay_frames` frames before AND after it.
/// Unlike the causal filters it has no lag, so it only removes the fast
/// sway and the correction stays small; the price is the output delay.
/// If the crop window still leaves the frame, the target is pulled toward the
/// real orientation just enough to fit (bisection).
/// See docs/ablation_plan.md, hypothesis H2.
class LookaheadStabilizer
{
public:
  struct Output
  {
    size_t index;                  ///< 0-based index of the frame this output is for
    Eigen::Quaterniond camera;     ///< its real orientation (optical -> world)
    Eigen::Quaterniond target;     ///< orientation it is rendered from
    double overshoot_px;           ///< crop_overshoot_px() of the result (<= 0 normally)
    bool clamped;                  ///< target was pulled toward the camera to fit
  };

  /// Throws std::invalid_argument for an inconsistent config.
  explicit LookaheadStabilizer(const LookaheadStabilizerConfig & config);

  /// Adds the newest frame. Returns the output for frame (newest - delay)
  /// once that many frames have arrived, else nothing.
  [[nodiscard]] std::optional<Output> push(
    const Eigen::Quaterniond & camera_orientation, const cv::Matx33d & k,
    const cv::Size & image_size);

  int delay_frames() const {return config_.delay_frames;}
  void reset();

private:
  LookaheadStabilizerConfig config_;
  double sigma_;
  std::deque<Eigen::Quaterniond> window_;  // the last 2 * delay + 1 frames
  size_t pushed_ = 0;
};

}  // namespace turbulence_stabilization

#pragma once

#include <opencv2/core.hpp>

namespace turbulence_stabilization
{

/// Smooths the cumulative sum of frame-to-frame translation measurements
/// (the real camera trajectory) with a low-pass filter and produces the
/// correction that pulls the real position back onto the smooth trajectory.
/// Classic digital image stabilization approach (same principle as OpenCV
/// videostab, Gyroflow, etc.): jitter = deviation of the real trajectory
/// from the smoothed trajectory.
class TranslationTrajectorySmoother
{
public:
  /// smoothing_alpha: 0-1, lower value = more aggressive smoothing
  /// (suppresses more jitter, but also delays real camera motion).
  explicit TranslationTrajectorySmoother(double smoothing_alpha = 0.15);

  /// raw_translation_px: measured translation between this frame and the
  /// previous frame. Returns the correction to apply to this frame
  /// (smoothed cumulative position - real cumulative position).
  cv::Point2d update(const cv::Point2d & raw_translation_px);

  void reset();

private:
  double alpha_;
  cv::Point2d cumulative_px_;
  cv::Point2d smoothed_cumulative_px_;
  bool initialized_;
};

}  // namespace turbulence_stabilization

#pragma once

#include <opencv2/core.hpp>

namespace turbulence_stabilization
{

struct FrameMotion
{
  bool valid = false;
  double roll_delta_rad = 0.0;   // estimated roll between two frames (rotation in the image plane)
  cv::Point2d translation_px{0.0, 0.0};  // estimated translation between two frames (pixels)
};

/// Estimates a robust 2D similarity transform (RANSAC) between two
/// consecutive frames from feature tracking (Lucas-Kanade optical flow).
/// The rotation component matches the camera rotation about its optical
/// axis (roll); the translation component represents image shift caused by
/// pitch/yaw/vibration.
class FrameMotionEstimator
{
public:
  FrameMotionEstimator();

  /// previous_gray and current_gray: single-channel (gray) frames.
  FrameMotion estimate(const cv::Mat & previous_gray, const cv::Mat & current_gray) const;

private:
  int max_corners_;
  double quality_level_;
  double min_distance_;
  int min_inliers_;
};

}  // namespace turbulence_stabilization

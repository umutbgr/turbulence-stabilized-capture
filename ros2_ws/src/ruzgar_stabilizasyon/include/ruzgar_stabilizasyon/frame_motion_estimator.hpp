#pragma once

#include <opencv2/core.hpp>

namespace ruzgar_stabilizasyon
{

struct FrameMotion
{
  bool valid = false;
  double roll_delta_rad = 0.0;   // iki kare arasindaki tahmini roll (goruntu duzleminde donus)
  cv::Point2d translation_px{0.0, 0.0};  // iki kare arasindaki tahmini oteleme (piksel)
};

/// Ardisik iki kare arasinda ozellik noktasi takibi (Lucas-Kanade optical
/// flow) ile robust bir 2B benzerlik donusumu (RANSAC) kestirir. Donus
/// bileseni kameranin optik eksen etrafindaki rotasyonuna (roll) karsilik
/// gelir; oteleme bileseni ise pitch/yaw/titresim kaynakli goruntu
/// kaymasini temsil eder.
class FrameMotionEstimator
{
public:
  FrameMotionEstimator();

  /// previous_gray ve current_gray: tek kanal (gray) kareler.
  FrameMotion estimate(const cv::Mat & previous_gray, const cv::Mat & current_gray) const;

private:
  int max_corners_;
  double quality_level_;
  double min_distance_;
  int min_inliers_;
};

}  // namespace ruzgar_stabilizasyon

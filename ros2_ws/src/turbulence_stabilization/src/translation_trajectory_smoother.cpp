#include "turbulence_stabilization/translation_trajectory_smoother.hpp"

namespace turbulence_stabilization
{

TranslationTrajectorySmoother::TranslationTrajectorySmoother(double smoothing_alpha)
: alpha_(smoothing_alpha),
  cumulative_px_(0.0, 0.0),
  smoothed_cumulative_px_(0.0, 0.0),
  initialized_(false)
{
}

cv::Point2d TranslationTrajectorySmoother::update(const cv::Point2d & raw_translation_px)
{
  cumulative_px_ += raw_translation_px;

  if (!initialized_) {
    smoothed_cumulative_px_ = cumulative_px_;
    initialized_ = true;
  } else {
    smoothed_cumulative_px_ = alpha_ * cumulative_px_ + (1.0 - alpha_) * smoothed_cumulative_px_;
  }

  return smoothed_cumulative_px_ - cumulative_px_;
}

void TranslationTrajectorySmoother::reset()
{
  cumulative_px_ = cv::Point2d(0.0, 0.0);
  smoothed_cumulative_px_ = cv::Point2d(0.0, 0.0);
  initialized_ = false;
}

}  // namespace turbulence_stabilization

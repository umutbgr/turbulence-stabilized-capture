#include "turbulence_stabilization/frame_motion_estimator.hpp"

#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <opencv2/video.hpp>
#include <opencv2/calib3d.hpp>

namespace turbulence_stabilization
{

FrameMotionEstimator::FrameMotionEstimator()
: max_corners_(200),
  quality_level_(0.01),
  min_distance_(8.0),
  min_inliers_(12)
{
}

FrameMotion FrameMotionEstimator::estimate(
  const cv::Mat & previous_gray, const cv::Mat & current_gray) const
{
  FrameMotion motion;

  std::vector<cv::Point2f> prev_pts;
  cv::goodFeaturesToTrack(
    previous_gray, prev_pts, max_corners_, quality_level_, min_distance_);
  if (static_cast<int>(prev_pts.size()) < min_inliers_) {
    return motion;
  }

  std::vector<cv::Point2f> curr_pts;
  std::vector<uchar> status;
  std::vector<float> err;
  cv::calcOpticalFlowPyrLK(previous_gray, current_gray, prev_pts, curr_pts, status, err);

  // Points are taken relative to the image center. The rotation of
  // estimateAffinePartial2D is about the coordinate origin, so with pixel
  // coordinates (origin = top-left corner) a pure roll about the optical
  // axis appears as a large fake translation of (I - R) * center
  // (about 14 px for 1 deg at 1280 px). Relative to the center, roll and
  // translation are measured separately, and the correction (which rotates
  // about the center) matches.
  const cv::Point2f center(
    static_cast<float>(previous_gray.cols) / 2.0f, static_cast<float>(previous_gray.rows) / 2.0f);
  std::vector<cv::Point2f> good_prev;
  std::vector<cv::Point2f> good_curr;
  good_prev.reserve(prev_pts.size());
  good_curr.reserve(prev_pts.size());
  for (size_t i = 0; i < status.size(); ++i) {
    if (status[i]) {
      good_prev.push_back(prev_pts[i] - center);
      good_curr.push_back(curr_pts[i] - center);
    }
  }
  if (static_cast<int>(good_prev.size()) < min_inliers_) {
    return motion;
  }

  cv::Mat inlier_mask;
  const cv::Mat affine = cv::estimateAffinePartial2D(
    good_prev, good_curr, inlier_mask, cv::RANSAC);
  if (affine.empty()) {
    return motion;
  }

  const int inlier_count = cv::countNonZero(inlier_mask);
  if (inlier_count < min_inliers_) {
    return motion;
  }

  // estimateAffinePartial2D returns the rotation as [a -b; b a] with the
  // standard math convention (CCW positive): atan2(b,a) = +theta.
  // cv::getRotationMatrix2D (used in the render and correction steps) uses
  // the OPPOSITE sign convention (for angle=+A, atan2(M10,M00) = -A).
  // The sign MUST be flipped here so the two functions agree - otherwise
  // the image measurement works in the opposite direction to the
  // gyro/correction and the Kalman fusion tries to merge two signals of
  // opposite sign that cancel each other (see the divergence found with
  // stabilization_demo).
  const double a = affine.at<double>(0, 0);
  const double b = affine.at<double>(1, 0);
  motion.roll_delta_rad = -std::atan2(b, a);
  motion.translation_px = cv::Point2d(affine.at<double>(0, 2), affine.at<double>(1, 2));
  motion.valid = true;
  return motion;
}

}  // namespace turbulence_stabilization

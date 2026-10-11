#include "ruzgar_stabilizasyon/frame_motion_estimator.hpp"

#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <opencv2/video.hpp>
#include <opencv2/calib3d.hpp>

namespace ruzgar_stabilizasyon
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

  std::vector<cv::Point2f> good_prev;
  std::vector<cv::Point2f> good_curr;
  good_prev.reserve(prev_pts.size());
  good_curr.reserve(prev_pts.size());
  for (size_t i = 0; i < status.size(); ++i) {
    if (status[i]) {
      good_prev.push_back(prev_pts[i]);
      good_curr.push_back(curr_pts[i]);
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

  // estimateAffinePartial2D, standart matematik yakinsamasiyla (CCW pozitif)
  // [a -b; b a] seklinde donus doner: atan2(b,a) = +theta. cv::getRotationMatrix2D
  // (render ve duzeltme adimlarinda kullanilan fonksiyon) ise TERS isaret
  // kuralini kullanir (angle=+A verildiginde atan2(M10,M00) = -A olur).
  // Bu iki fonksiyonun tutarli calismasi icin burada isareti ters cevirmek
  // GEREKLI - aksi halde goruntu olcumu, gyro/duzeltme ile ters yonde
  // calisir ve Kalman fuzyonu birbirini iptal eden iki zit isaretli
  // sinyali birlestirmeye calisir (bkz. stabilizasyon_demo ile tespit
  // edilen divergence).
  const double a = affine.at<double>(0, 0);
  const double b = affine.at<double>(1, 0);
  motion.roll_delta_rad = -std::atan2(b, a);
  motion.translation_px = cv::Point2d(affine.at<double>(0, 2), affine.at<double>(1, 2));
  motion.valid = true;
  return motion;
}

}  // namespace ruzgar_stabilizasyon

// Bagimsiz test/demo programi: PX4/Gazebo/ROS2 koprusu kurulmadan, projenin
// GERCEK stabilizasyon siniflarini (RollRateFusionFilter,
// FrameMotionEstimator, TranslationTrajectorySmoother) sentetik rüzgar
// sallanmasi enjekte edilmis bir goruntu dizisi uzerinde calistirip
// sonucu gozlemlenebilir hale getirir:
//   - demo_output/karsilastirma.avi : sallanan (ham) vs stabilize edilmis
//     goruntu, yan yana
//   - demo_output/metrikler.csv     : kare bazinda gercek/sahte sallanma,
//     tahmin, stabilizasyon-oncesi/sonrasi jitter
//   - stdout: ozet RMS jitter karsilastirmasi
//
// Kullanim: stabilizasyon_demo [hafif|orta|siddetli] [cikis_dizini]
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "ruzgar_stabilizasyon/roll_rate_fusion_filter.hpp"
#include "ruzgar_stabilizasyon/frame_motion_estimator.hpp"
#include "ruzgar_stabilizasyon/translation_trajectory_smoother.hpp"

namespace
{

struct SeverityPreset
{
  double roll_amp_deg;
  double translation_amp_px;
};

SeverityPreset preset_for(const std::string & name)
{
  // worlds/ruzgar_{hafif,orta,siddetli}.sdf ile ayni adlandirma/siddet sirasi.
  if (name == "hafif") {
    return {1.0, 4.0};
  }
  if (name == "siddetli") {
    return {6.0, 20.0};
  }
  return {3.0, 10.0};  // "orta" / varsayilan
}

constexpr double kF1Hz = 1.3;  // yavas ruzgar esintisi bileseni
constexpr double kF2Hz = 3.7;  // daha hizli mekanik titresim bileseni

double true_roll_rad(double t, const SeverityPreset & p)
{
  const double deg =
    p.roll_amp_deg * (std::sin(2 * M_PI * kF1Hz * t) + 0.5 * std::sin(2 * M_PI * kF2Hz * t + 1.0));
  return deg * M_PI / 180.0;
}

double true_roll_rate_rad_s(double t, const SeverityPreset & p)
{
  const double deg_per_s =
    p.roll_amp_deg * 2 * M_PI *
    (kF1Hz * std::cos(2 * M_PI * kF1Hz * t) +
     0.5 * kF2Hz * std::cos(2 * M_PI * kF2Hz * t + 1.0));
  return deg_per_s * M_PI / 180.0;
}

cv::Point2d true_translation_px(double t, const SeverityPreset & p)
{
  const double tx =
    p.translation_amp_px *
    (std::sin(2 * M_PI * kF1Hz * 0.7 * t + 0.5) + 0.5 * std::sin(2 * M_PI * kF2Hz * 1.3 * t));
  const double ty =
    p.translation_amp_px *
    (std::cos(2 * M_PI * kF1Hz * 0.9 * t) + 0.5 * std::sin(2 * M_PI * kF2Hz * 0.6 * t + 0.3));
  return {tx, ty};
}

cv::Mat generate_textured_canvas(cv::Size size)
{
  cv::Mat canvas(size, CV_8UC3);
  cv::RNG rng(42);  // tekrarlanabilir sonuclar icin sabit tohum
  canvas.setTo(cv::Scalar(30, 30, 30));

  for (int i = 0; i < 400; ++i) {
    const cv::Point center(rng.uniform(0, size.width), rng.uniform(0, size.height));
    const int radius = rng.uniform(3, 18);
    const cv::Scalar color(rng.uniform(40, 255), rng.uniform(40, 255), rng.uniform(40, 255));
    cv::circle(canvas, center, radius, color, -1, cv::LINE_AA);
  }
  for (int i = 0; i < 60; ++i) {
    const cv::Point p1(rng.uniform(0, size.width), rng.uniform(0, size.height));
    const cv::Point p2(rng.uniform(0, size.width), rng.uniform(0, size.height));
    cv::line(canvas, p1, p2, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
  }
  for (int gx = 0; gx < size.width; gx += 40) {
    cv::line(canvas, {gx, 0}, {gx, size.height}, cv::Scalar(60, 60, 60), 1);
  }
  for (int gy = 0; gy < size.height; gy += 40) {
    cv::line(canvas, {0, gy}, {size.width, gy}, cv::Scalar(60, 60, 60), 1);
  }
  return canvas;
}

cv::Mat render_shaky_frame(
  const cv::Mat & canvas, cv::Size output_size, double roll_rad, cv::Point2d translation_px)
{
  const cv::Point2f canvas_center(
    static_cast<float>(canvas.cols) / 2.0f, static_cast<float>(canvas.rows) / 2.0f);
  cv::Mat transform = cv::getRotationMatrix2D(canvas_center, roll_rad * 180.0 / M_PI, 1.0);
  transform.at<double>(0, 2) += translation_px.x;
  transform.at<double>(1, 2) += translation_px.y;

  cv::Mat warped;
  cv::warpAffine(canvas, warped, transform, canvas.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

  const cv::Rect roi(
    (canvas.cols - output_size.width) / 2, (canvas.rows - output_size.height) / 2,
    output_size.width, output_size.height);
  return warped(roi).clone();
}

double rms(const std::vector<double> & values)
{
  if (values.empty()) {
    return 0.0;
  }
  double sum_sq = 0.0;
  for (const double v : values) {
    sum_sq += v * v;
  }
  return std::sqrt(sum_sq / static_cast<double>(values.size()));
}

}  // namespace

int main(int argc, char ** argv)
{
  const std::string severity = (argc > 1) ? argv[1] : "orta";
  const std::string output_dir = (argc > 2) ? argv[2] : "demo_output";
  const auto preset = preset_for(severity);

  constexpr int kFps = 30;
  constexpr int kDurationSec = 10;
  constexpr int kNumFrames = kFps * kDurationSec;
  constexpr int kImuSubstepsPerFrame = 5;
  constexpr double kGyroBiasTrueRadS = 0.01;
  constexpr double kGyroNoiseStdRadS = 0.005;
  const cv::Size frame_size(640, 480);
  const cv::Size canvas_size(960, 760);  // sallanma sirasinda kirpma payi

  std::cout << "Siddet: " << severity << " (roll_amp=" << preset.roll_amp_deg
            << " deg, translation_amp=" << preset.translation_amp_px << " px)\n";

  const cv::Mat canvas = generate_textured_canvas(canvas_size);

  ruzgar_stabilizasyon::RollRateFusionFilter roll_filter;
  ruzgar_stabilizasyon::FrameMotionEstimator motion_estimator;
  ruzgar_stabilizasyon::FrameMotionEstimator residual_motion_estimator;
  ruzgar_stabilizasyon::TranslationTrajectorySmoother translation_smoother;

  cv::VideoWriter writer(
    output_dir + "/karsilastirma.avi", cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), kFps,
    cv::Size(frame_size.width * 2, frame_size.height));
  if (!writer.isOpened()) {
    std::cerr << "Video dosyasi acilamadi: " << output_dir << "/karsilastirma.avi\n";
    return 1;
  }

  std::ofstream csv(output_dir + "/metrikler.csv");
  csv << "frame,t_s,true_roll_deg,fused_roll_deg,gyro_bias_est_rad_s,"
         "raw_roll_jitter_deg,residual_roll_jitter_deg,"
         "raw_translation_jitter_px,residual_translation_jitter_px\n";

  cv::Mat previous_shaky_gray;
  cv::Mat previous_stabilized_gray;
  double vision_cumulative_roll_rad = 0.0;
  std::vector<double> raw_roll_jitter_deg_series;
  std::vector<double> residual_roll_jitter_deg_series;
  std::vector<double> raw_translation_jitter_series;
  std::vector<double> residual_translation_jitter_series;

  for (int frame_idx = 0; frame_idx < kNumFrames; ++frame_idx) {
    const double t = static_cast<double>(frame_idx) / kFps;
    const double dt_sub = 1.0 / (kFps * kImuSubstepsPerFrame);

    for (int s = 0; s < kImuSubstepsPerFrame; ++s) {
      const double t_sub = t + s * dt_sub;
      cv::RNG rng(static_cast<uint64_t>(frame_idx) * 1000 + s);
      const double gyro_noise = rng.gaussian(kGyroNoiseStdRadS);
      const double gyro_measured =
        true_roll_rate_rad_s(t_sub, preset) + kGyroBiasTrueRadS + gyro_noise;
      roll_filter.predict(gyro_measured, dt_sub);
    }

    const double roll_true = true_roll_rad(t, preset);
    const cv::Point2d translation_true = true_translation_px(t, preset);
    const cv::Mat shaky = render_shaky_frame(canvas, frame_size, roll_true, translation_true);

    cv::Mat shaky_gray;
    cv::cvtColor(shaky, shaky_gray, cv::COLOR_BGR2GRAY);

    cv::Point2d translation_correction(0.0, 0.0);
    double raw_roll_jitter_deg = 0.0;
    double raw_translation_jitter_px = 0.0;

    if (!previous_shaky_gray.empty()) {
      const auto motion = motion_estimator.estimate(previous_shaky_gray, shaky_gray);
      if (motion.valid) {
        raw_roll_jitter_deg = motion.roll_delta_rad * 180.0 / M_PI;
        raw_translation_jitter_px = cv::norm(motion.translation_px);

        vision_cumulative_roll_rad += motion.roll_delta_rad;
        roll_filter.update(vision_cumulative_roll_rad, 1e-3);
        translation_correction = translation_smoother.update(motion.translation_px);
      }
    }
    previous_shaky_gray = shaky_gray;

    const double roll_correction_rad = -roll_filter.accumulated_roll_rad();
    const cv::Point2f center(
      static_cast<float>(frame_size.width) / 2.0f, static_cast<float>(frame_size.height) / 2.0f);
    cv::Mat transform = cv::getRotationMatrix2D(center, roll_correction_rad * 180.0 / M_PI, 1.0);
    transform.at<double>(0, 2) += translation_correction.x;
    transform.at<double>(1, 2) += translation_correction.y;

    cv::Mat stabilized;
    cv::warpAffine(
      shaky, stabilized, transform, frame_size, cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    cv::Mat stabilized_gray;
    cv::cvtColor(stabilized, stabilized_gray, cv::COLOR_BGR2GRAY);

    double residual_roll_jitter_deg = 0.0;
    double residual_translation_jitter_px = 0.0;
    if (!previous_stabilized_gray.empty()) {
      const auto residual = residual_motion_estimator.estimate(
        previous_stabilized_gray, stabilized_gray);
      if (residual.valid) {
        residual_roll_jitter_deg = residual.roll_delta_rad * 180.0 / M_PI;
        residual_translation_jitter_px = cv::norm(residual.translation_px);
      }
    }
    previous_stabilized_gray = stabilized_gray;

    if (frame_idx > 0) {
      raw_roll_jitter_deg_series.push_back(raw_roll_jitter_deg);
      residual_roll_jitter_deg_series.push_back(residual_roll_jitter_deg);
      raw_translation_jitter_series.push_back(raw_translation_jitter_px);
      residual_translation_jitter_series.push_back(residual_translation_jitter_px);
    }

    csv << frame_idx << ',' << t << ',' << (roll_true * 180.0 / M_PI) << ','
        << (roll_filter.accumulated_roll_rad() * 180.0 / M_PI) << ','
        << roll_filter.gyro_bias_rad_s() << ',' << raw_roll_jitter_deg << ','
        << residual_roll_jitter_deg << ',' << raw_translation_jitter_px << ','
        << residual_translation_jitter_px << '\n';

    cv::Mat shaky_labeled = shaky.clone();
    cv::Mat stabilized_labeled = stabilized.clone();
    cv::putText(
      shaky_labeled, "SALLANAN (ham)", {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.6,
      cv::Scalar(0, 0, 255), 2);
    cv::putText(
      stabilized_labeled, "STABILIZE EDILMIS", {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.6,
      cv::Scalar(0, 200, 0), 2);
    char info[128];
    std::snprintf(
      info, sizeof(info), "t=%.2fs gercek_roll=%.1f fuze_roll=%.1f (deg)", t,
      roll_true * 180.0 / M_PI, roll_filter.accumulated_roll_rad() * 180.0 / M_PI);
    cv::putText(
      stabilized_labeled, info, {10, frame_size.height - 15}, cv::FONT_HERSHEY_SIMPLEX, 0.45,
      cv::Scalar(255, 255, 255), 1);

    cv::Mat side_by_side;
    cv::hconcat(shaky_labeled, stabilized_labeled, side_by_side);
    writer.write(side_by_side);
  }

  writer.release();
  csv.close();

  const double raw_roll_rms = rms(raw_roll_jitter_deg_series);
  const double residual_roll_rms = rms(residual_roll_jitter_deg_series);
  const double raw_translation_rms = rms(raw_translation_jitter_series);
  const double residual_translation_rms = rms(residual_translation_jitter_series);

  std::cout << "\n=== Ozet (kare-kare jitter, RMS) ===\n";
  std::printf(
    "Roll jitter:        stabilizasyon-oncesi=%.3f deg/kare  "
    "stabilizasyon-sonrasi=%.3f deg/kare  (iyilesme: %.1f%%)\n",
    raw_roll_rms, residual_roll_rms,
    (raw_roll_rms > 0.0) ? 100.0 * (1.0 - residual_roll_rms / raw_roll_rms) : 0.0);
  std::printf(
    "Oteleme jitter:     stabilizasyon-oncesi=%.3f px/kare   "
    "stabilizasyon-sonrasi=%.3f px/kare   (iyilesme: %.1f%%)\n",
    raw_translation_rms, residual_translation_rms,
    (raw_translation_rms > 0.0) ? 100.0 * (1.0 - residual_translation_rms / raw_translation_rms)
                                 : 0.0);
  std::cout << "\nCikis: " << output_dir << "/karsilastirma.avi, " << output_dir
            << "/metrikler.csv\n";

  return 0;
}

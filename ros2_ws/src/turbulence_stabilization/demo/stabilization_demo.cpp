// Standalone test/demo program: without a PX4/Gazebo/ROS2 bridge, runs the
// project's REAL stabilization classes on an image sequence with injected
// synthetic 3-axis wind sway (roll, pitch, yaw of the drone body, forward
// camera) and compares both methods on the SAME frames:
//   - roll_fusion (older): RollRateFusionFilter + FrameMotionEstimator +
//     TranslationTrajectorySmoother (roll + 2D shift, warpAffine)
//   - gyro_homography: AttitudeEstimator + RotationStabilizer (3-axis
//     rotation homography, warpPerspective)
// Outputs:
//   - demo_output/comparison.avi : raw | roll_fusion | gyro_homography
//   - demo_output/metrics.csv    : per-frame true sway and jitter of each output
//   - stdout: summary RMS jitter comparison
//
// The scene is far away (a textured plane at infinity), so the image motion
// comes only from camera rotation, like a distant scene seen from a hovering
// drone. Frames are rendered with the true rotation; the gyro and the
// accelerometer are simulated from the same trajectory (with bias and noise).
//
// Usage: stabilization_demo [low|medium|high] [output_dir] [textured|sparse]
//   sparse: almost no texture (like sky or flat ground), where the optical
//   flow of the older method has few features to track.
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "turbulence_stabilization/attitude_estimator.hpp"
#include "turbulence_stabilization/frame_motion_estimator.hpp"
#include "turbulence_stabilization/roll_rate_fusion_filter.hpp"
#include "turbulence_stabilization/rotation_stabilizer.hpp"
#include "turbulence_stabilization/translation_trajectory_smoother.hpp"

namespace
{

using turbulence_stabilization::body_from_optical;

struct SeverityPreset
{
  double roll_amp_deg;
  double pitch_amp_deg;
  double yaw_amp_deg;
};

SeverityPreset preset_for(const std::string & name)
{
  // Same naming/severity order as worlds/wind_{low,medium,high}.sdf.
  if (name == "low") {
    return {1.0, 0.7, 0.5};
  }
  if (name == "high") {
    return {6.0, 4.0, 3.0};
  }
  return {3.0, 2.0, 1.5};  // "medium" / default
}

constexpr double kF1Hz = 1.3;  // slow wind gust component
constexpr double kF2Hz = 3.7;  // faster mechanical vibration component
constexpr double kPanAmpDeg = 5.0;  // slow intended yaw motion (must be followed, not removed)
constexpr double kPanHz = 0.08;
constexpr double kDeg = M_PI / 180.0;
constexpr double kGravity = 9.80665;

double sway(double t, double amp_deg, double f1_scale, double f2_scale, double phase)
{
  return amp_deg * kDeg *
         (std::sin(2 * M_PI * kF1Hz * f1_scale * t + phase) +
         0.5 * std::sin(2 * M_PI * kF2Hz * f2_scale * t + 1.0 + phase));
}

/// True body attitude (body -> world, FLU body, z-up world).
Eigen::Quaterniond true_attitude(double t, const SeverityPreset & p)
{
  const double roll = sway(t, p.roll_amp_deg, 1.0, 1.0, 0.0);
  const double pitch = sway(t, p.pitch_amp_deg, 0.8, 1.2, 0.4);
  const double yaw =
    kPanAmpDeg * kDeg * std::sin(2 * M_PI * kPanHz * t) + sway(t, p.yaw_amp_deg, 1.1, 0.9, 1.3);
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}

/// True body angular rate (body axes), by a central difference of the attitude.
Eigen::Vector3d true_body_rate(double t, const SeverityPreset & p)
{
  constexpr double h = 1e-4;
  const Eigen::AngleAxisd delta(true_attitude(t - h, p).conjugate() * true_attitude(t + h, p));
  return delta.axis() * delta.angle() / (2 * h);
}

cv::Matx33d camera_matrix(cv::Size size, double hfov_rad)
{
  const double f = size.width / (2.0 * std::tan(hfov_rad / 2.0));
  return {f, 0, size.width / 2.0, 0, f, size.height / 2.0, 0, 0, 1};
}

cv::Matx33d to_cv(const Eigen::Matrix3d & m)
{
  return {m(0, 0), m(0, 1), m(0, 2), m(1, 0), m(1, 1), m(1, 2), m(2, 0), m(2, 1), m(2, 2)};
}

cv::Mat generate_textured_canvas(cv::Size size, double density)
{
  cv::Mat canvas(size, CV_8UC3);
  cv::RNG rng(42);  // fixed seed for repeatable results
  canvas.setTo(cv::Scalar(30, 30, 30));

  // Same density as the original 960x760 canvas (400 circles, 60 lines).
  const double area_scale = density * static_cast<double>(size.area()) / (960.0 * 760.0);
  for (int i = 0; i < static_cast<int>(400 * area_scale); ++i) {
    const cv::Point center(rng.uniform(0, size.width), rng.uniform(0, size.height));
    const int radius = rng.uniform(3, 18);
    const cv::Scalar color(rng.uniform(40, 255), rng.uniform(40, 255), rng.uniform(40, 255));
    cv::circle(canvas, center, radius, color, -1, cv::LINE_AA);
  }
  for (int i = 0; i < static_cast<int>(60 * area_scale); ++i) {
    const cv::Point p1(rng.uniform(0, size.width), rng.uniform(0, size.height));
    const cv::Point p2(rng.uniform(0, size.width), rng.uniform(0, size.height));
    cv::line(canvas, p1, p2, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
  }
  if (density >= 1.0) {
    for (int gx = 0; gx < size.width; gx += 40) {
      cv::line(canvas, {gx, 0}, {gx, size.height}, cv::Scalar(60, 60, 60), 1);
    }
    for (int gy = 0; gy < size.height; gy += 40) {
      cv::line(canvas, {0, gy}, {size.width, gy}, cv::Scalar(60, 60, 60), 1);
    }
  }
  return canvas;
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

double improvement(double before, double after)
{
  return before > 0.0 ? 100.0 * (1.0 - after / before) : 0.0;
}

/// Frame-to-frame motion of one output stream, measured from the images
/// (the same optical flow estimator for every stream, so they compare).
struct JitterSeries
{
  turbulence_stabilization::FrameMotionEstimator estimator;
  cv::Mat previous_gray;
  std::vector<double> roll_deg;
  std::vector<double> translation_px;
  double last_roll_deg = 0.0;
  double last_translation_px = 0.0;

  void add(const cv::Mat & frame)
  {
    cv::Mat gray;
    cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
    last_roll_deg = 0.0;
    last_translation_px = 0.0;
    if (!previous_gray.empty()) {
      const auto motion = estimator.estimate(previous_gray, gray);
      if (motion.valid) {
        last_roll_deg = motion.roll_delta_rad / kDeg;
        last_translation_px = cv::norm(motion.translation_px);
      }
      roll_deg.push_back(last_roll_deg);
      translation_px.push_back(last_translation_px);
    }
    previous_gray = gray;
  }
};

cv::Mat labeled(const cv::Mat & frame, const std::string & label, const cv::Scalar & color)
{
  cv::Mat out = frame.clone();
  cv::putText(out, label, {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);
  return out;
}

}  // namespace

int main(int argc, char ** argv)
{
  const std::string severity = (argc > 1) ? argv[1] : "medium";
  const std::string output_dir = (argc > 2) ? argv[2] : "demo_output";
  const std::string scene = (argc > 3) ? argv[3] : "textured";
  const auto preset = preset_for(severity);

  constexpr int kFps = 30;
  constexpr int kDurationSec = 10;
  constexpr int kNumFrames = kFps * kDurationSec;
  constexpr int kImuSamplesPerFrame = 8;  // 240 Hz IMU
  const Eigen::Vector3d gyro_bias_true(0.01, -0.008, 0.006);
  constexpr double kGyroNoiseStdRadS = 0.005;
  constexpr double kAccelNoiseStdMS2 = 0.2;  // includes small wind accelerations
  constexpr double kHfovRad = 1.74;  // mono_cam of x500_mono_cam
  const cv::Size frame_size(640, 480);
  // The canvas is the far scene seen by a reference camera with the same
  // focal length; it must cover the frame corners at the largest sway.
  const cv::Size canvas_size(1500, 1500);

  std::cout << "Severity: " << severity << " (roll/pitch/yaw amp = " << preset.roll_amp_deg
            << "/" << preset.pitch_amp_deg << "/" << preset.yaw_amp_deg << " deg, pan "
            << kPanAmpDeg << " deg), scene: " << scene << "\n";

  const cv::Mat canvas = generate_textured_canvas(canvas_size, scene == "sparse" ? 0.02 : 1.0);
  const cv::Matx33d k = camera_matrix(frame_size, kHfovRad);
  cv::Matx33d k_canvas = k;
  k_canvas(0, 2) = canvas_size.width / 2.0;
  k_canvas(1, 2) = canvas_size.height / 2.0;
  const Eigen::Quaterniond body_from_cam = body_from_optical(0.0, 0.0, 0.0);
  // World is the frame of the drone at zero attitude; the canvas camera
  // looks forward from there.
  const Eigen::Matrix3d world_from_canvas_cam = body_from_cam.toRotationMatrix();

  // roll_fusion (older method)
  turbulence_stabilization::RollRateFusionFilter roll_filter;
  turbulence_stabilization::FrameMotionEstimator motion_estimator;
  turbulence_stabilization::TranslationTrajectorySmoother translation_smoother;
  double vision_cumulative_roll_rad = 0.0;
  cv::Mat previous_raw_gray;

  // gyro_homography (same defaults as config/params.yaml)
  turbulence_stabilization::AttitudeEstimator attitude_estimator(3.0, 0.15);
  // The demo keeps the older EMA without crop, so its numbers stay comparable.
  turbulence_stabilization::RotationStabilizer rotation_stabilizer(
    {.smoothing = turbulence_stabilization::RotationStabilizerConfig::Smoothing::kEma,
      .crop = 1.0});

  JitterSeries raw_jitter;
  JitterSeries fusion_jitter;
  JitterSeries gyro_jitter;
  // True rotation of the virtual camera of each frame (known for the
  // homography output only): frame-to-frame angle and horizon tilt.
  std::vector<double> raw_rotation_deg;
  std::vector<double> gyro_rotation_deg;
  std::vector<double> raw_tilt_deg;
  std::vector<double> gyro_tilt_deg;
  std::vector<double> gyro_tilt_late_deg;  // second half: after the bias estimate settles
  Eigen::Quaterniond previous_raw_camera = Eigen::Quaterniond::Identity();
  Eigen::Quaterniond previous_virtual_camera = Eigen::Quaterniond::Identity();

  cv::VideoWriter writer(
    output_dir + "/comparison.avi", cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), kFps,
    cv::Size(frame_size.width * 3, frame_size.height));
  if (!writer.isOpened()) {
    std::cerr << "Cannot open video file: " << output_dir << "/comparison.avi\n";
    return 1;
  }

  std::ofstream csv(output_dir + "/metrics.csv");
  csv << "frame,t_s,true_roll_deg,true_pitch_deg,true_yaw_deg,"
         "raw_roll_jitter_deg,fusion_roll_jitter_deg,gyro_roll_jitter_deg,"
         "raw_translation_jitter_px,fusion_translation_jitter_px,gyro_translation_jitter_px,"
         "gyro_correction_deg,gyro_bias_x,gyro_bias_y,gyro_bias_z\n";

  cv::RNG rng(7);
  const double imu_dt = 1.0 / (kFps * kImuSamplesPerFrame);
  for (int frame_idx = 0; frame_idx < kNumFrames; ++frame_idx) {
    const double t = static_cast<double>(frame_idx) / kFps;

    // IMU samples up to the frame time. A sample at tau covers
    // [tau - dt, tau]; its rate is taken at the middle of that interval.
    const int samples = frame_idx == 0 ? 1 : kImuSamplesPerFrame;
    for (int s = samples - 1; s >= 0; --s) {
      const double tau = t - s * imu_dt;
      const Eigen::Vector3d noise(
        rng.gaussian(kGyroNoiseStdRadS), rng.gaussian(kGyroNoiseStdRadS),
        rng.gaussian(kGyroNoiseStdRadS));
      const Eigen::Vector3d gyro = true_body_rate(tau - imu_dt / 2, preset) + gyro_bias_true + noise;
      const Eigen::Vector3d accel =
        true_attitude(tau, preset).conjugate() * Eigen::Vector3d(0, 0, kGravity) +
        Eigen::Vector3d(
        rng.gaussian(kAccelNoiseStdMS2), rng.gaussian(kAccelNoiseStdMS2),
        rng.gaussian(kAccelNoiseStdMS2));
      attitude_estimator.update(gyro, accel, frame_idx == 0 ? 0.0 : imu_dt);
      if (frame_idx > 0) {
        // Forward camera: the optical axis is body +x.
        roll_filter.predict(gyro.x(), imu_dt);
      }
    }

    // Render the raw frame from the true camera orientation.
    const Eigen::Quaterniond attitude = true_attitude(t, preset);
    const Eigen::Quaterniond camera = attitude * body_from_cam;
    const cv::Matx33d render =
      k * to_cv(camera.toRotationMatrix().transpose() * world_from_canvas_cam) * k_canvas.inv();
    cv::Mat raw;
    cv::warpPerspective(canvas, raw, render, frame_size, cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    // --- roll_fusion (same steps as the node in that mode) ---
    cv::Mat raw_gray;
    cv::cvtColor(raw, raw_gray, cv::COLOR_BGR2GRAY);
    cv::Point2d translation_correction(0.0, 0.0);
    if (!previous_raw_gray.empty()) {
      const auto motion = motion_estimator.estimate(previous_raw_gray, raw_gray);
      if (motion.valid) {
        vision_cumulative_roll_rad += motion.roll_delta_rad;
        roll_filter.update(vision_cumulative_roll_rad, 1e-3);
        translation_correction = translation_smoother.update(motion.translation_px);
      }
    }
    previous_raw_gray = raw_gray;
    const cv::Point2f center(frame_size.width / 2.0f, frame_size.height / 2.0f);
    cv::Mat affine = cv::getRotationMatrix2D(
      center, -roll_filter.accumulated_roll_rad() / kDeg, 1.0);
    affine.at<double>(0, 2) += translation_correction.x;
    affine.at<double>(1, 2) += translation_correction.y;
    cv::Mat fusion_out;
    cv::warpAffine(raw, fusion_out, affine, frame_size, cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    // --- gyro_homography (same steps as the node in that mode) ---
    const Eigen::Quaterniond estimated_camera = attitude_estimator.orientation() * body_from_cam;
    const cv::Matx33d h = rotation_stabilizer.update(estimated_camera, k, frame_size);
    cv::Mat gyro_out;
    cv::warpPerspective(raw, gyro_out, h, frame_size, cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    // The output image shows the world as seen by a virtual camera
    // R_true * R_est^T * R_target. Ideal: smooth and level.
    const Eigen::Quaterniond virtual_camera =
      camera * estimated_camera.conjugate() * rotation_stabilizer.target_orientation();
    // Horizon tilt: how far the image x axis leaves the horizontal plane.
    raw_tilt_deg.push_back(std::asin((camera * Eigen::Vector3d::UnitX()).z()) / kDeg);
    gyro_tilt_deg.push_back(std::asin((virtual_camera * Eigen::Vector3d::UnitX()).z()) / kDeg);
    if (frame_idx >= kNumFrames / 2) {
      gyro_tilt_late_deg.push_back(gyro_tilt_deg.back());
    }
    if (frame_idx > 0) {
      raw_rotation_deg.push_back(
        Eigen::AngleAxisd(previous_raw_camera.conjugate() * camera).angle() / kDeg);
      gyro_rotation_deg.push_back(
        Eigen::AngleAxisd(previous_virtual_camera.conjugate() * virtual_camera).angle() / kDeg);
    }
    previous_raw_camera = camera;
    previous_virtual_camera = virtual_camera;

    raw_jitter.add(raw);
    fusion_jitter.add(fusion_out);
    gyro_jitter.add(gyro_out);

    const Eigen::Vector3d euler = attitude.toRotationMatrix().eulerAngles(2, 1, 0);
    const Eigen::Vector3d & bias = attitude_estimator.gyro_bias_rad_s();
    csv << frame_idx << ',' << t << ',' << euler[2] / kDeg << ',' << euler[1] / kDeg << ','
        << euler[0] / kDeg << ',' << raw_jitter.last_roll_deg << ','
        << fusion_jitter.last_roll_deg << ',' << gyro_jitter.last_roll_deg << ','
        << raw_jitter.last_translation_px << ',' << fusion_jitter.last_translation_px << ','
        << gyro_jitter.last_translation_px << ','
        << rotation_stabilizer.correction_angle_rad() / kDeg << ',' << bias.x() << ','
        << bias.y() << ',' << bias.z() << '\n';

    cv::Mat row;
    cv::hconcat(
      std::vector<cv::Mat>{
      labeled(raw, "RAW", {0, 0, 255}), labeled(fusion_out, "ROLL FUSION (old)", {0, 200, 255}),
      labeled(gyro_out, "GYRO HOMOGRAPHY", {0, 200, 0})},
      row);
    writer.write(row);
  }

  writer.release();
  csv.close();

  std::cout << "\n=== Summary (frame-to-frame jitter in the output image, RMS) ===\n";
  std::printf(
    "%-20s %14s %14s %14s\n", "", "raw", "roll_fusion", "gyro_homography");
  const double raw_roll = rms(raw_jitter.roll_deg);
  const double raw_tr = rms(raw_jitter.translation_px);
  std::printf(
    "%-20s %8.3f deg   %8.3f (%5.1f%%) %8.3f (%5.1f%%)\n", "Roll jitter", raw_roll,
    rms(fusion_jitter.roll_deg), improvement(raw_roll, rms(fusion_jitter.roll_deg)),
    rms(gyro_jitter.roll_deg), improvement(raw_roll, rms(gyro_jitter.roll_deg)));
  std::printf(
    "%-20s %8.3f px    %8.3f (%5.1f%%) %8.3f (%5.1f%%)\n", "Translation jitter", raw_tr,
    rms(fusion_jitter.translation_px), improvement(raw_tr, rms(fusion_jitter.translation_px)),
    rms(gyro_jitter.translation_px), improvement(raw_tr, rms(gyro_jitter.translation_px)));

  std::cout << "\n=== gyro_homography against the true rotation ===\n";
  const double raw_rot = rms(raw_rotation_deg);
  std::printf(
    "3D rotation jitter:  raw=%.3f deg/frame  output=%.3f deg/frame  (improvement: %.1f%%)\n",
    raw_rot, rms(gyro_rotation_deg), improvement(raw_rot, rms(gyro_rotation_deg)));
  std::printf(
    "Horizon tilt (RMS):  raw=%.3f deg        output=%.3f deg (second half: %.3f deg)\n",
    rms(raw_tilt_deg), rms(gyro_tilt_deg), rms(gyro_tilt_late_deg));
  const Eigen::Vector3d & bias = attitude_estimator.gyro_bias_rad_s();
  std::printf(
    "Gyro bias estimate:  (%.4f, %.4f, %.4f) rad/s, true (%.4f, %.4f, %.4f)\n", bias.x(),
    bias.y(), bias.z(), gyro_bias_true.x(), gyro_bias_true.y(), gyro_bias_true.z());

  std::cout << "\nOutput: " << output_dir << "/comparison.avi, " << output_dir
            << "/metrics.csv\n";

  return 0;
}

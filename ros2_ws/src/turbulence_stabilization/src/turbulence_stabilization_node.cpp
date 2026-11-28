#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/core/utility.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "turbulence_stabilization/attitude_estimator.hpp"
#include "turbulence_stabilization/lookahead_stabilizer.hpp"
#include "turbulence_stabilization/roll_rate_fusion_filter.hpp"
#include "turbulence_stabilization/rotation_stabilizer.hpp"
#include "turbulence_stabilization/frame_motion_estimator.hpp"
#include "turbulence_stabilization/translation_trajectory_smoother.hpp"

namespace turbulence_stabilization
{

/// Stabilizes the camera image under wind-induced sway/vibration. Two modes:
///  - gyro_homography (default): 3-axis attitude from the IMU, smoothed
///    camera orientation, each frame re-projected with a rotation homography
///    (warpPerspective). The IMU attitude is interpolated to the image
///    timestamp.
///  - roll_fusion (older): roll from a gyro + optical flow Kalman filter,
///    translational jitter from optical flow with trajectory smoothing
///    (warpAffine). Kept for comparison.
class TurbulenceStabilizationNode : public rclcpp::Node
{
public:
  TurbulenceStabilizationNode()
  : Node("turbulence_stabilization_node"),
    translation_smoother_(declare_parameter<double>("translation_smoothing_alpha", 0.15)),
    attitude_estimator_(
      declare_parameter<double>("horizon_time_constant_s", 3.0),
      declare_parameter<double>("horizon_accel_tolerance", 0.15)),
    rotation_stabilizer_(declare_rotation_config())
  {
    const std::string mode = declare_parameter<std::string>("stabilization_mode", "gyro_homography");
    if (mode != "gyro_homography" && mode != "roll_fusion") {
      throw std::invalid_argument("stabilization_mode must be gyro_homography or roll_fusion");
    }
    gyro_homography_ = mode == "gyro_homography";
    // > 0: look-ahead + crop_aware hybrid (as lookahead_crop_aware in
    // tools/ablation_replay.cpp). Frame i is published when frame
    // i + lookahead_frames arrives: the output is that many frames late.
    const int lookahead_frames = declare_parameter<int>("lookahead_frames", 15);
    output_crop_ = get_parameter("output_crop").as_double();
    if (gyro_homography_ && lookahead_frames > 0) {
      if (get_parameter("rotation_smoothing").as_string() != "crop_aware") {
        throw std::invalid_argument("lookahead_frames > 0 needs rotation_smoothing crop_aware");
      }
      lookahead_.emplace(LookaheadStabilizerConfig{
          .delay_frames = lookahead_frames, .sigma_frames = 0.0, .crop = output_crop_});
    }
    camera_info_topic_ = declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
    camera_hfov_rad_ = declare_parameter<double>("camera_hfov_rad", 1.74);
    const auto mount = declare_parameter<std::vector<double>>(
      "camera_mount_rpy", std::vector<double>{0.0, 0.0, 0.0});
    if (mount.size() != 3) {
      throw std::invalid_argument("camera_mount_rpy must have 3 values (roll, pitch, yaw)");
    }
    body_from_optical_ = body_from_optical(mount[0], mount[1], mount[2]);
    camera_topic_ = declare_parameter<std::string>("camera_topic", "/camera/image_raw");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu");
    vision_measurement_variance_ =
      declare_parameter<double>("vision_measurement_variance_rad2", 1e-3);
    imu_roll_axis_ = declare_parameter<std::string>("imu_roll_axis", "x");
    imu_roll_sign_ = declare_parameter<double>("imu_roll_sign", 1.0);
    display_ = declare_parameter<bool>("display", false);
    roll_smoothing_alpha_ = declare_parameter<double>("roll_smoothing_alpha", 0.15);
    level_horizon_ = get_parameter("level_horizon").as_bool();
    horizon_time_constant_s_ = get_parameter("horizon_time_constant_s").as_double();
    horizon_accel_tolerance_ = get_parameter("horizon_accel_tolerance").as_double();
    track_width_px_ = declare_parameter<int>("track_width_px", 640);
    // OpenCV starts one worker per core (16 here). Its parallel loops over
    // 1280x960 images are short, so most of the time goes to waking and
    // synchronizing the workers. A few threads are enough.
    const int opencv_threads = declare_parameter<int>("opencv_threads", 4);
    if (opencv_threads > 0) {
      cv::setNumThreads(opencv_threads);
    }
    if (imu_roll_axis_ != "x" && imu_roll_axis_ != "y" && imu_roll_axis_ != "z") {
      throw std::invalid_argument("imu_roll_axis must be x, y or z");
    }
    imu_roll_axis_index_ = imu_roll_axis_ == "x" ? 0 : (imu_roll_axis_ == "y" ? 1 : 2);
    if (!gyro_homography_ && level_horizon_ && imu_roll_axis_ == "z") {
      RCLCPP_WARN(
        get_logger(), "level_horizon needs gravity across the roll axis; disabled for axis z");
      level_horizon_ = false;
    }

    // Reliable: a 1280x960 image is ~3.7 MB, and with best effort Fast DDS
    // lost about 20% of them (one lost fragment drops the whole image). The
    // bridge publishes reliable; the node is fast enough not to back it up.
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      camera_topic_, rclcpp::SensorDataQoS().reliable(),
      std::bind(&TurbulenceStabilizationNode::on_image, this, std::placeholders::_1));

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&TurbulenceStabilizationNode::on_imu, this, std::placeholders::_1));

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        camera_info_k_ = cv::Matx33d(msg->k.data());
        camera_info_size_ = cv::Size(static_cast<int>(msg->width), static_cast<int>(msg->height));
      });

    stabilized_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "~/stabilized", rclcpp::SensorDataQoS());
    roll_jitter_pub_ = create_publisher<std_msgs::msg::Float64>("~/roll_jitter_rad", 10);
    translation_jitter_pub_ = create_publisher<std_msgs::msg::Float64>(
      "~/translation_jitter_px", 10);
    horizon_roll_pub_ = create_publisher<std_msgs::msg::Float64>("~/horizon_roll_rad", 10);
    rotation_correction_pub_ =
      create_publisher<std_msgs::msg::Float64>("~/rotation_correction_rad", 10);
    // > 0: the crop window left the input frame by this many pixels, so
    // replicated border pixels are visible in the output.
    crop_overshoot_pub_ = create_publisher<std_msgs::msg::Float64>("~/crop_overshoot_px", 10);

    RCLCPP_INFO(
      get_logger(),
      "turbulence_stabilization_node started (mode=%s, camera=%s, imu=%s, look-ahead %d frames)",
      mode.c_str(), camera_topic_.c_str(), imu_topic_.c_str(),
      lookahead_.has_value() ? lookahead_->delay_frames() : 0);
  }

private:
  RotationStabilizerConfig declare_rotation_config()
  {
    using Smoothing = RotationStabilizerConfig::Smoothing;
    const auto smoothing = declare_parameter<std::string>("rotation_smoothing", "crop_aware");
    if (smoothing != "crop_aware" && smoothing != "ema") {
      throw std::invalid_argument("rotation_smoothing must be crop_aware or ema");
    }
    return {
      .smoothing = smoothing == "ema" ? Smoothing::kEma : Smoothing::kCropAware,
      .ema_alpha = declare_parameter<double>("rotation_smoothing_alpha", 0.15),
      .level_horizon = declare_parameter<bool>("level_horizon", true),
      .crop = declare_parameter<double>("output_crop", 0.8),
      .inner_region = declare_parameter<double>("crop_inner_region", 0.9),
      .decay = declare_parameter<double>("crop_decay", 0.95),
      .beta = declare_parameter<double>("crop_beta", 2.0),
    };
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    const double stamp = rclcpp::Time(msg->header.stamp).seconds();
    const double dt = last_imu_stamp_.has_value() ? (stamp - *last_imu_stamp_) : 0.0;
    if (gyro_homography_) {
      const auto & w = msg->angular_velocity;
      const auto & a = msg->linear_acceleration;
      attitude_estimator_.update({w.x, w.y, w.z}, {a.x, a.y, a.z}, dt);
      if (attitude_estimator_.initialized() && (dt > 0.0 || attitude_history_.empty())) {
        attitude_history_.push_back({stamp, attitude_estimator_.orientation()});
        while (attitude_history_.size() > 2 &&
          stamp - attitude_history_.front().stamp > kAttitudeHistoryS)
        {
          attitude_history_.pop_front();
        }
      }
    } else if (dt > 0.0) {
      // The camera roll axis is its optical axis. For a forward-looking
      // camera this is the body x axis; imu_roll_axis/imu_roll_sign select
      // it (see docs/optimization_plan.md).
      const auto & w = msg->angular_velocity;
      const double rate = imu_roll_axis_index_ == 0 ? w.x : (imu_roll_axis_index_ == 1 ? w.y : w.z);
      roll_filter_.predict(imu_roll_sign_ * rate, dt);
      if (level_horizon_) {
        update_horizon_offset(msg->linear_acceleration, dt);
      }
    }
    last_imu_stamp_ = stamp;
  }

  /// Complementary filter for the absolute roll: the fused roll gives the
  /// fast part, the accelerometer gravity vector gives the slow, drift-free
  /// part. Only the offset between the two is low-pass filtered, so sway
  /// is still tracked at gyro rate.
  void update_horizon_offset(const geometry_msgs::msg::Vector3 & a, double dt)
  {
    // Skip samples where the drone is accelerating: then the accelerometer
    // does not show gravity only.
    const double norm = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
    if (std::abs(norm - kGravity) > horizon_accel_tolerance_ * kGravity) {
      return;
    }
    // Gravity in body axes after a rotation phi about x: (0, g sin, g cos);
    // after a rotation about y: (-g sin, 0, g cos).
    const double accel_roll = imu_roll_sign_ *
      (imu_roll_axis_index_ == 0 ? std::atan2(a.y, a.z) : std::atan2(-a.x, a.z));
    const double fused_roll = roll_filter_.accumulated_roll_rad();
    if (!horizon_offset_rad_.has_value()) {
      horizon_offset_rad_ = accel_roll - fused_roll;
      return;
    }
    const double k = dt / (horizon_time_constant_s_ + dt);
    *horizon_offset_rad_ += k * (accel_roll - (fused_roll + *horizon_offset_rad_));
  }

  /// Body attitude at `stamp`, interpolated between the IMU samples around
  /// it. The image is stamped when it was rendered/exposed, and arrives
  /// later than the IMU samples of that moment; using the latest attitude
  /// instead would apply the correction of a later instant.
  std::optional<Eigen::Quaterniond> attitude_at(double stamp)
  {
    if (attitude_history_.empty()) {
      return std::nullopt;
    }
    if (stamp >= attitude_history_.back().stamp) {
      if (stamp - attitude_history_.back().stamp > kMaxImageAheadS) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "image is %.3f s newer than the latest IMU sample; using the latest attitude",
          stamp - attitude_history_.back().stamp);
      }
      return attitude_history_.back().orientation;
    }
    if (stamp <= attitude_history_.front().stamp) {
      return attitude_history_.front().orientation;
    }
    for (size_t i = 1; i < attitude_history_.size(); ++i) {
      const auto & after = attitude_history_[i];
      if (after.stamp >= stamp) {
        const auto & before = attitude_history_[i - 1];
        const double f = (stamp - before.stamp) / (after.stamp - before.stamp);
        return before.orientation.slerp(f, after.orientation);
      }
    }
    return attitude_history_.back().orientation;
  }

  /// Camera matrix for an image of `size`: from camera_info (scaled if the
  /// image size differs), else from camera_hfov_rad (square pixels, center).
  cv::Matx33d camera_matrix(const cv::Size & size)
  {
    if (camera_info_k_.has_value() && camera_info_size_.width > 0 &&
      camera_info_size_.height > 0)
    {
      cv::Matx33d k = *camera_info_k_;
      const double sx = static_cast<double>(size.width) / camera_info_size_.width;
      const double sy = static_cast<double>(size.height) / camera_info_size_.height;
      k(0, 0) *= sx;
      k(0, 2) *= sx;
      k(1, 1) *= sy;
      k(1, 2) *= sy;
      return k;
    }
    RCLCPP_WARN_ONCE(
      get_logger(), "no camera_info on %s yet; using camera_hfov_rad=%.3f",
      camera_info_topic_.c_str(), camera_hfov_rad_);
    const double f = size.width / (2.0 * std::tan(camera_hfov_rad_ / 2.0));
    return cv::Matx33d(f, 0, size.width / 2.0, 0, f, size.height / 2.0, 0, 0, 1);
  }

  /// Single-channel copy for tracking. The channel order follows the
  /// encoding (the Gazebo camera is rgb8; treating it as BGR swaps the red
  /// and blue weights of the gray conversion).
  static cv::Mat to_gray(const cv::Mat & image, const std::string & encoding)
  {
    if (image.channels() == 1) {
      return image;
    }
    int code = cv::COLOR_BGR2GRAY;
    if (encoding == "rgb8") {
      code = cv::COLOR_RGB2GRAY;
    } else if (encoding == "rgba8") {
      code = cv::COLOR_RGBA2GRAY;
    } else if (encoding == "bgra8") {
      code = cv::COLOR_BGRA2GRAY;
    }
    cv::Mat gray;
    cv::cvtColor(image, gray, code);
    return gray;
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      // Shares the message buffer (no copy): the image is only read.
      cv_ptr = cv_bridge::toCvShare(msg);
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN(get_logger(), "cv_bridge conversion failed: %s", e.what());
      return;
    }
    const cv::Mat & image = cv_ptr->image;
    if (gyro_homography_ && lookahead_.has_value()) {
      on_image_lookahead(msg, cv_ptr);
      return;
    }

    cv::Mat stabilized;
    auto out_msg = make_output(*msg, image, stabilized);
    double measured_roll_delta = 0.0;
    double correction_rad = 0.0;
    if (gyro_homography_) {
      correction_rad = stabilize_gyro_homography(
        image, rclcpp::Time(msg->header.stamp).seconds(), stabilized);
    } else {
      correction_rad = stabilize_roll_fusion(image, msg->encoding, stabilized, measured_roll_delta);
    }
    publish_output(std::move(out_msg), image, stabilized, measured_roll_delta, correction_rad);
  }

  /// Outgoing message with the header and size of `msg`; `stabilized` is a
  /// view of its buffer, so the warp writes into it directly (no copies).
  static std::unique_ptr<sensor_msgs::msg::Image> make_output(
    const sensor_msgs::msg::Image & msg, const cv::Mat & image, cv::Mat & stabilized)
  {
    auto out_msg = std::make_unique<sensor_msgs::msg::Image>();
    out_msg->header = msg.header;
    out_msg->height = msg.height;
    out_msg->width = msg.width;
    out_msg->encoding = msg.encoding;
    out_msg->is_bigendian = msg.is_bigendian;
    out_msg->step = static_cast<uint32_t>(image.step);
    out_msg->data.resize(static_cast<size_t>(out_msg->step) * out_msg->height);
    stabilized = cv::Mat(image.rows, image.cols, image.type(), out_msg->data.data(), out_msg->step);
    return out_msg;
  }

  void publish_output(
    std::unique_ptr<sensor_msgs::msg::Image> out_msg, const cv::Mat & image,
    const cv::Mat & stabilized, double measured_roll_delta, double correction_rad)
  {
    // The preview is built before the message is moved away, and only at
    // display_rate_hz: resizing two full frames per frame is expensive.
    cv::Mat preview;
    const auto now = std::chrono::steady_clock::now();
    if (display_ && now - last_display_ >= kDisplayPeriod) {
      last_display_ = now;
      preview = make_preview(image, stabilized, out_msg->encoding, measured_roll_delta,
          correction_rad);
    }

    stabilized_pub_->publish(std::move(out_msg));

    if (!preview.empty()) {
      cv::imshow("Turbulence stabilization", preview);
      cv::waitKey(1);
    }
  }

  /// Hybrid: the camera path is smoothed with look-ahead (frames before and
  /// after), the crop-aware filter runs on that smooth path, and the result
  /// is clamped to fit the crop of the real frame. Same steps as
  /// lookahead_crop_aware in tools/ablation_replay.cpp; keep the two in sync.
  /// The frame and its data wait in pending_ until their output comes out.
  void on_image_lookahead(
    const sensor_msgs::msg::Image::ConstSharedPtr & msg, const cv_bridge::CvImageConstPtr & cv_ptr)
  {
    const cv::Mat & image = cv_ptr->image;
    const auto body = attitude_at(rclcpp::Time(msg->header.stamp).seconds());
    if (!body.has_value()) {
      if (pending_.empty()) {
        // No IMU attitude yet: pass the frame through unchanged.
        cv::Mat stabilized;
        auto out_msg = make_output(*msg, image, stabilized);
        image.copyTo(stabilized);
        publish_output(std::move(out_msg), image, stabilized, 0.0, 0.0);
      }
      return;
    }
    const cv::Matx33d k = camera_matrix(image.size());
    pending_.push_back({msg, cv_ptr, k});
    const auto result = lookahead_->push(*body * body_from_optical_, k, image.size());
    if (!result.has_value()) {
      return;
    }
    const PendingFrame frame = pending_.front();
    pending_.pop_front();
    const cv::Mat & frame_image = frame.cv_ptr->image;
    const cv::Size size = frame_image.size();
    (void)rotation_stabilizer_.update(result->target, frame.k, size);
    const Eigen::Quaterniond target = fit_in_crop(
      result->camera, rotation_stabilizer_.target_orientation(), frame.k, size, output_crop_);
    const cv::Matx33d h =
      stabilizing_homography(result->camera, target, frame.k, size, output_crop_);

    cv::Mat stabilized;
    auto out_msg = make_output(*frame.msg, frame_image, stabilized);
    cv::warpPerspective(
      frame_image, stabilized, h, size, cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    const double correction = Eigen::AngleAxisd(target.conjugate() * result->camera).angle();
    std_msgs::msg::Float64 correction_msg;
    correction_msg.data = correction;
    rotation_correction_pub_->publish(correction_msg);
    std_msgs::msg::Float64 overshoot_msg;
    overshoot_msg.data = crop_overshoot_px(result->camera, target, frame.k, size, output_crop_);
    crop_overshoot_pub_->publish(overshoot_msg);
    publish_output(std::move(out_msg), frame_image, stabilized, 0.0, correction);
  }

  /// 3-axis rotation stabilization. Returns the applied correction angle (rad).
  double stabilize_gyro_homography(const cv::Mat & image, double stamp, cv::Mat & stabilized)
  {
    const auto body = attitude_at(stamp);
    if (!body.has_value()) {
      // No IMU attitude yet: pass the frame through unchanged.
      image.copyTo(stabilized);
      return 0.0;
    }
    const Eigen::Quaterniond camera = *body * body_from_optical_;
    const cv::Matx33d h =
      rotation_stabilizer_.update(camera, camera_matrix(image.size()), image.size());
    cv::warpPerspective(
      image, stabilized, h, image.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    std_msgs::msg::Float64 correction_msg;
    correction_msg.data = rotation_stabilizer_.correction_angle_rad();
    rotation_correction_pub_->publish(correction_msg);
    std_msgs::msg::Float64 overshoot_msg;
    overshoot_msg.data = rotation_stabilizer_.edge_overshoot_px();
    crop_overshoot_pub_->publish(overshoot_msg);
    return rotation_stabilizer_.correction_angle_rad();
  }

  /// Older roll-only method (gyro + optical flow Kalman, translation
  /// smoothing). Returns the applied roll correction (rad).
  double stabilize_roll_fusion(
    const cv::Mat & image, const std::string & encoding, cv::Mat & stabilized,
    double & measured_roll_delta)
  {
    // Motion is tracked on a smaller image (cost ~ pixels); the translation
    // is scaled back to full-resolution pixels below. Roll is scale-free.
    cv::Mat track = to_gray(image, encoding);
    double track_scale = 1.0;
    if (track_width_px_ > 0 && track.cols > track_width_px_) {
      track_scale = static_cast<double>(track_width_px_) / track.cols;
      cv::resize(track, track, cv::Size(), track_scale, track_scale, cv::INTER_AREA);
    }

    cv::Point2d translation_correction(0.0, 0.0);

    if (!previous_track_.empty()) {
      const FrameMotion motion = motion_estimator_.estimate(previous_track_, track);
      if (motion.valid) {
        measured_roll_delta = motion.roll_delta_rad;
        vision_cumulative_roll_rad_ += motion.roll_delta_rad;
        roll_filter_.update(vision_cumulative_roll_rad_, vision_measurement_variance_);
        translation_correction = translation_smoother_.update(motion.translation_px / track_scale);
      }
    }
    previous_track_ = track;

    // Correct only the roll jitter, not the absolute roll. The fused roll is
    // cumulative and drifts slowly over a long run (small vision/gyro errors
    // add up). Correcting it fully rotates the whole image more and more.
    // Same principle as the translation smoother: jitter = fused roll minus
    // its low-pass filtered trajectory.
    const double roll = roll_filter_.accumulated_roll_rad();
    if (!smoothed_roll_rad_.has_value()) {
      smoothed_roll_rad_ = roll;
    } else {
      smoothed_roll_rad_ =
        roll_smoothing_alpha_ * roll + (1.0 - roll_smoothing_alpha_) * *smoothed_roll_rad_;
    }
    double roll_correction_rad = *smoothed_roll_rad_ - roll;
    // With level_horizon, rotate by the full absolute roll instead: this
    // removes the sway and also keeps the horizon level, without drift.
    if (level_horizon_ && horizon_offset_rad_.has_value()) {
      const double horizon_roll = roll + *horizon_offset_rad_;
      roll_correction_rad = -horizon_roll;
      std_msgs::msg::Float64 horizon_msg;
      horizon_msg.data = horizon_roll;
      horizon_roll_pub_->publish(horizon_msg);
    }
    const cv::Point2f center(
      static_cast<float>(image.cols) / 2.0f, static_cast<float>(image.rows) / 2.0f);
    cv::Mat transform = cv::getRotationMatrix2D(
      center, roll_correction_rad * 180.0 / M_PI, 1.0);
    transform.at<double>(0, 2) += translation_correction.x;
    transform.at<double>(1, 2) += translation_correction.y;
    cv::warpAffine(
      image, stabilized, transform, image.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    std_msgs::msg::Float64 roll_jitter_msg;
    roll_jitter_msg.data = measured_roll_delta;
    roll_jitter_pub_->publish(roll_jitter_msg);

    std_msgs::msg::Float64 translation_jitter_msg;
    translation_jitter_msg.data = cv::norm(translation_correction);
    translation_jitter_pub_->publish(translation_jitter_msg);
    return roll_correction_rad;
  }

  cv::Mat make_preview(
    const cv::Mat & raw, const cv::Mat & stabilized, const std::string & encoding,
    double roll_delta_rad, double correction_rad)
  {
    cv::Mat left;
    cv::Mat right;
    const double scale = 640.0 / raw.cols;
    cv::resize(raw, left, cv::Size(), scale, scale);
    cv::resize(stabilized, right, cv::Size(), scale, scale);
    if (left.channels() == 1) {
      cv::cvtColor(left, left, cv::COLOR_GRAY2BGR);
      cv::cvtColor(right, right, cv::COLOR_GRAY2BGR);
    } else if (encoding == "rgb8") {
      cv::cvtColor(left, left, cv::COLOR_RGB2BGR);
      cv::cvtColor(right, right, cv::COLOR_RGB2BGR);
    }
    cv::putText(left, "RAW", {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 0, 255}, 2);
    cv::putText(right, "STABILIZED", {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 200, 0}, 2);
    char info[128];
    if (gyro_homography_) {
      const Eigen::Vector3d & bias = attitude_estimator_.gyro_bias_rad_s();
      std::snprintf(
        info, sizeof(info), "gyro 3-axis  corr=%.2f deg  bias=(%.4f %.4f %.4f) rad/s",
        correction_rad * 180.0 / M_PI, bias.x(), bias.y(), bias.z());
    } else {
      std::snprintf(
        info, sizeof(info), "roll=%.2f corr=%.2f deg  bias=%.4f rad/s  frame delta=%.2f deg",
        roll_filter_.accumulated_roll_rad() * 180.0 / M_PI, correction_rad * 180.0 / M_PI,
        roll_filter_.gyro_bias_rad_s(), roll_delta_rad * 180.0 / M_PI);
    }
    cv::putText(
      right, info, {10, right.rows - 12}, cv::FONT_HERSHEY_SIMPLEX, 0.45, {255, 255, 255}, 1);
    cv::Mat side_by_side;
    cv::hconcat(left, right, side_by_side);
    return side_by_side;
  }

  struct StampedAttitude
  {
    double stamp;
    Eigen::Quaterniond orientation;
  };
  struct PendingFrame
  {
    sensor_msgs::msg::Image::ConstSharedPtr msg;
    cv_bridge::CvImageConstPtr cv_ptr;  // shares msg's buffer
    cv::Matx33d k;
  };
  static constexpr double kAttitudeHistoryS = 1.0;
  static constexpr double kMaxImageAheadS = 0.05;

  bool gyro_homography_;
  std::string camera_topic_;
  std::string camera_info_topic_;
  double camera_hfov_rad_;
  Eigen::Quaterniond body_from_optical_;
  std::optional<cv::Matx33d> camera_info_k_;
  cv::Size camera_info_size_;
  std::deque<StampedAttitude> attitude_history_;
  std::string imu_topic_;
  double vision_measurement_variance_;
  std::string imu_roll_axis_;
  double imu_roll_sign_;
  bool display_;
  double roll_smoothing_alpha_;
  int track_width_px_;
  int imu_roll_axis_index_ = 0;
  static constexpr std::chrono::milliseconds kDisplayPeriod{66};  // ~15 Hz
  std::chrono::steady_clock::time_point last_display_{};
  bool level_horizon_;
  double horizon_time_constant_s_;
  double horizon_accel_tolerance_;
  static constexpr double kGravity = 9.80665;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr stabilized_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr roll_jitter_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr translation_jitter_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr horizon_roll_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr rotation_correction_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr crop_overshoot_pub_;

  RollRateFusionFilter roll_filter_;
  FrameMotionEstimator motion_estimator_;
  TranslationTrajectorySmoother translation_smoother_;
  AttitudeEstimator attitude_estimator_;
  RotationStabilizer rotation_stabilizer_;
  double output_crop_;
  std::optional<LookaheadStabilizer> lookahead_;
  std::deque<PendingFrame> pending_;

  cv::Mat previous_track_;
  std::optional<double> last_imu_stamp_;
  double vision_cumulative_roll_rad_ = 0.0;
  std::optional<double> smoothed_roll_rad_;
  std::optional<double> horizon_offset_rad_;
};

}  // namespace turbulence_stabilization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<turbulence_stabilization::TurbulenceStabilizationNode>());
  rclcpp::shutdown();
  return 0;
}

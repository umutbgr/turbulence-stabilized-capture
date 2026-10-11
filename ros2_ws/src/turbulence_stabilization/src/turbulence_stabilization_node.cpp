#include <chrono>
#include <cmath>
#include <memory>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/core/utility.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "turbulence_stabilization/roll_rate_fusion_filter.hpp"
#include "turbulence_stabilization/frame_motion_estimator.hpp"
#include "turbulence_stabilization/translation_trajectory_smoother.hpp"

namespace turbulence_stabilization
{

/// Stabilizes the camera image under wind-induced sway/vibration: estimates
/// roll (rotation about the optical axis) by fusing IMU gyro and image-based
/// rotation measurements, suppresses translational jitter (from
/// pitch/yaw/vibration) with trajectory smoothing, and publishes each frame
/// after an inverse transform (warpAffine) based on these estimates.
class TurbulenceStabilizationNode : public rclcpp::Node
{
public:
  TurbulenceStabilizationNode()
  : Node("turbulence_stabilization_node"),
    translation_smoother_(declare_parameter<double>("translation_smoothing_alpha", 0.15))
  {
    camera_topic_ = declare_parameter<std::string>("camera_topic", "/camera/image_raw");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu");
    vision_measurement_variance_ =
      declare_parameter<double>("vision_measurement_variance_rad2", 1e-3);
    imu_roll_axis_ = declare_parameter<std::string>("imu_roll_axis", "x");
    imu_roll_sign_ = declare_parameter<double>("imu_roll_sign", 1.0);
    display_ = declare_parameter<bool>("display", false);
    roll_smoothing_alpha_ = declare_parameter<double>("roll_smoothing_alpha", 0.15);
    level_horizon_ = declare_parameter<bool>("level_horizon", true);
    horizon_time_constant_s_ = declare_parameter<double>("horizon_time_constant_s", 3.0);
    horizon_accel_tolerance_ = declare_parameter<double>("horizon_accel_tolerance", 0.15);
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
    if (level_horizon_ && imu_roll_axis_ == "z") {
      RCLCPP_WARN(
        get_logger(), "level_horizon needs gravity across the roll axis; disabled for axis z");
      level_horizon_ = false;
    }

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      camera_topic_, rclcpp::SensorDataQoS(),
      std::bind(&TurbulenceStabilizationNode::on_image, this, std::placeholders::_1));

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&TurbulenceStabilizationNode::on_imu, this, std::placeholders::_1));

    stabilized_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "~/stabilized", rclcpp::SensorDataQoS());
    roll_jitter_pub_ = create_publisher<std_msgs::msg::Float64>("~/roll_jitter_rad", 10);
    translation_jitter_pub_ = create_publisher<std_msgs::msg::Float64>(
      "~/translation_jitter_px", 10);
    horizon_roll_pub_ = create_publisher<std_msgs::msg::Float64>("~/horizon_roll_rad", 10);

    RCLCPP_INFO(
      get_logger(), "turbulence_stabilization_node started (camera=%s, imu=%s, roll axis=%s%s)",
      camera_topic_.c_str(), imu_topic_.c_str(), imu_roll_sign_ < 0.0 ? "-" : "+",
      imu_roll_axis_.c_str());
  }

private:
  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    const double stamp = rclcpp::Time(msg->header.stamp).seconds();
    const double dt = last_imu_stamp_.has_value() ? (stamp - *last_imu_stamp_) : 0.0;
    if (dt > 0.0) {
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

    // Motion is tracked on a smaller image (cost ~ pixels); the translation
    // is scaled back to full-resolution pixels below. Roll is scale-free.
    cv::Mat track = to_gray(image, msg->encoding);
    double track_scale = 1.0;
    if (track_width_px_ > 0 && track.cols > track_width_px_) {
      track_scale = static_cast<double>(track_width_px_) / track.cols;
      cv::resize(track, track, cv::Size(), track_scale, track_scale, cv::INTER_AREA);
    }

    cv::Point2d translation_correction(0.0, 0.0);
    double measured_roll_delta = 0.0;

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

    // Warp directly into the outgoing message buffer (no extra copies).
    auto out_msg = std::make_unique<sensor_msgs::msg::Image>();
    out_msg->header = msg->header;
    out_msg->height = msg->height;
    out_msg->width = msg->width;
    out_msg->encoding = msg->encoding;
    out_msg->is_bigendian = msg->is_bigendian;
    out_msg->step = static_cast<uint32_t>(image.step);
    out_msg->data.resize(static_cast<size_t>(out_msg->step) * out_msg->height);
    cv::Mat stabilized(image.rows, image.cols, image.type(), out_msg->data.data(), out_msg->step);
    cv::warpAffine(
      image, stabilized, transform, image.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    // The preview is built before the message is moved away, and only at
    // display_rate_hz: resizing two full frames per frame is expensive.
    cv::Mat preview;
    const auto now = std::chrono::steady_clock::now();
    if (display_ && now - last_display_ >= kDisplayPeriod) {
      last_display_ = now;
      preview = make_preview(image, stabilized, msg->encoding, measured_roll_delta,
          roll_correction_rad);
    }

    stabilized_pub_->publish(std::move(out_msg));

    std_msgs::msg::Float64 roll_jitter_msg;
    roll_jitter_msg.data = measured_roll_delta;
    roll_jitter_pub_->publish(roll_jitter_msg);

    std_msgs::msg::Float64 translation_jitter_msg;
    translation_jitter_msg.data = cv::norm(translation_correction);
    translation_jitter_pub_->publish(translation_jitter_msg);

    if (!preview.empty()) {
      cv::imshow("Turbulence stabilization", preview);
      cv::waitKey(1);
    }
  }

  cv::Mat make_preview(
    const cv::Mat & raw, const cv::Mat & stabilized, const std::string & encoding,
    double roll_delta_rad, double roll_correction_rad)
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
    std::snprintf(
      info, sizeof(info), "roll=%.2f corr=%.2f deg  bias=%.4f rad/s  frame delta=%.2f deg",
      roll_filter_.accumulated_roll_rad() * 180.0 / M_PI, roll_correction_rad * 180.0 / M_PI,
      roll_filter_.gyro_bias_rad_s(), roll_delta_rad * 180.0 / M_PI);
    cv::putText(
      right, info, {10, right.rows - 12}, cv::FONT_HERSHEY_SIMPLEX, 0.45, {255, 255, 255}, 1);
    cv::Mat side_by_side;
    cv::hconcat(left, right, side_by_side);
    return side_by_side;
  }

  std::string camera_topic_;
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
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr stabilized_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr roll_jitter_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr translation_jitter_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr horizon_roll_pub_;

  RollRateFusionFilter roll_filter_;
  FrameMotionEstimator motion_estimator_;
  TranslationTrajectorySmoother translation_smoother_;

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

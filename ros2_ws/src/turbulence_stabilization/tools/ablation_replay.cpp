// Offline replay of recorded flights through the gyro_homography pipeline
// (AttitudeEstimator + RotationStabilizer) for many configurations on the
// same input. See docs/ablation_plan.md.
//
//   ablation_replay RUN_DIR CONFIGS_CSV OUT_DIR
//
// RUN_DIR (written by scripts/ablation/export_bag.py):
//   imu.csv     t,gx,gy,gz,ax,ay,az        IMU in body axes (rad/s, m/s^2)
//   frames.csv  t                          image stamps (from camera_info)
//   gt.csv      t,qw,qx,qy,qz              ground-truth body -> world
//   camera.csv  k0..k8,width,height,mount_roll,mount_pitch,mount_yaw
// CONFIGS_CSV (written by scripts/ablation/make_configs.py), one row per
// configuration, columns: id,smoothing,crop,inner_region,decay,beta,
//   ema_alpha,level_horizon,time_constant_s,accel_tolerance,interpolate,
//   oracle,gyro_bias_rad_s,gyro_noise_std_rad_s,time_offset_s,frame_step,
//   arrival_delay_s,seed[,lookahead_frames]
// smoothing: none | ema | crop_aware | lookahead (LookaheadStabilizer with
// delay lookahead_frames; its rows are written when the frame comes out) |
// lookahead_crop_aware (the crop-aware filter run on the look-ahead-smoothed
// orientation: in the band it follows the smooth path, not the jitter).
// OUT_DIR/<id>.csv, one row per frame:
//   t,true_w,true_x,true_y,true_z,est_w,est_x,est_y,est_z,
//   tgt_w,tgt_x,tgt_y,tgt_z,overshoot_px,correction_rad,update_us,band_w
//   (band_w: RotationStabilizer::band_weight(), 0 = view held still;
//   for lookahead 1 = target clamped to fit the crop, else 0)
// All orientations are camera optical frame -> world. The image the
// stabilizer outputs shows the orientation R_true * R_est^T * R_tgt
// (scripts/ablation/eis_metrics.py computes the metrics from it).
//
// The attitude lookup copies TurbulenceStabilizationNode::attitude_at()
// (1 s history, SLERP between the samples around the image stamp); keep the
// two in sync.

#include <algorithm>
#include <chrono>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include "turbulence_stabilization/attitude_estimator.hpp"
#include "turbulence_stabilization/lookahead_stabilizer.hpp"
#include "turbulence_stabilization/rotation_stabilizer.hpp"

namespace fs = std::filesystem;
using turbulence_stabilization::AttitudeEstimator;
using turbulence_stabilization::LookaheadStabilizer;
using turbulence_stabilization::RotationStabilizer;
using turbulence_stabilization::RotationStabilizerConfig;

namespace
{

constexpr double kAttitudeHistoryS = 1.0;  // same as the node

/// CSV with a header row; values are read by column name.
class Csv
{
public:
  explicit Csv(const fs::path & path)
  {
    std::ifstream in(path);
    if (!in) {
      throw std::runtime_error("cannot open " + path.string());
    }
    std::string line;
    if (!std::getline(in, line)) {
      throw std::runtime_error("empty file " + path.string());
    }
    header_ = split(line);
    while (std::getline(in, line)) {
      if (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }
      if (!line.empty()) {
        rows_.push_back(split(line));
      }
    }
  }

  size_t size() const {return rows_.size();}

  bool has(const std::string & name) const
  {
    return std::find(header_.begin(), header_.end(), name) != header_.end();
  }

  const std::string & text(size_t row, const std::string & name) const
  {
    const auto it = std::find(header_.begin(), header_.end(), name);
    if (it == header_.end()) {
      throw std::runtime_error("missing column " + name);
    }
    const auto col = static_cast<size_t>(it - header_.begin());
    if (col >= rows_[row].size()) {
      throw std::runtime_error("short row " + std::to_string(row) + " at " + name);
    }
    return rows_[row][col];
  }

  double num(size_t row, const std::string & name) const {return std::stod(text(row, name));}

private:
  static std::vector<std::string> split(std::string line)
  {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) {
      out.push_back(cell);
    }
    return out;
  }

  std::vector<std::string> header_;
  std::vector<std::vector<std::string>> rows_;
};

struct ImuSample
{
  double t;
  Eigen::Vector3d gyro;
  Eigen::Vector3d accel;
};

struct StampedAttitude
{
  double t;
  Eigen::Quaterniond q;
};

struct Run
{
  std::vector<ImuSample> imu;
  std::vector<double> frames;
  std::vector<StampedAttitude> gt;
  cv::Matx33d k;
  cv::Size size;
  Eigen::Quaterniond body_from_optical;
};

struct Config
{
  std::string id;
  std::string smoothing;  // none | ema | crop_aware | lookahead | lookahead_crop_aware
  RotationStabilizerConfig stabilizer;
  double time_constant_s;
  double accel_tolerance;
  bool interpolate;
  bool oracle;
  double gyro_bias;
  double gyro_noise_std;
  double time_offset_s;
  int frame_step;
  double arrival_delay_s;
  unsigned seed;
  int lookahead_frames;
};

Run load_run(const fs::path & dir)
{
  Run run;
  const Csv imu(dir / "imu.csv");
  for (size_t i = 0; i < imu.size(); ++i) {
    run.imu.push_back({imu.num(i, "t"),
        {imu.num(i, "gx"), imu.num(i, "gy"), imu.num(i, "gz")},
        {imu.num(i, "ax"), imu.num(i, "ay"), imu.num(i, "az")}});
  }
  const Csv frames(dir / "frames.csv");
  for (size_t i = 0; i < frames.size(); ++i) {
    run.frames.push_back(frames.num(i, "t"));
  }
  const Csv gt(dir / "gt.csv");
  for (size_t i = 0; i < gt.size(); ++i) {
    Eigen::Quaterniond q(gt.num(i, "qw"), gt.num(i, "qx"), gt.num(i, "qy"), gt.num(i, "qz"));
    run.gt.push_back({gt.num(i, "t"), q.normalized()});
  }
  const Csv cam(dir / "camera.csv");
  if (cam.size() != 1) {
    throw std::runtime_error("camera.csv must have exactly one row");
  }
  for (int i = 0; i < 9; ++i) {
    run.k.val[i] = cam.num(0, "k" + std::to_string(i));
  }
  run.size = cv::Size(static_cast<int>(cam.num(0, "width")), static_cast<int>(cam.num(0, "height")));
  run.body_from_optical = turbulence_stabilization::body_from_optical(
    cam.num(0, "mount_roll"), cam.num(0, "mount_pitch"), cam.num(0, "mount_yaw"));

  auto by_time = [](const auto & a, const auto & b) {return a.t < b.t;};
  std::sort(run.imu.begin(), run.imu.end(), by_time);
  std::sort(run.gt.begin(), run.gt.end(), by_time);
  std::sort(run.frames.begin(), run.frames.end());
  if (run.imu.empty() || run.frames.empty() || run.gt.size() < 2) {
    throw std::runtime_error("run " + dir.string() + " has no imu/frames/gt data");
  }
  return run;
}

std::vector<Config> load_configs(const fs::path & path)
{
  const Csv csv(path);
  std::vector<Config> out;
  for (size_t i = 0; i < csv.size(); ++i) {
    Config c;
    c.id = csv.text(i, "id");
    c.smoothing = csv.text(i, "smoothing");
    if (c.smoothing != "none" && c.smoothing != "ema" && c.smoothing != "crop_aware" &&
      c.smoothing != "lookahead" && c.smoothing != "lookahead_crop_aware")
    {
      throw std::runtime_error("config " + c.id + ": unknown smoothing " + c.smoothing);
    }
    c.stabilizer.smoothing = c.smoothing == "ema" ?
      RotationStabilizerConfig::Smoothing::kEma : RotationStabilizerConfig::Smoothing::kCropAware;
    c.stabilizer.crop = csv.num(i, "crop");
    c.stabilizer.inner_region = csv.num(i, "inner_region");
    c.stabilizer.decay = csv.num(i, "decay");
    c.stabilizer.beta = csv.num(i, "beta");
    c.stabilizer.ema_alpha = csv.num(i, "ema_alpha");
    c.stabilizer.level_horizon = csv.num(i, "level_horizon") != 0.0;
    c.time_constant_s = csv.num(i, "time_constant_s");
    c.accel_tolerance = csv.num(i, "accel_tolerance");
    c.interpolate = csv.num(i, "interpolate") != 0.0;
    c.oracle = csv.num(i, "oracle") != 0.0;
    c.gyro_bias = csv.num(i, "gyro_bias_rad_s");
    c.gyro_noise_std = csv.num(i, "gyro_noise_std_rad_s");
    c.time_offset_s = csv.num(i, "time_offset_s");
    c.frame_step = std::max(1, static_cast<int>(csv.num(i, "frame_step")));
    c.arrival_delay_s = csv.num(i, "arrival_delay_s");
    c.seed = static_cast<unsigned>(csv.num(i, "seed"));
    c.lookahead_frames =
      csv.has("lookahead_frames") ? static_cast<int>(csv.num(i, "lookahead_frames")) : 0;
    const bool uses_lookahead =
      c.smoothing == "lookahead" || c.smoothing == "lookahead_crop_aware";
    if (uses_lookahead && c.lookahead_frames < 1) {
      throw std::runtime_error("config " + c.id + ": lookahead needs lookahead_frames >= 1");
    }
    out.push_back(c);
  }
  return out;
}

/// Ground-truth body attitude at t (SLERP, clamped to the recorded range).
Eigen::Quaterniond gt_at(const std::vector<StampedAttitude> & gt, double t)
{
  if (t <= gt.front().t) {
    return gt.front().q;
  }
  if (t >= gt.back().t) {
    return gt.back().q;
  }
  const auto after = std::lower_bound(
    gt.begin(), gt.end(), t, [](const StampedAttitude & s, double v) {return s.t < v;});
  const auto before = after - 1;
  const double f = (t - before->t) / (after->t - before->t);
  return before->q.slerp(f, after->q);
}

/// Copy of TurbulenceStabilizationNode::attitude_at().
std::optional<Eigen::Quaterniond> attitude_at(
  const std::deque<StampedAttitude> & history, double stamp)
{
  if (history.empty()) {
    return std::nullopt;
  }
  if (stamp >= history.back().t) {
    return history.back().q;
  }
  if (stamp <= history.front().t) {
    return history.front().q;
  }
  for (size_t i = 1; i < history.size(); ++i) {
    const auto & after = history[i];
    if (after.t >= stamp) {
      const auto & before = history[i - 1];
      const double f = (stamp - before.t) / (after.t - before.t);
      return before.q.slerp(f, after.q);
    }
  }
  return history.back().q;
}

void replay(const Run & run, const Config & c, const fs::path & out_path)
{
  std::ofstream out(out_path);
  if (!out) {
    throw std::runtime_error("cannot write " + out_path.string());
  }
  out << "t,true_w,true_x,true_y,true_z,est_w,est_x,est_y,est_z,"
    "tgt_w,tgt_x,tgt_y,tgt_z,overshoot_px,correction_rad,update_us,band_w\n";
  out.precision(10);

  AttitudeEstimator estimator(c.time_constant_s, c.accel_tolerance);
  RotationStabilizer stabilizer(c.stabilizer);
  std::optional<LookaheadStabilizer> lookahead;
  if (c.smoothing == "lookahead" || c.smoothing == "lookahead_crop_aware") {
    lookahead.emplace(turbulence_stabilization::LookaheadStabilizerConfig{
        .delay_frames = c.lookahead_frames, .sigma_frames = 0.0, .crop = c.stabilizer.crop});
  }
  struct Pending
  {
    double t;
    Eigen::Quaterniond q_true;
    Eigen::Quaterniond q_est;
  };
  std::deque<Pending> pending;  // lookahead: frames waiting for their output
  auto write_row = [&out](
    double t, const Eigen::Quaterniond & q_true, const Eigen::Quaterniond & q_est,
    const Eigen::Quaterniond & q_tgt, double overshoot, double correction, double update_us,
    double band_w) {
      auto put = [&out](const Eigen::Quaterniond & q) {
          out << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z();
        };
      out << t;
      put(q_true);
      put(q_est);
      put(q_tgt);
      out << ',' << overshoot << ',' << correction << ',' << update_us << ',' << band_w << '\n';
    };
  std::mt19937 rng(c.seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  const Eigen::Vector3d bias = Eigen::Vector3d::Constant(c.gyro_bias);

  std::deque<StampedAttitude> history;
  std::optional<double> last_imu_t;
  size_t next_imu = 0;

  for (size_t f = 0; f < run.frames.size(); f += static_cast<size_t>(c.frame_step)) {
    const double t_frame = run.frames[f];
    // The camera stamp is off by time_offset_s: the pipeline looks up the
    // attitude at the stamp it receives, the truth is at t_frame.
    const double stamp = t_frame + c.time_offset_s;
    // The image arrives arrival_delay_s after its stamp: all IMU samples up
    // to then are already in the history (as in the live node).
    const double arrival = stamp + c.arrival_delay_s;
    while (next_imu < run.imu.size() && run.imu[next_imu].t <= arrival) {
      const ImuSample & s = run.imu[next_imu++];
      const double dt = last_imu_t.has_value() ? (s.t - *last_imu_t) : 0.0;
      Eigen::Vector3d gyro = s.gyro + bias;
      if (c.gyro_noise_std > 0.0) {
        gyro += c.gyro_noise_std * Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
      }
      estimator.update(gyro, s.accel, dt);
      if (estimator.initialized() && (dt > 0.0 || history.empty())) {
        history.push_back({s.t, estimator.orientation()});
        while (history.size() > 2 && s.t - history.front().t > kAttitudeHistoryS) {
          history.pop_front();
        }
      }
      last_imu_t = s.t;
    }

    const Eigen::Quaterniond q_true = gt_at(run.gt, t_frame) * run.body_from_optical;
    std::optional<Eigen::Quaterniond> body;
    if (c.oracle) {
      body = gt_at(run.gt, t_frame);
    } else if (c.interpolate) {
      body = attitude_at(history, stamp);
    } else if (!history.empty()) {
      body = history.back().q;  // latest sample at arrival time
    }
    if (!body.has_value()) {
      continue;  // the node passes such frames through; they are not evaluated
    }
    const Eigen::Quaterniond q_est = *body * run.body_from_optical;

    if (lookahead.has_value()) {
      pending.push_back({t_frame, q_true, q_est});
      const auto t0 = std::chrono::steady_clock::now();
      const auto result = lookahead->push(q_est, run.k, run.size);
      const double us = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - t0).count();
      if (result.has_value()) {
        const Pending p = pending.front();
        pending.pop_front();
        if (c.smoothing == "lookahead") {
          write_row(
            p.t, p.q_true, p.q_est, result->target, result->overshoot_px,
            Eigen::AngleAxisd(result->target.conjugate() * result->camera).angle(), us,
            result->clamped ? 1.0 : 0.0);
        } else {
          // Crop-aware filter on the smooth path; the crop window must fit
          // the real image of the frame, so the target is clamped to it.
          (void)stabilizer.update(result->target, run.k, run.size);
          const Eigen::Quaterniond tgt = turbulence_stabilization::fit_in_crop(
            result->camera, stabilizer.target_orientation(), run.k, run.size,
            c.stabilizer.crop);
          write_row(
            p.t, p.q_true, p.q_est, tgt,
            turbulence_stabilization::crop_overshoot_px(
              result->camera, tgt, run.k, run.size, c.stabilizer.crop),
            Eigen::AngleAxisd(tgt.conjugate() * result->camera).angle(), us,
            stabilizer.band_weight());
        }
      }
      continue;
    }

    Eigen::Quaterniond q_tgt = q_est;  // "none": output = input
    double overshoot = 0.0;
    double correction = 0.0;
    double update_us = 0.0;
    double band_w = 0.0;
    if (c.smoothing != "none") {
      const auto t0 = std::chrono::steady_clock::now();
      (void)stabilizer.update(q_est, run.k, run.size);
      update_us = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - t0).count();
      q_tgt = stabilizer.target_orientation();
      overshoot = stabilizer.edge_overshoot_px();
      correction = stabilizer.correction_angle_rad();
      band_w = stabilizer.band_weight();
    }

    write_row(t_frame, q_true, q_est, q_tgt, overshoot, correction, update_us, band_w);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 4) {
    std::cerr << "usage: ablation_replay RUN_DIR CONFIGS_CSV OUT_DIR\n";
    return 2;
  }
  try {
    const Run run = load_run(argv[1]);
    const auto configs = load_configs(argv[2]);
    const fs::path out_dir = argv[3];
    fs::create_directories(out_dir);
    for (const auto & c : configs) {
      replay(run, c, out_dir / (c.id + ".csv"));
    }
    std::cout << "replayed " << configs.size() << " configurations, " << run.frames.size()
              << " frames, into " << out_dir.string() << '\n';
  } catch (const std::exception & e) {
    std::cerr << "ERROR: " << e.what() << '\n';
    return 1;
  }
  return 0;
}

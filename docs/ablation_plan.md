# Ablation plan: gyro-based EIS under turbulent wind

Goal: measure, with repeatable runs and a ground-truth metric, how much each
part of the `gyro_homography` pipeline contributes to the jitter reduction,
how the result degrades with wind, and where it breaks.

## 1. Questions the study must answer

- **Q1** How much does the full system (`crop_aware`, crop 0.8) reduce
  frame-to-frame jitter at 0 / 3 / 8 / 14 m/s wind, with confidence intervals?
- **Q2** What does each component add? (attitude estimator with accel/bias
  correction, attitude interpolation to the image stamp, crop margin,
  crop-aware smoothing vs EMA)
- **Q3** How much is lost to attitude estimation error vs to the smoothing
  itself? (estimated attitude vs Gazebo ground-truth attitude)
- **Q4** Trade-offs: crop (field of view kept) vs jitter vs visible border.
- **Q5** Robustness: gyro bias/noise and IMU-camera time offset. The time
  offset sweep is also the motivation for phase 2 (latency compensation).
- **Q6** Cost: processing time per frame (p50 / p95).

## 2. Key idea: record once, replay every configuration offline

Live A/B with several nodes at once dropped frames and gave wrong results
(LOG.md, 2026-10-16). So:

1. **Record** each flight once to a rosbag: `/imu`, `/camera/camera_info`,
   `/clock`, and the **ground-truth pose** of the drone from Gazebo.
   Camera images only for a subset (see 4.).
2. **Replay** offline with a C++ tool that runs `AttitudeEstimator` +
   `RotationStabilizer` (and `roll_fusion` where images exist) for every
   configuration on exactly the same input, faster than real time,
   deterministic. All comparisons are **paired** (same bag).

`RotationStabilizer::update()` needs only the camera orientation, K and the
image size, so the main metric needs no images at all: bags stay small and
hundreds of configurations replay in minutes.

## 3. Metrics

Notation: `R_true` true camera orientation (Gazebo pose x mount), `R_est`
estimated orientation used by the stabilizer, `R_tgt` target (virtual camera)
orientation. The homography renders the real image as if seen from `R_tgt`
while assuming the camera was at `R_est`, so the orientation the output
image actually shows is

    R_out = R_true * R_est^T * R_tgt

| id | metric | unit | notes |
|---|---|---|---|
| M1 | **residual jitter**: RMS of the frame-to-frame angle of `R_out` (roll / pitch / yaw and total) | deg/frame | primary metric, ground truth, no flow noise |
| M1b | high-pass residual: RMS angle of `R_out` relative to its 1 Hz low-pass | deg | separates shake from slow drift |
| M2 | border visible: share of frames with `edge_overshoot_px > 0`, max overshoot | %, px | |
| M3 | following error: angle between `R_out` and the 0.3 Hz low-pass of `R_true` | deg | how much intended motion lags; catches "over-smoothing" |
| M4 | processing time per frame (callback + warpPerspective), p50 / p95 | ms | live node, one node at a time |
| M5 | flow-based jitter (`scripts/measure_jitter.py`) on the image subset | deg/frame | cross-check that M1 matches what the image shows |

Report per run, then mean +- 95% CI over seeds, and % reduction vs raw (C0).
Significance: paired Wilcoxon signed-rank test per wind level (n = seeds).

## 4. Runs (data collection)

- **Wind:** 0, 3, 8, 14 m/s (0 + presets low / medium / high), direction 0 deg.
  Optional extra: 8 m/s at 90 deg (crosswind on the other axis).
- **Seeds:** 10 per wind level (`inject_wind.py --seed 1..10`).
- **Flight:** `fly_mission.py` takeoff to 5 m, 60 s hover segment used for
  evaluation (first 5 s after reaching altitude discarded), same for all runs.
- **Images:** recorded only for seeds 1-3 of each wind level (for M5,
  `roll_fusion`, and the demo video). Use mcap + zstd; check the bag size of
  one 60 s run first and lower the camera resolution if needed.
- Total: 40 IMU/pose bags (small) + 12 image bags.

## 5. Configurations

Baseline and build-up (each adds one thing):

| id | configuration | question |
|---|---|---|
| C0 | raw (no correction) | reference |
| C1 | `roll_fusion` (old method) | old vs new (image seeds only) |
| C2 | `gyro_homography`, EMA 0.15, crop 1.0, level on | state of 2026-10-12 |
| C3 | C2 + crop 0.8 | effect of the margin alone |
| C4 | `crop_aware`, crop 0.8 (**current default**) | full system |

Leave-one-out from C4:

| id | change | question |
|---|---|---|
| C4-a | no accel correction (gyro-only integration, `horizon_time_constant_s` -> very large) | value of the Mahony filter / bias estimate |
| C4-b | no interpolation: latest IMU sample instead of the value at the image stamp | value of time alignment |
| C4-c | **oracle**: ground-truth attitude instead of the estimator | estimator error vs smoothing (Q3); not a strict upper bound for crop_aware (§6) |

C4 is the causal crop_aware mode with crop 0.8, the node default until
2026-11-28. The node default since then (crop 0.7, inner 0.85,
`lookahead_frames` 15) is **C7_default**, with the same leave-one-out rows
`C7a_no_accel`, `C7b_no_interp`, `C7c_oracle`. Sweeps and robustness stay
on C4 so that the older tables keep their meaning.

Sweeps on C4 (medium wind, all seeds):

- `output_crop` 0.70 / 0.75 / 0.80 / 0.85 / 0.90 -> Pareto plot (Q4)
- `crop_decay` 0.90 / 0.95 / 0.98, `crop_inner_region` 0.85 / 0.90 / 0.95

Robustness on C4 (perturbations added in the replay tool, medium wind):

- extra gyro bias 0 / 0.01 / 0.05 rad/s, gyro noise x1 / x3 / x10
- IMU-camera time offset 0 / 5 / 10 / 20 / 40 ms
- camera rate 30 / 15 Hz (drop every second frame)

## 6. Sanity checks (before any result is reported)

1. 0 m/s wind: C0 and C4 jitter near zero.
2. C0: M1 (ground truth) agrees with M5 (flow) within a stated tolerance.
3. Pipeline checks on the attitude error E = R_true R_est^T (table E of the
   report, PASS/FAIL in `analyze_ablation.py`, for C4 and C7):
   oracle rows have E = I exactly; `align` = RMS step of E / the same with
   the truth shifted by one frame stays below 0.3 (catches IMU-camera stamp
   offsets of about 5 ms and more, and wrong axes, which push it to ~1);
   the estimator error stays below 10 deg.
   The former check "oracle C4-c is never worse than C4" was dropped
   (2026-11-29): crop_aware is non-linear and depends on where the window
   sits in the inner region, so on single runs the estimator's slow error
   can happen to give less jitter. Oracle vs estimator is still reported
   (paired one-sided Wilcoxon) as information.
4. Replaying the same bag twice gives identical numbers (determinism).
5. A gtest for the metric: a synthetic rotation sequence with known jitter.

## 7. Deliverables

- **T1** main table: C0-C4 x 4 wind levels (M1, M2, M3), mean +- CI.
- **T2** leave-one-out table at medium and high wind.
- **F1** M1 vs wind speed, one line per configuration, CI bands.
- **F2** Pareto: crop vs M1, marker colour = border visible %.
- **F3** M1 vs IMU-camera time offset (bridge to phase 2).
- **F4** 10 s time series at high wind: true / estimated / output angle.
- Short write-up: what helps, what does not, where it fails, and why.

## 8. Implementation tasks

1. Bridge the Gazebo ground-truth pose to ROS2 (add to
   `config/gz_bridge.yaml`; check the exact gz topic, for example
   `/model/x500_mono_cam_0/pose`) and verify its frame against the IMU.
2. `scripts/record_runs.sh WIND SEED [--images]`: start the env,
   `inject_wind.py --seed`, `fly_mission.py`, `ros2 bag record`, stop; one
   run per call, then a loop over the grid.
3. Node/library changes for the toggles: a parameter to switch attitude
   interpolation off (C4-b) and a way to feed an external attitude (C4-c).
4. `ablation_replay` (C++, `rosbag2_cpp`): reads a bag and a YAML list of
   configurations and perturbations, writes one CSV row per frame per config.
5. `scripts/analyze_ablation.py`: CSV -> T1, T2, F1-F4, statistics.
6. M4: measure the live node alone, at each wind level, p50 / p95.

Rough schedule: week 1 tasks 1-2 and recording; week 2 tasks 3-4; week 3
task 5, sanity checks, sweeps; week 4 robustness, write-up, README update.

## 9. Implementation (2026-11-13, not yet run in SITL)

Written on the Windows machine without ROS/OpenCV. Update (later the same
day): the library, `ablation_replay` and all gtests were compiled and run
there against Eigen + googletest + a stand-in header for the OpenCV core
types (section 11); a real colcon build on Ubuntu is still needed. The
shell/ROS scripts have not run.

| file | task | status |
|---|---|---|
| `scripts/ablation/record_gt.py` | 1: Gazebo `dynamic_pose/info` (250 Hz, `test_env.sh` server.config copy) -> `gt_raw.csv`. Replaces `config/gz_bridge_ground_truth.yaml`: ros_gz_bridge Pose_V -> TFMessage left names and stamps empty (2026-11-28) | to verify: frame vs IMU |
| `scripts/test_env.sh` `--seed N`, `--no-node` | 2 | syntax checked |
| `scripts/ablation/record_run.sh` | 2: one flight -> bag -> CSV | not run |
| `scripts/ablation/export_bag.py` | 2: bag -> `imu/frames/gt/camera.csv` | not run (needs rosbag2_py) |
| `tools/ablation_replay.cpp` (+ CMake target) | 3+4: replay, toggles C4-a/b/c, perturbations, look-ahead modes | compiled + run (stand-in OpenCV header) |
| `scripts/ablation/make_configs.py` | 5: configuration grid (50 configs) | run |
| `LookaheadStabilizer` (`lookahead_stabilizer.hpp/.cpp`) + 5 gtests | H2: delayed Gaussian smoothing with crop clamp | compiled + 5/5 pass (stand-in header) |
| `crop_overshoot_px()`, `stabilizing_homography()` | shared by both stabilizers (refactor, behaviour unchanged) | 7/7 old gtests pass |
| `scripts/ablation/sim_flight.py`, `run_all.sh synthetic` | calibrated synthetic flights (section 11) | run |
| `RotationStabilizer::band_weight()` + gtest `BandWeightShowsHoldOrFollow` | diagnostic for H1 (§10) | compiled + passes (stand-in header) |
| `scripts/ablation/eis_metrics.py` | M1-M3, in-band % | 11 unit tests pass |
| `scripts/ablation/analyze_ablation.py` | 5: T1, T2 (C4, C7), E, S, R, T tables, sanity checks, F1-F5 | synthetic end-to-end run OK |
| `scripts/ablation/run_all.sh` | record / replay / analyze the grid | not run |

Design choices made while implementing:

- C4-b and C4-c are toggles of the replay tool, not of the node: the node
  is unchanged. The replay's `attitude_at()` is a copy of the node's; keep
  them in sync.
- Frame times come from `/camera/camera_info` stamps (one per frame), so
  the main runs need no image topic.
- `arrival_delay_s` (default 0.02 s): which IMU samples exist when a frame
  is processed. It only matters for C4-b (latest sample) and the offset
  sweep; measure the real delay in a live run and set it.
- C1 (`roll_fusion`) is not in the replay: run the node in that mode on
  the image bags and measure with `measure_jitter.py`.
- The turbulence seed makes the wind repeatable, not the whole flight
  (PX4 sensor noise, timing); the seeds are a sample, not exact replays.

First steps on Ubuntu:

```bash
(cd ros2_ws && colcon build --symlink-install --packages-select turbulence_stabilization)
python3 scripts/ablation/test_eis_metrics.py
# one short trial run, then check gt_raw.csv and the CSVs before the grid
./scripts/ablation/record_run.sh medium 1 ~/ablation --images --duration 20
./scripts/ablation/run_all.sh replay ~/ablation && ./scripts/ablation/run_all.sh analyze ~/ablation
```

## 10. Hypotheses from a code review (2026-11-13, to be checked with the data)

No data has been recorded yet, so these are predictions from reading
`rotation_stabilizer.cpp`, `attitude_estimator.cpp` and LOG.md, each with
the configuration that tests it. The study should confirm or reject them,
not assume them.

| id | hypothesis | evidence so far | test |
|---|---|---|---|
| H1 | **At medium/high wind the sway is as large as the margin, so `crop_aware` mostly follows instead of holding still.** The 20% crop gives ~6.8 deg at the center (LOG 2026-10-19), the inner region 0.9 leaves ~half of it before following starts; medium-wind pitch std is 3.4 deg, high 7.5-9.5 deg. | LOG 2026-10-19: at high wind the window sat 7-9 px from the edge all the time | new column **in band %** (`band_weight()`), T1; `S_inner*`, `S_crop*`; expect reduction to fall as in-band % rises |
| H2 | **The causal filter is the structural limit**: with no look-ahead it can only react; recentering and a larger crop did not help (it "uses all the margin it gets"). A look-ahead of a few frames (output delayed by 100-300 ms) lets the path be planned inside the margin (Grundmann et al. 2011 L1 paths; Karpenko et al. 2011). | LOG 2b/2c: both causal fixes failed | **needs new code**: a look-ahead smoother in the replay; result = jitter vs added delay curve, which is also the bridge to phase 2 (latency) |
| H3 | **Yaw gyro bias is not observable** (gravity gives no yaw), so the estimated world turns slowly; the view the filter holds still pans with it and uses up the margin. | `attitude_estimator.cpp`: bias only corrected through the gravity error | `R_bias*` (roll/pitch bias is removed by the accel, so the added bias acts mainly on yaw); `C4c_oracle` vs `C4_full` |
| H4 | **Horizontal gust accelerations leak into roll/pitch.** The accel gate checks only the magnitude: 1 m/s^2 sideways changes \|a\| by ~0.5%, far inside the 15% tolerance, and tilts the measured "up" by ~6 deg; with the 3 s time constant this is a slow error (follow error / drift more than jitter). | code only | `C4a_no_accel`, new `S_tc1s/3s/10s`, oracle gap |
| H5 | **Per-frame constants** (`crop_decay` per frame, EMA alpha per frame) make the filter frame-rate dependent; dropped frames under load change its behaviour. | code only; LOG: frame drops with several nodes | `R_15hz`; if confirmed, change to per-second time constants |
| H7 | **IMU-camera time alignment is first-order.** A few ms of offset between the IMU and image stamps (or in how a gyro sample's interval is stamped) costs as much as the whole filter gains. | synthetic §11: +-5 ms nearly doubles jitter, 15 ms is worse than raw | `R_offset-10..40ms`: the minimum should be at 0 ms; if not, the recorded stamps are misaligned (fix the stamps or estimate the offset, e.g. by correlating gyro and optical-flow rotation) |
| H6 | **No rolling shutter / IMU-camera sync model.** The Gazebo camera is global-shutter with exact stamps, so the simulation hides this; a real camera adds error. | - | not testable in SITL; real or phone gyro+video data |

Reading the results: if the oracle (C4-c) is close to C4, the estimator is
not the problem and H1/H2 (the filter) are; if the oracle is clearly
better, H3/H4 (the estimate) matter.

## 11. Synthetic pre-study (2026-11-13) — NOT results

Before any SITL data, the tool chain was run with the real C++ filter code
on synthetic hover flights (`scripts/ablation/sim_flight.py`), calibrated
to the measured attitude std (wind-torque retune) and the live raw
frame-to-frame jitter (low/medium); "high" and the low-wind std are
guesses. 3 wind levels x 5 seeds, all 50 configurations. The C++ was
compiled on Windows against Eigen 3.4, googletest 1.14 and a small
stand-in header for the OpenCV core types (Matx33d, Vec3d, Point2d,
Size), so OpenCV itself was not involved; all 12 gtests pass there.

What it says about the **code** (reliable):

- The replay, metrics and analysis work end to end; figures F1-F5 render.
- **Ground-truth pose rate matters**: with the pose at 31 Hz the raw
  jitter reads 16% low and the stabilized 25% high; >= 125 Hz is fine.
  Gazebo's scene broadcaster may publish `dynamic_pose/info` at 60 Hz by
  default; `export_bag.py` now warns below 100 Hz. If it does, raise the
  rate (scene broadcaster `<dynamic_pose_hertz>` or a pose publisher
  plugin on the model) before recording the grid.
- **IMU timing convention matters**: labelling each gyro sample at the
  start instead of the end of its interval (a 4 ms shift) made the
  estimated attitude look much worse (C4 0.177 vs oracle 0.104 deg/frame);
  with the right convention C4 is close to the oracle (0.113 vs 0.106).

What it **suggests** about the method (to be checked in SITL):

| wind | C4 crop_aware | C5 look-ahead 200 ms | C6 look-ahead 67 ms + crop_aware | look-ahead 300 ms + crop_aware |
|---|---|---|---|---|
| low | 83% | 66% | 84% | 85% |
| medium | 68% | 59% | 72% | 72% |
| high | 29% | 42% | 41% | 48% |

(jitter reduction vs raw, mean of 5 seeds; re-run 2026-11-26 after the
shared `fit_in_crop()` clamp: the same numbers, and the border is now 0%
in every configuration, it was 1.2% for the 300 ms hybrid at high wind)

- **H1 supported**: the share of frames in the follow band rises
  27% -> 50% -> 71% (low -> high) while the reduction falls 83% -> 29%.
- **H2 / hybrid**: a pure look-ahead Gaussian keeps the slow sway, so it
  loses to crop_aware except at high wind. Running crop_aware on the
  look-ahead-smoothed path (`lookahead_crop_aware`) is never worse and
  helps most at high wind: +12 points with only 2 frames (67 ms) of
  delay, +19 with 9 frames. This is the candidate improvement.
- **Oracle = C4 at high wind** (0.588 vs 0.588): the estimator is not
  the limit there; the filter and the margin are.
- **Time offset (F3)**: +-5 ms nearly doubles the jitter, ~15 ms is
  worse than no stabilization. IMU-camera alignment in the real data is
  therefore a first-order question; the offset sweep now includes
  negative values so a misalignment shows up as a minimum away from 0.
- The 15 Hz rows: the per-frame constants make the filter clearly worse
  at half the frame rate (H5 plausible).

Next for the method: confirm on SITL data; if the hybrid holds, add it to
the node (the node then has to buffer `lookahead_frames` images, which
adds that much latency to the output stream).

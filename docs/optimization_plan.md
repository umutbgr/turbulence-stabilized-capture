# Optimization Plan (Test File)

> **Revision note (2026-10-05):** The first version of this file was based on
> the wrong scope (compensation of camera/transmission latency). The user
> corrected the scope: in **phase 1** the project targets **image
> stabilization against wind-induced sway/vibration**. Latency compensation
> will be handled later as **phase 2** and is out of scope for now. This file
> was rewritten for the new scope.

## Problem statement

When the drone flies at a given wind speed, it sways/vibrates; this vibration
reaches the camera and shows up in the image as high-frequency shake
(roll/jitter) and frame-to-frame translational drift. Goal: build a system
that produces a **smooth (stabilized) image** against this vibration and that
can be tested in PX4 + ROS2 + Gazebo under realistic wind conditions.

Optimization for delayed cameras (latency compensation) was moved to
**phase 2** — the user's note: "first, a system that can capture a smooth
image against sway in the wind" has priority.

## Chosen method: gyro + optical flow fusion (approved by the user)

Following the user's request for something "professional, that also solves
real-world problems", the fusion approach used in real gimbal-less EIS
(Electronic Image Stabilization) and digital image stabilization (DIS)
systems was chosen:

1. **IMU gyro integration** — gives a high-frequency, low-latency roll
   estimate that **drifts over time due to bias**.
2. **Image-based rotation measurement** (`FrameMotionEstimator`) —
   feature tracking with `goodFeaturesToTrack` + `calcOpticalFlowPyrLK`,
   then a robust 2D similarity transform (`estimateAffinePartial2D`) with
   RANSAC. The rotation component matches the camera rotation about its
   optical axis (roll); it is low-frequency/bias-free but noisy and low-rate.
3. **Kalman fusion** (`RollRateFusionFilter`) — corrects the high bandwidth
   of the gyro with the bias-free image measurement; state: `[theta
   (roll), bias (gyro bias)]`. This is the classic problem that "even senior
   engineers struggle with" in real systems: gyro bias estimation and
   correct covariance propagation for a consistent fusion of two sensors
   with different characteristics.
4. **Trajectory smoothing** (`TranslationTrajectorySmoother`) — suppresses
   translational jitter outside rotation (visible shift from pitch/yaw,
   vibration) by low-pass filtering the cumulative trajectory (the classic
   "trajectory smoothing" technique used by OpenCV videostab / Gyroflow).

Each frame is rotated back by the roll estimate from the fusion filter
(`warpAffine` + `getRotationMatrix2D`), shifted by the trajectory correction,
and published.

## Why this fusion?

- Gyro only: precise and fast but drifts over time due to bias.
- Optical flow only: bias-free but noisy; reliability drops in low-texture
  scenes (e.g. sky, flat ground), and it is low-rate (it must run on every
  frame and can lag).
- Fusion: uses the speed of the gyro and the bias correction of the image —
  the method used in real gimbal/EIS systems (DJI, GoPro HyperSmooth,
  Gyroflow).

## A real bug found and fixed: sign (direction) convention conflict

The standalone test made with `scripts/run_demo.sh` (see "How to observe")
showed on its first run that the stabilization almost did not work (only
11.6% improvement in roll jitter). Root cause:

- `cv::estimateAffinePartial2D` returns a rotation matrix with the standard
  math convention (CCW positive): `atan2(M(1,0), M(0,0)) = +theta`.
- `cv::getRotationMatrix2D` (used in BOTH the render and correction steps)
  uses the **opposite sign convention**: for `angle=+A` the produced matrix
  gives `atan2(M(1,0), M(0,0)) = -A`.
- In its first version, `FrameMotionEstimator` returned `atan2(b, a)`
  directly without accounting for this difference — so the image-based
  measurement worked in the **opposite direction** to the gyro/correction.
  When the Kalman fusion tried to merge two opposite-sign signals that
  cancel each other, the filter diverged (`gyro_bias_est` went far above
  the true value (0.01 rad/s), and the estimated roll became independent of
  the true value).
- **Fix:** in `frame_motion_estimator.cpp`,
  `motion.roll_delta_rad = -std::atan2(b, a);` (with a minus sign). The same
  test after the fix: roll jitter improvement 11.6% → 45.1%, translation
  jitter improvement 2.8% → 20.5% (medium wind scenario).

This was exactly the kind of bug that "even senior engineers hit" — two
OpenCV functions use different angle sign conventions, and it is not easy to
see by reading the code; but a real numeric test (synthetic, compared with a
known true value) showed it at once. This shows why a real test
environment/demo is needed (much more valuable than only "the code builds").

## A second real problem found and fixed: wind had no effect in Gazebo

The user reported that after arm and takeoff in real PX4 SITL + Gazebo, the
wind did not affect the drone at all. Root cause:

- PX4 **loads Gazebo's `WindEffects` system (`gz-sim-wind-effects-system`)
  into every world automatically** (through
  `src/modules/simulation/gz_bridge/server.config`, with
  `GZ_SIM_SERVER_CONFIG_PATH`). The
  `<wind><linear_velocity>5 2 0</linear_velocity></wind>` in `windy.sdf` is
  also read correctly.
- BUT the `WindEffects` system applies the force ONLY to links marked with
  `<enable_wind>true</enable_wind>`. In PX4's `x500`/`x500_base` vehicle
  models (`Tools/simulation/gz/models/x500_base/model.sdf`) **no link has
  `enable_wind`** — confirmed: `grep -rl enable_wind .../models/` returned
  nothing. Result: the wind force is computed but never applied to the drone.
- As a reference, Gazebo's own `/usr/share/gz/gz-sim8/worlds/wind.sdf` world
  was checked — there the `WindEffects` plugin is loaded explicitly and every
  link to be affected by wind has `<enable_wind>true</enable_wind>`. PX4's
  `windy.sdf` does not contain this second part (the vehicle side).

**Solution (without touching PX4-Autopilot):** Instead of changing the model
files (a separate git repository, not changed automatically), the same
effect (and a more controlled, repeatable wind model for the project) comes
from **publishing force directly into the running simulation over
gz-transport** to the already loaded `ApplyLinkWrench` system
(`gz-sim-apply-link-wrench-system`, also ready in server.config):
`scripts/inject_wind.py` — publishes `gz.msgs.EntityWrench` messages on the
`/world/<world>/wrench` topic. Verification: `gz topic -i -t
/world/windy/wrench` confirmed the publisher/subscriber connection (the
ApplyLinkWrench system shows as the only subscriber).

```sh
python3 scripts/inject_wind.py medium   # low | medium | high | m/s
# When stopped with Ctrl+C the force stops at once (not persistent)
```

Note: while the drone is ON THE GROUND (disarmed/landed) this force has no
visible effect because of ground friction — to observe it, arm and take off
from QGroundControl (or use `scripts/test_env.sh --takeoff`).

## A third real bug found and fixed: wrong gyro axis for the camera roll

The node used `angular_velocity.z` as the camera roll rate. That is only
correct for a downward-looking camera. `x500_mono_cam` has a
**forward-looking** camera, so its optical axis is the body **x** axis.
With `z`, the Kalman filter fused the yaw rate with the image roll.

- **Fix:** new parameters `imu_roll_axis` (default `x`) and `imu_roll_sign`
  (default `1.0`) in `config/params.yaml`.
- **Verification (2026-10-11, live SITL, medium wind, 489 frames in the
  air):** correlation of the per-frame gyro integral with the image roll
  delta: x = +0.77, y = 0.04, z = -0.32. RMS per frame: gyro x 0.121°,
  image 0.129°. So axis `x` with sign `+1` is correct.

## A fourth real problem found and fixed: `gz sim` missing after installing ros_gz_bridge

After `sudo apt install ros-jazzy-ros-gz-bridge`, `start` hung at "Waiting
for the world". The package also installs `ros-jazzy-gz-tools-vendor`. With
ROS sourced, `gz` on PATH is the ROS vendor tool, which has no `sim` command,
and `GZ_CONFIG_PATH` points to the vendor config. So Gazebo did not start,
and PX4's startup script also waited for the world and failed.

- **Fix (`scripts/test_env.sh`):** unset `GZ_CONFIG_PATH`, use `/usr/bin/gz`,
  and put a shim `.run/bin/gz -> /usr/bin/gz` first in PATH so PX4 also uses
  the system Gazebo Harmonic tool.
- **Verification:** `start` with ROS sourced passed all 7 steps; camera
  ~22 Hz, IMU ~248 Hz, stabilized output ~18 Hz.

## A fifth real bug found and fixed: roll drift rotated the stabilized image

In a long SITL run the display showed `roll=-30.12 deg` and the STABILIZED
image rotated slowly. The node applied the full fused roll as the
correction. The fused roll is cumulative since start, and the vision
measurement is a sum of noisy frame deltas (a random walk). So small errors
add up, and the image is rotated by the accumulated error. The gyro bias
state does not help: the error is in the reference, not in the gyro.

Fix: correct only the roll jitter, with the same trajectory smoothing as
the translation: `correction = lowpass(roll) - roll`
(`roll_smoothing_alpha`, default 0.15). Slow drift and slow real roll are
followed; fast sway is removed. Live check (120 s, medium wind): the
rotation between raw and stabilized images stays around 0° (mean within
±0.03°, max about 1.2°) and does not grow.

This mode alone does not give an absolute horizon. It is still available
with `level_horizon: false`. The next section adds the absolute horizon.

## Level horizon with the accelerometer (`level_horizon`, default on)

The accelerometer measures the gravity vector, so it gives an absolute,
drift-free roll: `accel_roll = atan2(a_y, a_z)` for the x axis
(`atan2(-a_x, a_z)` for y; not possible for z). But one sample is a poor
roll measurement on a multirotor: the thrust is along body z, so wind and
manoeuvre accelerations hide the tilt. In SITL the correlation of the raw
accel roll with the true roll was only 0.17.

So a complementary filter is used:
`horizon_roll = fused_roll + offset`, and only the offset follows the
accelerometer slowly: `offset += k * (accel_roll - horizon_roll)`,
`k = dt / (horizon_time_constant_s + dt)` (default 3 s). Fast sway comes
from the gyro/vision fusion; the slow level comes from gravity. Samples with
`| |a| - g | > horizon_accel_tolerance * g` (default 0.15) are skipped. The
image is rotated by `-horizon_roll`, which removes the sway and keeps the
horizon level. The node publishes `~/horizon_roll_rad`.

Live check (SITL, medium wind, 120 s), against the true roll from the
Gazebo IMU orientation: correlation 0.89, error RMS 0.24°–0.37° per 20 s
window, error mean within ±0.19°, no growth over time. True roll std was
0.67°.

Limits: a long, steady lateral acceleration (for example a long turn) tilts
the estimated horizon. Increase `horizon_time_constant_s` if this happens.
The PX4 attitude estimate (EKF2) would be a better absolute reference on a
real drone, because it also models these effects.

## Red square landing with YOLO (added 2026-10-11)

Goal: the drone finds a red square on the ground and lands on it. Only
the shape AND the color together make a target: red circles, triangles and
rectangles, and squares of other colors must be ignored.

- **World:** `worlds/landing_test.sdf` - three 1.2 m red square pads at
  (5, 3), (-6, 5), (6, -5) and nine distractors.
- **Drone:** `gz_x500_mono_cam_down` (camera pitched 90 deg down). Image up
  = body forward, image right = body right (verified in SITL: the three
  pads appear where the world file puts them).
- **Dataset:** `landing/generate_dataset.py`, synthetic, auto-labeled:
  grey ground with patches, shadows, light gradients; pinhole projection
  with the SITL camera FOV, altitude 1.2-12 m, camera tilt (sway), blur,
  motion blur, noise, JPEG. 6000 train / 1000 val images. Distractor colors
  that are close to red (dark red, red-orange) were removed: they made
  labels ambiguous.
- **Model:** YOLO11n, 640 px, 1 class, small hue augmentation (color is the
  key feature). Training on the RTX 4050 laptop GPU (batch 16; 32 ran out of
  memory). mAP50 on the synthetic val set: 0.907 after epoch 1, 0.989 after
  epoch 8.
- **Lander:** `landing/red_square_lander.py` - takeoff to 8 m, offboard
  velocity control. Pixel offset of the box center -> ground offset in
  meters (`alt * tan(hfov/2)`), P control (0.6 1/s, max 2 m/s), descend
  only while centered, PX4 LAND below 1 m.

Problems found in the first SITL flights and their fixes:

1. **Offboard lost -> failsafe RTL.** One YOLO inference took 2.6 s (the GPU
   was shared with training and Gazebo). The control loop sent no setpoint,
   PX4 left offboard and started RTL, and the drone fell from 7.7 m to
   1.9 m. Fix: setpoints are sent from their own 20 Hz thread; a command
   older than 0.5 s becomes a hover. The model is also warmed up (first
   CUDA inference) before the drone is under control.
2. **Pad lost near the ground -> sideways search at 0.9 m.** Below ~1 m the
   pad fills the image and is not detected. Fix: if the pad was centered in
   the last 3 s and the drone is below `land_alt + 0.7 m`, land. If the pad
   is lost below the search altitude, climb straight up first (`CLIMB`)
   and fly the search pattern only at search altitude.
3. **Up-and-down oscillation at 2.5-3.5 m.** With the epoch-1 model the
   confidence of the locked pad was 0.55-0.61, just above the 0.55
   threshold, and it dropped below the threshold during the descent. Fix:
   hysteresis - a new pad needs 0.55, the locked pad is kept down to 0.30.
   With the epoch-8 model the confidence was 0.84-0.88.
4. **The lander process did not exit** after the landing (rclpy spin thread
   / OpenCV window). It kept the MAVLink port, so the next run could not
   arm. Fix: `os._exit(0)` at the end; `stop_env.sh` also uses `kill -9`
   for the lander.
5. **A red triangle was detected as a square** by the epoch-1 model
   (confidence 0.32-0.51). The acquire threshold (0.55) blocks it; the
   later model must be checked on live frames again.

Result (low wind, 2026-10-11): takeoff from home, pad at (5, 3) locked from
7.6 m, landed at (5.028, 3.025): error 3.7 cm. No failsafe.

Open points: PX4 denied a second arm after a landing ("Resolve system
health failures first", health_report arming error bit 20 "system"); a full
restart cleared it, cause not found yet. The gyro sign of the downward
camera for the stabilization node (`imu_roll_axis z`, sign -1) is from
geometry and is not verified with data yet.

## Code review and optimization (2026-10-11)

All source files were read and changed where a measurable or clear gain was
found. Earlier numbers in this file (for example the demo's 20.5%
translation improvement) were measured with the old code and stay as they
were.

### Better method: motion measured about the image center

`estimateAffinePartial2D` returns the rotation about the coordinate origin
(the top-left pixel). A pure roll about the optical axis therefore showed
up as a large fake translation `(I - R) * center` (about 14 px per degree
at 1280 px). The translation smoother then "corrected" a translation that
did not exist, and it fought the roll correction (which rotates about the
center). `FrameMotionEstimator` now subtracts the image center from the
points first. Demo (`stabilization_demo`, same synthetic sway):

| | before | after |
|---|---|---|
| roll jitter improvement (low/medium/high) | 45.1% | 45.0-45.1% (unchanged) |
| translation jitter improvement (medium) | 20.5% | 64.2% |
| true translation jitter, raw (medium) | 8.27 px/frame (included roll) | 4.42 px/frame |

### Node (`turbulence_stabilization_node.cpp`, CMake)

| Problem | Change |
|---|---|
| No build type: colcon compiled with no optimization | `CMakeLists.txt` defaults to Release (`-O3 -DNDEBUG`, checked in `flags.make`) |
| 3 full-frame copies per frame (`toCvCopy`, `toImageMsg`, `publish(const&)`) | `toCvShare` (no copy); `warpAffine` writes directly into the outgoing message; `publish(std::move(unique_ptr))` |
| LK + corner detection on 1280x960 | tracked at `track_width_px` = 640 (4x fewer pixels); translation scaled back to full-resolution pixels; roll is scale-free |
| OpenCV started 16 worker threads for short loops (most time spent waking and syncing them) | `opencv_threads` = 4 |
| Preview: 2 full-frame resizes + `imshow` for every frame | built only at ~15 Hz, before the message is moved away |
| rgb8 image converted with `COLOR_BGR2GRAY` (red and blue weights swapped) | conversion follows the encoding |
| IMU callback (250 Hz) compared axis strings | axis index computed once |
| Kalman `update()` built a temporary matrix; P could become asymmetric in a long run | `P -= K * P.row(0)`, P symmetrized |
| `geometry_msgs` used but not declared | added to CMake and `package.xml` |

Measurement: the old build (git HEAD) and the new build ran side by side on
the same camera stream for 30 s (the machine was also training the YOLO
model, so absolute numbers are inflated, and both nodes received only about
a third of the camera frames):

| | old | new |
|---|---|---|
| CPU | 95% of one core | 42% of one core |
| CPU per processed frame | 495 ms | 284 ms |

The stabilized frame was compared with the raw frame while the drone stood
still: encoding and step are equal and the mean difference is 0.00, so the
zero-copy path writes the correct image.

### Lander (`landing/red_square_lander.py`)

| Problem | Change |
|---|---|
| **Oscillation:** the control used the pad offset of an old image (image + YOLO + PX4 delay). With gain 0.6 it became a limit cycle of +-3 m with a period of about 5 s: 36 s in ALIGN at 8 m, 71 s per flight | The pad is stored as a fixed position in the local frame (position at the image time + measured offset, interpolated from a 200-sample history, low-passed). The control uses the CURRENT position. Flight time 71 s -> 27.7 s, no oscillation. The pad is also followed for up to 2 s when it is not visible |
| **Log tail lost:** `os._exit(0)` skipped the CSV flush; the `LAND` row was missing | flush every second and before exit |
| The loop ran YOLO again on the same image when it was faster than the camera | `Camera.get_frame()` waits for a NEW frame; the color conversion happens only for used frames |
| FP32 inference | FP16 on the GPU (`quantize=16`; `half` is deprecated in this ultralytics version) |
| `res.plot()` copied and drew on the full frame every loop | boxes drawn on the half-size preview at 10 Hz |
| Pad lock radius had `1280` hard-coded | uses the real image width |
| Landing wait loop had no timeout | 120 s limit, then an error exit |
| Heartbeat, setpoint and command threads wrote to one MAVLink connection without a lock | `send_lock` |

### Scripts

- `inject_wind.py`: the loop used a fixed `dt` and `sleep(dt)`, so it ran
  slower than real time (correlation times and gust length too long). It now
  uses the real elapsed time and a fixed schedule.
- `stop_env.sh`: `pkill -f "<name>"` also kills the shell whose command line
  contains `<name>` (this ended our own shell with exit code 144 twice).
  The patterns are now bracket expressions (`"[i]nject_wind.py"`).
- `test_env.sh`: a lock file stops a second start while the first still
  runs (two overlapping starts had left two ROS bridges).
- `generate_dataset.py`: multiprocessing (`--workers`) and the soft masks
  are drawn at 1/4 resolution. 160 images: 28.5 s -> 7.4 s. Each image
  depends only on (seed, index), so the result is the same for any worker
  count. The dataset in `landing/dataset` was NOT regenerated (it is the
  data of the running training; the new generator makes different images
  than the old one).
- `stabilization_logger.py`: flush once per second instead of after every
  row.

### Found but not changed

- **Wind force may be about 5x too weak (to be measured).**
  `ApplyLinkWrench` applies a non-persistent wrench for one physics step.
  `inject_wind.py` publishes at 50 Hz and the physics runs at 250 Hz, so
  the average force would be about 1/5 of the intended one. The presets were
  tuned by their visible effect, so changing it needs a measurement first
  (free model + constant force).
- `scripts/start_env.sh`, `scripts/run_sitl_gazebo.sh` and
  `worlds/wind_{low,medium,high}.sdf` are the older method that
  `test_env.sh` replaced. They are documented in the README and kept; they
  can be removed.
- `takeoff.py` and the lander both contain MAVLink arm/takeoff code.

## 3-axis gyro + rotation homography (`gyro_homography`, default since 2026-10-12)

The method review of 2026-10-12 (see `LOG.md`) found that the gyro was
used on one axis only: pitch/yaw sway was removed only by the optical-flow
translation, which is noisy and fails on low-texture scenes. Gyro-based EIS
(Gyroflow, GoPro) uses all three gyro axes and re-projects each frame with
a rotation homography. That is now the default mode:

1. **`AttitudeEstimator`** (Mahony complementary filter): the 3-axis gyro is
   integrated into a quaternion; the accelerometer gravity vector pulls roll
   and pitch to level (time constant `horizon_time_constant_s`, 3 s) and the
   integral term estimates the gyro bias on those axes (critically damped:
   `ki = kp^2 / 4`). Samples with `| |a| - g | > horizon_accel_tolerance * g`
   are skipped. For the first 5 s the gains are raised 4x: with the normal
   gains a 0.01 rad/s bias took about 30 s to learn (horizon error up to
   1.4 deg at 10 s; with the startup gains 0.26 deg).
2. **Attitude at the image time:** the node keeps 1 s of attitude history and
   interpolates (SLERP) to the image `header.stamp`. Before, the newest IMU
   state was used for an older image (part of the time-alignment item of
   the review).
3. **`RotationStabilizer`:** camera orientation = body attitude * mount
   (`camera_mount_rpy`, Gazebo camera link -> optical frame). It is smoothed
   with a per-frame SLERP low-pass (`rotation_smoothing_alpha`, 0.15). With
   `level_horizon`, the smoothed orientation is turned about its optical
   axis so that image "down" is world down (skipped when the camera looks
   almost straight up/down). The output is rendered with
   `H = K * R_target^T * R_real * K^-1` (`warpPerspective`); K from
   `camera_info` (`camera_hfov_rad` until the first message).

No optical flow runs in this mode. The older method is still available with
`stabilization_mode: roll_fusion` (launch argument of the same name).

**Demo (`scripts/run_demo.sh`), rewritten:** 3-axis synthetic sway (roll /
pitch / yaw amplitudes 1/0.7/0.5, 3/2/1.5, 6/4/3 deg for low/medium/high, plus
a slow 5 deg yaw pan that must be kept), forward camera (hfov 1.74 rad),
far scene, simulated 240 Hz gyro (bias (0.01, -0.008, 0.006) rad/s, noise
0.005) and accelerometer (noise 0.2 m/s^2). Both methods run on the same
frames; the jitter is measured in each output image with the same optical
flow estimator. Improvement of the RMS frame-to-frame jitter against raw:

| case | roll: roll_fusion | roll: gyro_homography | translation: roll_fusion | translation: gyro_homography |
|---|---|---|---|---|
| low, textured | 97.1% | 94.2% | 62.0% | 61.4% |
| medium, textured | 96.3% | 97.7% | 65.7% | 63.9% |
| high, textured | 96.0% | 98.3% | 65.7% | 62.7% |
| low, sparse | 92.6% | 91.9% | 61.8% | 62.2% |
| medium, sparse | 91.2% | 96.2% | 65.5% | 66.5% |
| high, sparse | 90.5% | 96.6% | 64.2% | 67.1% |

Against the true rotation (gyro_homography only): 3D rotation jitter
-75% (low) to -79% (high); horizon tilt RMS 0.41 deg over the run and
0.09-0.11 deg in the second half (raw: 0.79 / 2.37 / 4.74 deg).

Reading: on a well-textured synthetic scene the two methods are about equal
(both use the same smoothing factor, which sets the residual). The gyro
method is clearly better on roll when the scene has little texture (the
optical flow then has few features), keeps the horizon level, and needs no
optical flow at all. The residual translation (about 35%) is the part of
the 1.3 Hz sway that the 0.15 smoothing passes on purpose; lower
`rotation_smoothing_alpha` removes more but lags more.

Limits: pure rotation model (translation of the drone itself is not
corrected; for a distant scene it is small). Yaw has no absolute
reference; it is only used relative to its smoothed trajectory. No crop or
limit of the correction yet (`BORDER_REPLICATE` edges).

**Live SITL A/B (2026-10-13):** PX4 SITL + Gazebo, `turbulence_test`,
forward camera, drone hovering at 5 m. Both modes ran at the same time as
two nodes on the same `/camera/image_raw` and IMU; `scripts/measure_jitter.py`
measured the three image streams together, 60 s per run, only on truly
consecutive frames (header stamp gap < 1.5x the frame period; see LOG.md for
why). RMS frame-to-frame jitter, mean of the runs, and change against raw:

| wind (runs) | raw roll | gyro_homography | roll_fusion | raw transl. | gyro_homography | roll_fusion |
|---|---|---|---|---|---|---|
| medium, 8 m/s (3) | 0.588 deg | 0.171 deg (-71%) | 0.341 deg (-42%) | 13.25 px | 11.14 px (-16%) | 11.27 px (-15%) |
| low, 3 m/s (2) | 0.073 deg | 0.029 deg (-61%) | 0.034 deg (-53%) | 1.90 px | 1.62 px (-15%) | 1.49 px (-21%) |

Reading: in the live simulation the gyro method removes clearly more roll
jitter than roll_fusion (at medium wind about 0.17 vs 0.34 deg). Translation
is about equal for both and only 15-20% lower than raw, much less than the
~65% of the synthetic demo. The live sway is not a clean 1.3 Hz sine and the
drone translates as well, which a rotation-only correction does not remove.
Caveats: few gyro_homography pairs per run (66-168), because that node
published only 17-18 Hz against a 23-27 Hz camera (roll_fusion node: 19-24
Hz), so more of its frames were not consecutive. The cause of the lower rate
is open. `high` wind (14 m/s) could not be measured: the drone flipped and
Gazebo crashed (LOG.md, 2026-10-13).

## How to observe / try (without PX4 SITL + ROS2 bridge)

A standalone demo runs the **real stabilization classes** (without
ROS2/rclcpp, only OpenCV+Eigen):

```sh
./scripts/run_demo.sh low      # ~3 deg / ~4 px amplitude sway
./scripts/run_demo.sh medium   # ~3-4.5 deg / ~10-15 px (default)
./scripts/run_demo.sh high     # ~6-9 deg / ~20-30 px
```

Output (`demo_output/`):
- `comparison.mp4` — **side-by-side** video of the synthetic shaky (raw)
  camera image and its stabilized version. The caption shows the true roll
  angle and the filter estimate on each frame.
- `metrics.csv` — per-frame true roll, fusion estimate, gyro bias estimate,
  jitter before/after stabilization (degrees and pixels).
- RMS jitter summary comparison on stdout.

Synthetic scenario: at time `t`, `roll_true(t)` and `translation_true(t)` are
the sum of two sinusoids (1.3 Hz "slow gust" + 3.7 Hz "mechanical
vibration"); the IMU is simulated from the analytic derivative of this
signal with realistic bias (0.01 rad/s) and noise (std 0.005 rad/s); the
camera image is a crop of a textured scene rotated and shifted by this
signal. This is NOT real PX4 SITL data — but it is enough and fast to verify
the pipeline math and code paths with the real classes.

## Physical assumptions and limitations (must be noted clearly)

- The 2D rotation returned by `estimateAffinePartial2D` matches the camera
  rotation **about its optical axis (roll)**. Pitch/yaw rotations (for a far
  scene) look like translation in the image — so we handle them separately
  with `TranslationTrajectorySmoother`, not as rotation.
- Which gyro axis matches the camera roll axis depends on the mounting
  alignment of the IMU and camera. It is set with `imu_roll_axis` /
  `imu_roll_sign` (default `x`, `+1` for the forward camera of
  `x500_mono_cam`, verified in SITL). On real hardware, verify it again or
  add a full axis transform (extrinsic calibration).
- In very low-texture scenes (if `FrameMotionEstimator` finds < 12 inliers)
  the image measurement is skipped and only gyro integration is used (drift
  can build up) — this is normal, expected "graceful degradation".

## ROS2 / Gazebo version and wind test

- Installed environment: **ROS2 Jazzy + Gazebo Harmonic (gz-sim 8.15)**,
  Ubuntu 24.04. `~/PX4-Autopilot` is already cloned and built with
  `px4_sitl_default`.
- User note: "it does not need to be very long-lived; if the project life
  ends, it should be ready to move to a different ROS2/Gazebo combination."
  So the `turbulence_stabilization` package depends only on standard ROS2
  interfaces: `sensor_msgs/msg/Image`, `sensor_msgs/msg/Imu`. There is **no
  direct dependency** on PX4-specific message types (`px4_msgs`) or
  Gazebo-specific APIs — the source bridge (ros_gz_bridge, MAVROS, real
  driver) does not matter.
- **Wind test (confirmed from PX4 documentation):** the PX4 Gazebo Harmonic
  integration supports the `PX4_GZ_WORLD` environment variable; PX4's own
  built-in `windy` world (`Tools/simulation/gz/worlds/windy.sdf`,
  `<wind><linear_velocity>5 2 0</linear_velocity></wind>`) can be used
  directly:
  ```sh
  PX4_GZ_WORLD=windy make px4_sitl gz_x500
  # or
  make px4_sitl gz_x500_windy
  ```
- To test different wind speeds, 3 variants based on `windy.sdf` are in this
  project's `../worlds/` folder: `wind_low.sdf` (~3 m/s), `wind_medium.sdf`
  (~8.5 m/s), `wind_high.sdf` (~15.8 m/s). For PX4 to find them, add them as
  symbolic links under `PX4-Autopilot/Tools/simulation/gz/worlds/` (see the
  instructions in `scripts/run_sitl_gazebo.sh`) — this step **changes the
  PX4-Autopilot checkout, so it was not done automatically**; run it by hand
  with user approval.
- The main test method is now `scripts/test_env.sh` with
  `worlds/turbulence_test.sdf`: it opens the project world in Gazebo itself,
  so no symbolic link in PX4-Autopilot is needed.

## Test plan

1. **Unit/offline test:** compare the estimates of `FrameMotionEstimator`
   and `RollRateFusionFilter` with known true values on a sequence of fixed
   test images with injected synthetic roll/translation jitter.
2. **SITL wind test:** while flying at low / medium / high wind, compare the
   `/turbulence_stabilization_node/roll_jitter_rad` and
   `/turbulence_stabilization_node/translation_jitter_px` metrics; observe
   how stabilization quality degrades as wind increases.
3. **Metric collection:** the `stabilization_logger` node of
   `stabilization_metrics_py` (Python) writes the jitter metrics with
   timestamps to CSV.

## Alternatives not used but noted

- A full 3D (quaternion) EKF that also estimates pitch/yaw from the gyro and
  reprojects with the camera intrinsics (K) (as Gyroflow does): more general
  but needs camera calibration and more complex math. The roll-only +
  separate translation smoothing approach is enough and simpler for most
  wind-induced vibration scenarios; it can be extended with this note if
  needed.
- Learning-based stabilization (deep video stabilization): needs a GPU; out
  of scope for now with a companion computer target.

## Crop-aware smoothing, 80% crop (2026-10-16, new default)

Why: the per-frame EMA passed most of the slow sway (0.45-1 Hz) and, with
no crop, showed the smeared `BORDER_REPLICATE` edge. Method: the non-linear
filter of Bell, Troccoli and Pulli ("A Non-Linear Filter for
Gyroscope-Based Video Stabilization", ECCV 2014), causal (no lookahead):

- Output = the centered 80% of the frame, zoomed to full size
  (`output_crop`, 1.25x). The 20% margin is split into an inner region
  (`crop_inner_region` 0.9) and an outer band.
- While the crop window of the virtual camera stays in the inner region,
  its angular change decays (`crop_decay` 0.95 per frame): the view is held
  still like a tripod. In the outer band its change is pulled to the real
  motion with `alpha = 1 - w^crop_beta` (w = 0 at the inner boundary, 1 at
  the frame edge), so the window does not leave the frame.
- `rotation_smoothing: ema` keeps the older method (with the same crop).
- No horizon levelling in this mode: in a crosswind the drone leans (~7 deg
  at 8 m/s) and levelling that uses up the crop margin; three attempts to
  level within the margin either rolled the image or stopped holding it
  still (LOG.md). The horizon follows the slow lean without shaking.
- Topic `~/crop_overshoot_px` (> 0: border pixels visible). Unit tests in
  `test/test_rotation_stabilizer.cpp` (gtest, 6 tests).

Live SITL (camera 30 Hz, flow-measured frame-to-frame jitter of the output,
consecutive frames; wind torque retuned, see below):

| wind | output | roll / yaw / pitch (deg/frame) | border visible |
|---|---|---|---|
| low 3 m/s | raw | 0.073 / 0.208 / 0.059 | - |
| low | EMA 0.15 | 0.026 / 0.148 / 0.036 | 0% |
| low | crop_aware | 0.006 / 0.007 / 0.006 | 0% |
| medium 8 m/s | raw | 0.139 / 0.289 / 0.142 | - |
| medium | crop_aware | 0.092 / 0.183 / 0.111 | 0% |

At medium wind on the same IMU, the offline replay gives roll / yaw /
pitch -49 / -40 / -34% for crop_aware and -81 / -24 / -15% for the EMA
(roll locked by levelling), border visible 0% vs 2.9%. With three
stabilizer nodes plus a recorder running at once the nodes dropped frames
and the crop_aware output looked no better than raw; measure one node at a
time.

**Wind torque retuned (`scripts/inject_wind.py`):** since the script
applies the full force (one message per physics step), the rotational
turbulence torque made a ±11 deg yaw sway at medium wind. `TORQUE_ARM`
0.25 -> 0.05 m (about the effective torque at which the levels were
chosen). Attitude std yaw / pitch / roll: medium 11.0 / 4.2 / 4.5 ->
1.7 / 3.4 / 1.7 deg; high: 9.5 / 8.9 / 7.5 deg, flies without failsafe.

## Next steps (not done yet, need approval)

- [ ] Fine-tune the Kalman filter covariance/process noise
      (the demo reached 45%/20% improvement; real EIS systems usually reach
      higher ratios — experiment with the initial covariance of
      `RollRateFusionFilter` and the `alpha` value of
      `TranslationTrajectorySmoother`, see `scripts/run_demo.sh`).
- [x] Bridge the Gazebo camera + IMU topics to ROS2 with `ros_gz_bridge`
      and run the node end to end (done 2026-10-11).
- [ ] Measure the stabilization improvement in SITL (raw vs stabilized
      jitter at low / medium / high wind), gyro_homography vs roll_fusion
      on the same camera stream (blocked on 2026-10-12 by an NVIDIA
      driver/library mismatch; needs a reboot).
- [ ] gyro_homography: verify the downward camera (`camera_mount_rpy`
      [0, 1.5707, 0]) in the landing world; add a crop/limit for large
      corrections.
- [x] Verify/correct the IMU-camera axis alignment (done 2026-10-11: axis x, sign +1).
- [x] Add unit tests (gtest). (22 gtests pass on Ubuntu, 2026-11-28)
- [x] Ablation ground truth: ros_gz_bridge dropped names and stamps of
      `dynamic_pose/info` (Pose_V -> TFMessage), rate 53 Hz. Fixed
      2026-11-28: `record_gt.py` (gz-transport) + 250 Hz server.config copy.
- [x] Ablation trial run: C4c_oracle worse than C4 (0.215 vs 0.197). The
      20 s run was too short; on 75 s oracle = C4 (0.213 / 0.212).
- [x] AttitudeEstimator jump up to 0.51 deg/frame: the 5 s startup gain
      phase (replay starts in the air); inside the 5 s metric warm-up, so
      results are not affected (LOG.md 2026-11-28).
- [x] Ablation high wind: 4/10 flights flipped or crashed Gazebo. Fixed
      2026-11-28: reject check (span, tilt) + 3 retries; high n = 9 (seed 6
      flips every time).
- [x] SITL grid (2026-11-28): C4 only 23.7% at medium, 0.2% at high. Chosen:
      crop 0.7 + look-ahead 15 frames (500 ms), now the node default
      (`lookahead_frames`); live high-wind translation jitter -39% vs raw.
- [ ] Optional: start the replay estimator before the frames, or skip the
      startup boost when the node starts in the air.
- [ ] High wind (live SITL 2026-11-28): stabilized translation jitter
      16.3 px vs raw 12.8 px; roll only 5% lower.
- [ ] Landing: test at medium/high wind, re-check the triangle false
      positive with the final model, find the cause of the second-arm denial.
- [ ] Verify the downward-camera gyro sign (`imu_roll_axis z`, sign -1).
- [ ] Add real (Gazebo-captured) images to the YOLO dataset.
- [ ] Measure the real wind force that `inject_wind.py` applies (see "Found
      but not changed" in the code review section).
- [ ] Retrain on the dataset from the faster generator when the current
      training is finished (optional).
- [ ] **Phase 2 (later):** compensation of camera/transmission latency
      (time synchronization + prediction based) — outside the scope of this
      session, to be handled as a separate task.

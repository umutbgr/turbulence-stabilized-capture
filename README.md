# Stabilized Image Capture in Turbulent Air

A project that stabilizes a drone camera image against wind-induced sway and
vibration, tested with PX4 + MAVLink + ROS2 + Gazebo.

> **Note:** Compensation of camera/transmission latency is planned as
> **phase 2**; for now this repository covers only phase 1 (wind/vibration
> stabilization). Details and reasoning:
> [`docs/optimization_plan.md`](docs/optimization_plan.md).
> Work log: [`LOG.md`](LOG.md).

## Approach (summary)

Default (`stabilization_mode: gyro_homography`), the method of gyro-based
EIS such as Gyroflow: the 3-axis gyro gives the camera orientation, the
accelerometer keeps roll/pitch drift-free and estimates the gyro bias
(Mahony filter), the orientation is smoothed, and each frame is
re-projected from its real orientation to the smoothed one with the
rotation homography `H = K * R_target^T * R_real * K^-1`. The attitude is
interpolated to the image timestamp. No optical flow is needed, so it also
works on low-texture scenes:

```
IMU (sensor_msgs/Imu) ──> AttitudeEstimator (3-axis gyro + accel) ──> attitude history
                                                                          │ (at image stamp)
camera_info (K) ─────────────────────────────┐                           v
camera (sensor_msgs/Image) ──> RotationStabilizer (SLERP smoothing, level horizon)
                                  ──> warpPerspective(H) ──> /turbulence_stabilization_node/stabilized
```

The older roll-only method (`stabilization_mode: roll_fusion`) is kept for
comparison: Kalman fusion of the gyro roll axis and an optical-flow roll
measurement, plus trajectory smoothing of the optical-flow translation
(`RollRateFusionFilter`, `FrameMotionEstimator`,
`TranslationTrajectorySmoother`, `warpAffine`):

```
IMU (sensor_msgs/Imu)      ──> RollRateFusionFilter (gyro predict) ─┐
                                                                     ├─> warpAffine ─> /turbulence_stabilization_node/stabilized
camera (sensor_msgs/Image) ──> FrameMotionEstimator (optical flow) ─┤
                                │                                   │
                                └─> RollRateFusionFilter.update()    │
                                └─> TranslationTrajectorySmoother ───┘
```

## Directory layout

```
docs/optimization_plan.md                 optimization method decisions + test plan
LOG.md                                    chronological work log
worlds/turbulence_test.sdf                test world with visual targets for optical flow
worlds/wind_{low,medium,high}.sdf         Gazebo worlds based on PX4 windy.sdf, different wind speeds
config/gz_bridge.yaml                     ros_gz_bridge config (Gazebo camera/IMU -> ROS2)
ros2_ws/src/turbulence_stabilization/     main algorithm package (C++, ament_cmake)
ros2_ws/src/stabilization_metrics_py/     logger that writes jitter metrics to CSV (Python, ament_python)
scripts/test_env.sh                       starts the turbulence test environment with ONE COMMAND
scripts/inject_wind.py                    injects real-time turbulent wind force into the running simulation
scripts/measure_jitter.py                 frame-to-frame jitter of raw/stabilized image topics (SITL A/B)
scripts/takeoff.py                        automatic arm + takeoff over MAVLink
scripts/start_env.sh                      older: PX4+Gazebo+QGC+wind with the windy world (idempotent)
scripts/stop_env.sh                       stops everything started above
scripts/run_sitl_gazebo.sh                start script for PX4 SITL + Gazebo (windy world) only
scripts/run_demo.sh                       standalone demo (no PX4/Gazebo needed, see below)
demo_output/                              run_demo.sh outputs (video + CSV)
worlds/landing_test.sdf                   landing world: red square pads + distractor shapes
config/gz_bridge_landing.yaml             bridge config for the landing world (downward camera)
landing/generate_dataset.py               synthetic YOLO dataset of red squares (with distractors)
landing/train.py                          trains the YOLO detector -> landing/weights/red_square.pt
landing/red_square_lander.py              YOLO detection + PX4 offboard landing on a red square
landing/weights/red_square.pt             trained detector (1 class: red_square)
```

## Red square landing (YOLO)

The drone (`gz_x500_mono_cam_down`, downward camera) takes off, finds a red
square pad with a YOLO model, flies over it, descends and lands on it.
Red circles, triangles, a rectangle and squares of other colors are
distractors.

```bash
# One-time setup: YOLO venv (system python, ROS-compatible numpy < 2)
/usr/bin/python3 -m venv --system-site-packages .venv-yolo
.venv-yolo/bin/pip install "numpy<2" ultralytics pymavlink

# Optional: rebuild the dataset and retrain (weights are in the repo)
/usr/bin/python3 landing/generate_dataset.py      # 6000 train + 1000 val images
.venv-yolo/bin/python landing/train.py            # copies best.pt to landing/weights/

# Run: landing world + stabilization window + lander window
start low --landing --no-qgc
```

Telemetry of each flight is written to `logs/landing.csv` (phase, altitude,
confidence, pad offset, velocity command).

## Requirements (verified on this machine)

- ROS2 Jazzy (`/opt/ros/jazzy`)
- Gazebo Harmonic / gz-sim 8.x
- OpenCV 4.6, Eigen3 3.4, `cv_bridge`
- `~/PX4-Autopilot` (cloned and built with `px4_sitl_default`;
  world selection with `PX4_GZ_WORLD` is confirmed in PX4's own
  documentation)
- `pymavlink`, `python3-gz-transport13`, `python3-gz-msgs10`

Needed for the SITL integration: `ros_gz_bridge`
(Gazebo <-> ROS2 camera/IMU topic bridge):
`sudo apt install ros-jazzy-ros-gz-bridge`.

## Turbulence test environment (main method)

Drone with camera (`gz_x500_mono_cam`) + world with visual targets
(`worlds/turbulence_test.sdf`) + turbulence. No files are added to the
PX4-Autopilot folder.

Shortcut: the `start` command (`~/.local/bin/start`) runs
`scripts/test_env.sh --takeoff` and passes all options through
(`start`, `start high`, `start --wind 6`, `start --stop`).

```bash
./scripts/test_env.sh low|medium|high     # preset level: 3 / 8 / 14 m/s
./scripts/test_env.sh 11                   # mean wind, m/s (0-40)
./scripts/test_env.sh 11 --dir 90          # wind direction, degrees
./scripts/test_env.sh high --takeoff       # automatic arm + 5 m takeoff
./scripts/test_env.sh medium --no-qgc      # do not open QGroundControl
./scripts/test_env.sh medium --no-display  # run the stabilization node without a window
./scripts/test_env.sh --wind 6             # change only the wind while running
./scripts/test_env.sh --stop               # stop everything
```

Turbulence model (`scripts/inject_wind.py`): mean wind +
Dryden-like Gauss-Markov turbulence + random gusts + rotational
turbulence (torque). Tuning constants are at the top of the file.

When `ros_gz_bridge` is installed, the script also starts the stabilization
node with a window that shows the raw and stabilized images side by side.

ROS2 topics (`config/gz_bridge.yaml`): `/camera/image_raw`,
`/camera/camera_info`, `/imu`, `/clock`. Same as `params.yaml`.

## Older: start/stop with the windy world

To bring up PX4 SITL + Gazebo (windy world) + QGroundControl + wind
injection in one step:

```bash
./scripts/start_env.sh medium windy   # [level] [world], both optional
```

Each component is **idempotent** — if it already runs, it is not restarted,
only reported (no second conflicting PX4/Gazebo/QGC instance is opened).
Logs are written under `logs/`. To stop:

```bash
./scripts/stop_env.sh
```

## Quick try without PX4/Gazebo

To see the real stabilization code right away:

```bash
./scripts/run_demo.sh medium           # low | medium | high
./scripts/run_demo.sh medium sparse    # almost no texture (sky / flat ground)
```

This generates synthetic 3-axis wind sway (roll, pitch, yaw with known true
values; simulated gyro and accelerometer with bias and noise), runs BOTH
methods on the same frames and produces `demo_output/comparison.mp4`
(raw | roll_fusion | gyro_homography, side by side) and
`demo_output/metrics.csv` (per-frame numeric data).

With this demo, a **real bug** was found and fixed: the image-based
rotation measurement (`estimateAffinePartial2D`) worked with the opposite
sign to the render/correction steps (`getRotationMatrix2D`) — details in
`docs/optimization_plan.md` and `LOG.md`.

## Build

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## Running (wind test)

1. Terminal 1 — test environment (Gazebo + PX4 SITL + bridge + turbulence):
   ```bash
   ./scripts/test_env.sh medium --takeoff
   ```
   **Important:** the drone does not move while it is **on the ground**
   (ground friction). The sway is visible after arm + takeoff.
2. Terminal 2 — stabilization node:
   ```bash
   cd ros2_ws && source install/setup.bash
   ros2 launch turbulence_stabilization sitl_test.launch.py
   ```
3. Terminal 3 (optional) — write jitter metrics to CSV:
   ```bash
   source ros2_ws/install/setup.bash
   ros2 run stabilization_metrics_py stabilization_logger
   ```

## Status / known gaps

The stabilization node and the red square lander are tested in PX4 SITL +
Gazebo through the bridge (see `LOG.md`). Known gaps are listed in
`docs/optimization_plan.md` → "Next steps".

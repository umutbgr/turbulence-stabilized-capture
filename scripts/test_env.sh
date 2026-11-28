#!/usr/bin/env bash
# Starts the turbulence test environment with one command:
#   1) Gazebo: worlds/turbulence_test.sdf (world with visual targets) + GUI
#   2) PX4 SITL: drone with camera (gz_x500_mono_cam)
#   3) ros_gz_bridge: camera + IMU -> ROS2 (/camera/image_raw, /imu)
#   4) QGroundControl
#   5) Turbulence injection (scripts/inject_wind.py)
#   6) Automatic arm + takeoff (with --takeoff)
#   7) Stabilization node + raw/stabilized display window (needs ros_gz_bridge)
#
# With --landing: worlds/landing_test.sdf, drone with a downward camera
# (gz_x500_mono_cam_down), and step 7 runs landing/red_square_lander.py
# (YOLO finds a red square and the drone lands on it; it also takes off) as
# step 8. The stabilization window also opens in this mode (gyro axis z).
#
# No file is added to the PX4-Autopilot folder. This script opens the
# project world in Gazebo; PX4 finds the running world and spawns the drone.
#
# Usage:
#   ./scripts/test_env.sh low|medium|high      # preset level (3 / 8 / 14 m/s)
#   ./scripts/test_env.sh 11                    # mean wind, m/s (0-40)
#   ./scripts/test_env.sh 11 --dir 90           # wind direction, degrees
#   ./scripts/test_env.sh high --takeoff        # automatic arm + 5 m takeoff
#   ./scripts/test_env.sh medium --no-qgc       # do not open QGroundControl
#   ./scripts/test_env.sh medium --no-display   # run the node without a window
#   ./scripts/test_env.sh medium --seed 3       # fixed turbulence seed (repeatable runs)
#   ./scripts/test_env.sh medium --no-node      # do not start the stabilization node
#   ./scripts/test_env.sh low --landing         # red square landing test
#   ./scripts/test_env.sh --wind 6              # only change the wind
#   ./scripts/test_env.sh --stop                # stop everything
set -uo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"
PX4_ROOTFS="$PX4_DIR/build/px4_sitl_default/rootfs"
WORLD_FILE="$PROJECT_DIR/worlds/turbulence_test.sdf"
WORLD_NAME="turbulence_test"
PX4_MODEL="gz_x500_mono_cam"
GZ_MODEL_NAME="x500_mono_cam_0"
BRIDGE_CONFIG="$PROJECT_DIR/config/gz_bridge.yaml"
QGC_APPIMAGE="$HOME/Applications/QGroundControl-x86_64.AppImage"
LOG_DIR="$PROJECT_DIR/logs"
RUN_DIR="$PROJECT_DIR/.run"
export GZ_IP=127.0.0.1
# ROS 2 Jazzy ros_gz packages add their own gz tool (gz_tools_vendor) with no
# "sim" command, and ROS sets GZ_CONFIG_PATH for it. Use the system Gazebo
# Harmonic tool and its default config for all Gazebo commands. PX4's startup
# script also calls "gz" from PATH, so a shim directory goes first in PATH.
GZ_BIN=/usr/bin/gz
unset GZ_CONFIG_PATH
GZ_SHIM_DIR="$RUN_DIR/bin"
mkdir -p "$GZ_SHIM_DIR"
ln -sf "$GZ_BIN" "$GZ_SHIM_DIR/gz"
export PATH="$GZ_SHIM_DIR:$PATH"

usage() {
  sed -n '2,30p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
  exit 1
}

# ---- Arguments ----
LEVEL=""
DIR=0
TAKEOFF=0
QGC=1
DISPLAY_WINDOW=true
WIND_ONLY=0
LANDING=0
SEED=""
NODE=1
while [ $# -gt 0 ]; do
  case "$1" in
    --stop) exec "$PROJECT_DIR/scripts/stop_env.sh" ;;
    --dir) DIR="${2:?--dir needs degrees}"; shift ;;
    --takeoff) TAKEOFF=1 ;;
    --no-qgc) QGC=0 ;;
    --no-display) DISPLAY_WINDOW=false ;;
    --landing) LANDING=1 ;;
    --seed) SEED="${2:?--seed needs a number}"; shift ;;
    --no-node) NODE=0 ;;
    --wind) WIND_ONLY=1; LEVEL="${2:?--wind needs a level}"; shift ;;
    -h|--help) usage ;;
    -*) echo "Unknown option: $1"; usage ;;
    *) LEVEL="$1" ;;
  esac
  shift
done
LEVEL="${LEVEL:-medium}"

if [ "$LANDING" = "1" ]; then
  WORLD_FILE="$PROJECT_DIR/worlds/landing_test.sdf"
  WORLD_NAME="landing_test"
  PX4_MODEL="gz_x500_mono_cam_down"
  GZ_MODEL_NAME="x500_mono_cam_down_0"
  BRIDGE_CONFIG="$PROJECT_DIR/config/gz_bridge_landing.yaml"
  TAKEOFF=0  # the lander takes off itself (it uses the same MAVLink port)
  CAMERA_ARGS="imu_roll_axis:=z imu_roll_sign:=-1.0 camera_mount_pitch:=1.5707"
else
  CAMERA_ARGS="imu_roll_axis:=x imu_roll_sign:=1.0"
fi

case "${LEVEL,,}" in
  low|medium|high) ;;
  *)
    if ! [[ "$LEVEL" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
       ! awk -v v="$LEVEL" 'BEGIN{exit !(v>=0 && v<=40)}'; then
      echo "ERROR: '$LEVEL' is invalid. Enter low | medium | high or a number 0-40 (m/s)."
      exit 1
    fi ;;
esac

mkdir -p "$LOG_DIR" "$RUN_DIR"
cd "$PROJECT_DIR"

is_running() { pgrep -f "$1" >/dev/null 2>&1; }

start_wind() {
  pkill -f "inject_wind.py" 2>/dev/null && sleep 0.5
  nohup python3 -u "$PROJECT_DIR/scripts/inject_wind.py" "$LEVEL" --dir "$DIR" \
    --world "$WORLD_NAME" --model "$GZ_MODEL_NAME" ${SEED:+--seed "$SEED"} \
    > "$LOG_DIR/inject_wind.log" 2>&1 &
  echo $! > "$RUN_DIR/wind.pid"; disown
  sleep 1
  if is_running "inject_wind.py"; then
    head -1 "$LOG_DIR/inject_wind.log"
  else
    echo "ERROR: wind injection did not start:"; tail -5 "$LOG_DIR/inject_wind.log"
  fi
}

if [ "$WIND_ONLY" = "1" ]; then
  echo "=== Changing wind (level=$LEVEL, dir=$DIR) ==="
  start_wind
  exit 0
fi

# ---- Only one start at a time ----
# Two overlapping starts (for example after an interrupted terminal) left two
# ros_gz_bridge processes running: every image and IMU message arrived twice.
LOCK_FILE="$RUN_DIR/test_env.lock"
if [ -f "$LOCK_FILE" ]; then
  OTHER_PID="$(cat "$LOCK_FILE" 2>/dev/null)"
  if [ -n "$OTHER_PID" ] && kill -0 "$OTHER_PID" 2>/dev/null \
     && tr '\0' ' ' < "/proc/$OTHER_PID/cmdline" 2>/dev/null | grep -q "test_env.sh"; then
    echo "ERROR: another start is still running (PID $OTHER_PID). Wait for it or run --stop."
    exit 1
  fi
fi
echo $$ > "$LOCK_FILE"
trap 'rm -f "$LOCK_FILE"' EXIT

# ---- Pre-checks ----
[ -x "$PX4_BIN" ] || { echo "ERROR: PX4 not built: $PX4_BIN (cd $PX4_DIR && make px4_sitl)"; exit 1; }
[ -f "$WORLD_FILE" ] || { echo "ERROR: world file missing: $WORLD_FILE"; exit 1; }

# ---- Clean up the previous environment (avoid conflicts) ----
echo "=== 0) Cleaning up the previous environment ==="
"$PROJECT_DIR/scripts/stop_env.sh" > /dev/null 2>&1
sleep 2
# A killed PX4 leaves its server socket behind; the next PX4 then reports
# "PX4 server already running for instance 0" and exits at once.
if ! pgrep -x px4 > /dev/null; then
  rm -f /tmp/px4-sock-* /tmp/px4_lock-*
fi

# ---- 1) Gazebo ----
echo "=== 1) Gazebo (world=$WORLD_NAME) ==="
# Load PX4's model/plugin paths and server.config (ApplyLinkWrench etc.).
set +u
# shellcheck disable=SC1091
. "$PX4_ROOTFS/gz_env.sh"
set -u
# Same server.config with dynamic_pose/info at 250 Hz (default 60 Hz, 50 Hz
# measured): the ablation ground truth (scripts/ablation/record_gt.py) needs
# >= 100 Hz. The copy goes to .run/, the PX4 folder is not changed.
GZ_SERVER_CONFIG="$RUN_DIR/server.config"
sed 's|name="gz::sim::systems::SceneBroadcaster"/>|name="gz::sim::systems::SceneBroadcaster"><dynamic_pose_hertz>250</dynamic_pose_hertz></plugin>|' \
  "$GZ_SIM_SERVER_CONFIG_PATH" > "$GZ_SERVER_CONFIG"
grep -q "<dynamic_pose_hertz>" "$GZ_SERVER_CONFIG" || {
  echo "ERROR: SceneBroadcaster not found in $GZ_SIM_SERVER_CONFIG_PATH"; exit 1; }
export GZ_SIM_SERVER_CONFIG_PATH="$GZ_SERVER_CONFIG"
nohup "$GZ_BIN" sim --verbose=1 -r -s "$WORLD_FILE" > "$LOG_DIR/gazebo.log" 2>&1 &
echo $! > "$RUN_DIR/gz_server.pid"; disown
nohup "$GZ_BIN" sim -g > "$LOG_DIR/gazebo_gui.log" 2>&1 &
echo $! > "$RUN_DIR/gz_gui.pid"; disown

echo -n "Waiting for the world"
ok=0
for _ in $(seq 1 30); do
  sleep 1; echo -n "."
  if "$GZ_BIN" topic -l 2>/dev/null | grep -q "^/world/$WORLD_NAME/clock"; then ok=1; break; fi
done
echo ""
[ "$ok" = "1" ] || { echo "ERROR: Gazebo world did not open. Log: $LOG_DIR/gazebo.log"; tail -15 "$LOG_DIR/gazebo.log"; exit 1; }
echo "Gazebo ready."

# ---- 2) PX4 SITL ----
echo "=== 2) PX4 SITL (model=$PX4_MODEL) ==="
(
  cd "$PX4_ROOTFS" && \
  PX4_SIM_MODEL="$PX4_MODEL" PX4_GZ_WORLD="$WORLD_NAME" \
  nohup "$PX4_BIN" -d > "$LOG_DIR/px4_sitl.log" 2>&1 &
  echo $! > "$RUN_DIR/px4_sitl.pid"
)
echo -n "Waiting for the camera drone"
ok=0
for _ in $(seq 1 40); do
  sleep 1; echo -n "."
  if "$GZ_BIN" topic -l 2>/dev/null | grep -q "/model/$GZ_MODEL_NAME/link/camera_link/sensor/camera/image"; then ok=1; break; fi
done
echo ""
[ "$ok" = "1" ] || { echo "ERROR: drone/camera did not appear. Log: $LOG_DIR/px4_sitl.log"; tail -15 "$LOG_DIR/px4_sitl.log"; exit 1; }
echo "Drone and camera ready."

# ---- 3) ROS2 bridge ----
echo "=== 3) ros_gz_bridge (camera + IMU -> ROS2) ==="
BRIDGE=0
if [ -d /opt/ros/jazzy/share/ros_gz_bridge ]; then
  BRIDGE=1
  (
    set +u
    # shellcheck disable=SC1091
    . /opt/ros/jazzy/setup.bash
    nohup ros2 run ros_gz_bridge parameter_bridge --ros-args \
      -p config_file:="$BRIDGE_CONFIG" > "$LOG_DIR/gz_bridge.log" 2>&1 &
    echo $! > "$RUN_DIR/gz_bridge.pid"
  )
  echo "Started. ROS2 topics: /camera/image_raw, /camera/camera_info, /imu, /clock"
else
  echo "WARNING: ros_gz_bridge is not installed. Bridge skipped."
  echo "  To install: sudo apt install ros-jazzy-ros-gz-bridge"
fi

# ---- 4) QGroundControl ----
echo "=== 4) QGroundControl ==="
if [ "$QGC" = "0" ]; then
  echo "Skipped (--no-qgc)."
elif [ -x "$QGC_APPIMAGE" ]; then
  nohup "$QGC_APPIMAGE" > "$LOG_DIR/qgc.log" 2>&1 &
  echo $! > "$RUN_DIR/qgc.pid"; disown
  echo "Started."
else
  echo "Not found: $QGC_APPIMAGE"
fi

# ---- 5) Turbulence ----
echo "=== 5) Turbulence (level=$LEVEL, dir=$DIR deg) ==="
start_wind

# ---- 6) Optional automatic takeoff ----
if [ "$TAKEOFF" = "1" ]; then
  echo "=== 6) Automatic arm + takeoff ==="
  GCS_ARG=""
  [ "$QGC" = "0" ] && GCS_ARG="--no-gcs"
  nohup python3 -u "$PROJECT_DIR/scripts/takeoff.py" --altitude 5 $GCS_ARG \
    > "$LOG_DIR/takeoff.log" 2>&1 &
  echo $! > "$RUN_DIR/takeoff.pid"; disown
  echo -n "Waiting for takeoff"
  for _ in $(seq 1 90); do
    sleep 1; echo -n "."
    grep -q "Takeoff started\|ERROR" "$LOG_DIR/takeoff.log" 2>/dev/null && break
  done
  echo ""
  tail -2 "$LOG_DIR/takeoff.log"
fi

# ---- 7) Stabilization node (+ the red square lander with --landing) ----
NODE_INSTALL="$PROJECT_DIR/ros2_ws/install/setup.bash"
YOLO_PY="$PROJECT_DIR/.venv-yolo/bin/python"
WEIGHTS="$PROJECT_DIR/landing/weights/red_square.pt"
echo "=== 7) Stabilization node ==="
if [ "$NODE" = "0" ]; then
  echo "Skipped (--no-node)."
elif [ "$BRIDGE" = "0" ]; then
  echo "Skipped: no ros_gz_bridge, so the node gets no camera/IMU data."
  echo "  To install: sudo apt install ros-jazzy-ros-gz-bridge"
else
  if [ ! -f "$NODE_INSTALL" ]; then
    echo "Workspace is not built, building first..."
    (set +u; . /opt/ros/jazzy/setup.bash; cd "$PROJECT_DIR/ros2_ws" && colcon build --symlink-install) \
      > "$LOG_DIR/colcon_build.log" 2>&1 || { echo "ERROR: build failed. Log: $LOG_DIR/colcon_build.log"; exit 1; }
  fi
  (
    set +u
    # shellcheck disable=SC1090,SC1091
    . /opt/ros/jazzy/setup.bash && . "$NODE_INSTALL"
    # shellcheck disable=SC2086
    nohup ros2 launch turbulence_stabilization sitl_test.launch.py display:="$DISPLAY_WINDOW" \
      $CAMERA_ARGS > "$LOG_DIR/stabilization_node.log" 2>&1 &
    echo $! > "$RUN_DIR/stabilization_node.pid"
  )
  sleep 3
  if is_running "turbulence_stabilization_node"; then
    echo "Started. Output topic: /turbulence_stabilization_node/stabilized"
    [ "$DISPLAY_WINDOW" = "true" ] && echo "Window: 'Turbulence stabilization' (raw | stabilized)."
  else
    echo "ERROR: node did not start:"; tail -5 "$LOG_DIR/stabilization_node.log"
  fi

  if [ "$LANDING" = "1" ]; then
    echo "=== 8) Red square lander (YOLO) ==="
    if [ ! -x "$YOLO_PY" ] || [ ! -f "$WEIGHTS" ]; then
      echo "ERROR: YOLO venv or weights missing. See README (Red square landing)."
    else
      LANDER_ARGS=""
      [ "$DISPLAY_WINDOW" = "false" ] && LANDER_ARGS="--no-display"
      (
        set +u
        # shellcheck disable=SC1091
        . /opt/ros/jazzy/setup.bash
        nohup "$YOLO_PY" -u "$PROJECT_DIR/landing/red_square_lander.py" $LANDER_ARGS \
          > "$LOG_DIR/lander.log" 2>&1 &
        echo $! > "$RUN_DIR/lander.pid"
      )
      echo "Started. Log: $LOG_DIR/lander.log, telemetry: $LOG_DIR/landing.csv"
      [ "$DISPLAY_WINDOW" = "true" ] && echo "Window: 'Red square landing' (YOLO boxes, phase, altitude)."
    fi
  fi
fi

echo ""
echo "Ready. Arm + take off (QGC or --takeoff). The sway is visible in the air."
echo "Camera image: Gazebo GUI > top-right menu > 'Image Display' plugin."
echo "Change wind:  ./scripts/test_env.sh --wind <low|medium|high|number>"
echo "Stop:         ./scripts/test_env.sh --stop"
echo "Logs:         $LOG_DIR/"

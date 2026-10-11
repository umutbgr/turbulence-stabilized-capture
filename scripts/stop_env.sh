#!/usr/bin/env bash
# Stops the processes started by start_env.sh / test_env.sh (PX4 SITL+Gazebo,
# QGroundControl, wind injection, stabilization node, lander) using the PID files under .run/.
#
# Note: PX4 SITL + Gazebo starts a process tree (make -> cmake -> px4 ->
# gz sim). Killing only the first PID may not be enough, so pkill also
# targets the related binary/command patterns of the whole tree.
set -uo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUN_DIR="$PROJECT_DIR/.run"

stop_by_pidfile() {
  local name="$1" pid_file="$2"
  if [ -f "$pid_file" ]; then
    local pid
    pid="$(cat "$pid_file" 2>/dev/null)"
    if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null
      echo "$name stopped (PID $pid)."
    fi
    rm -f "$pid_file"
  fi
}

echo "=== Stopping stabilization node ==="
stop_by_pidfile "stabilization node" "$RUN_DIR/stabilization_node.pid"
pkill -f "turbulence_stabilization_node" 2>/dev/null && echo "(remaining processes cleaned up)"

echo ""
echo "=== Stopping red square lander ==="
stop_by_pidfile "red_square_lander.py" "$RUN_DIR/lander.pid"
pkill -f "landing/red_square_lander.py" 2>/dev/null && echo "(remaining processes cleaned up)"
# rclpy may ignore SIGTERM; a stuck lander would keep the MAVLink port.
sleep 1; pkill -9 -f "landing/red_square_lander.py" 2>/dev/null

echo ""
echo "=== Stopping takeoff helper ==="
stop_by_pidfile "takeoff.py" "$RUN_DIR/takeoff.pid"

echo ""
echo "=== Stopping ROS2 bridge ==="
stop_by_pidfile "ros_gz_bridge" "$RUN_DIR/gz_bridge.pid"
pkill -f "ros_gz_bridge/parameter_bridge" 2>/dev/null && echo "(remaining processes cleaned up)"

echo ""
echo "=== Stopping wind injection ==="
stop_by_pidfile "inject_wind.py" "$RUN_DIR/wind.pid"
pkill -f "inject_wind.py" 2>/dev/null && echo "(remaining processes cleaned up)"

echo ""
echo "=== Stopping QGroundControl ==="
stop_by_pidfile "QGroundControl" "$RUN_DIR/qgc.pid"
pkill -f "QGroundControl-x86_64.AppImage" 2>/dev/null
pkill -f "/usr/bin/QGroundControl" 2>/dev/null && echo "(remaining processes cleaned up)"

echo ""
echo "=== Stopping PX4 SITL + Gazebo ==="
stop_by_pidfile "PX4 SITL" "$RUN_DIR/px4_sitl.pid"
# run_sitl_gazebo.sh starts a process tree (make/cmake/px4/gz sim);
# one PID is not enough, so target all related processes.
pkill -f "px4_sitl_default/bin/px4" 2>/dev/null
pkill -f "gz sim --verbose=1 -r -s" 2>/dev/null
pkill -f "gz sim -g" 2>/dev/null
rm -f "$RUN_DIR/gz_server.pid" "$RUN_DIR/gz_gui.pid"
echo "(all related PX4/Gazebo processes targeted)"

echo ""
echo "Stopped. To start again: ./scripts/test_env.sh <low|medium|high|number>"

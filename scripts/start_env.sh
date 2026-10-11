#!/usr/bin/env bash
# Starts the full observation environment with one command:
#   1) PX4 SITL + Gazebo (windy world, default: windy)
#   2) QGroundControl (if installed; otherwise skipped with a message)
#   3) Wind injection (scripts/inject_wind.py, continuously in the background)
#
# Each component is idempotent: if it already runs, it is not restarted,
# only reported. PIDs are written under .run/; to stop:
#   ./scripts/stop_env.sh
#
# Usage:
#   ./scripts/start_env.sh [low|medium|high] [world]
#   Defaults for LEVEL and WORLD: medium / windy
set -uo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG_DIR="$PROJECT_DIR/logs"
RUN_DIR="$PROJECT_DIR/.run"
mkdir -p "$LOG_DIR" "$RUN_DIR"
cd "$PROJECT_DIR"

LEVEL="${1:-medium}"
WORLD="${2:-windy}"
QGC_APPIMAGE="$HOME/Applications/QGroundControl-x86_64.AppImage"

is_running() {
  # The process is found with a pgrep pattern even if this script did not
  # start it (e.g. a previous session started by hand) - the PID file only
  # remembers what we started, it is not required.
  local pattern="$1"
  pgrep -f "$pattern" >/dev/null 2>&1
}

echo "=== 1) PX4 SITL + Gazebo (world=$WORLD) ==="
if is_running "gz sim --verbose=1 -r -s"; then
  echo "Already running (PID $(pgrep -f "gz sim --verbose=1 -r -s" | head -1))."
else
  # Gazebo may have crashed/closed in a previous session and left an orphan
  # px4 process holding the "instance 0" lock (see LOG.md) - then a new
  # "make px4_sitl" attempt SILENTLY fails with "PX4 server already running
  # for instance 0" and Gazebo never opens. Clean up this orphan first.
  if is_running "px4_sitl_default/bin/px4"; then
    echo "Found an orphan PX4 process (without Gazebo) - cleaning up..."
    pkill -f "px4_sitl_default/bin/px4" 2>/dev/null
    sleep 2
  fi

  WORLD="$WORLD" nohup "$PROJECT_DIR/scripts/run_sitl_gazebo.sh" \
    > "$LOG_DIR/px4_sitl_gazebo.log" 2>&1 &
  echo $! > "$RUN_DIR/px4_sitl.pid"
  disown
  echo "Starting (PID $!), log: $LOG_DIR/px4_sitl_gazebo.log"
  echo -n "Waiting for Gazebo"
  ok=0
  for _ in $(seq 1 30); do
    sleep 1
    echo -n "."
    if is_running "gz sim --verbose=1 -r -s"; then
      ok=1
      break
    fi
  done
  echo ""
  if [ "$ok" = "1" ]; then
    echo "Gazebo is up (PID $(pgrep -f "gz sim --verbose=1 -r -s" | head -1))."
  else
    echo "ERROR: Gazebo did not open in 30 seconds. See the log:"
    echo "  tail -40 $LOG_DIR/px4_sitl_gazebo.log"
    tail -15 "$LOG_DIR/px4_sitl_gazebo.log" | grep -av "pxh>"
  fi
fi

echo ""
echo "=== 2) QGroundControl ==="
if is_running "QGroundControl-x86_64.AppImage"; then
  echo "Already running (PID $(pgrep -f "QGroundControl-x86_64.AppImage" | head -1))."
elif [ -x "$QGC_APPIMAGE" ]; then
  nohup "$QGC_APPIMAGE" > "$LOG_DIR/qgc.log" 2>&1 &
  echo $! > "$RUN_DIR/qgc.pid"
  disown
  echo "Started (PID $!), log: $LOG_DIR/qgc.log"
else
  echo "Not found: $QGC_APPIMAGE"
  echo "To install: download the Linux AppImage from https://qgroundcontrol.com"
fi

echo ""
echo "=== 3) Wind injection (level=$LEVEL) ==="
if is_running "inject_wind.py"; then
  echo "Already running (PID $(pgrep -f "inject_wind.py" | head -1))."
  echo "To change the level, run ./scripts/stop_env.sh first."
else
  nohup python3 -u scripts/inject_wind.py "$LEVEL" --world "$WORLD" \
    > "$LOG_DIR/inject_wind.log" 2>&1 &
  echo $! > "$RUN_DIR/wind.pid"
  disown
  echo "Started (PID $!), log: $LOG_DIR/inject_wind.log"
fi

echo ""
echo "All ready. Arm and take off from QGroundControl to observe the sway."
echo "To stop: ./scripts/stop_env.sh"

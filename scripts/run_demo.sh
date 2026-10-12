#!/usr/bin/env bash
# Without a PX4/Gazebo/ROS2 bridge, generates synthetic wind sway with the
# real stabilization code and makes the result observable.
#
# Usage:
#   ./scripts/run_demo.sh [low|medium|high] [textured|sparse]
#
# Output: ../demo_output/comparison.mp4 (playable video, raw vs both
# stabilization methods, side by side) and metrics.csv (per-frame numeric data).
set -euo pipefail

SEVERITY="${1:-medium}"
SCENE="${2:-textured}"
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$PROJECT_DIR/ros2_ws"
OUTPUT_DIR="$PROJECT_DIR/demo_output"
DEMO_BIN="$WS_DIR/install/turbulence_stabilization/lib/turbulence_stabilization/stabilization_demo"

if [ ! -x "$DEMO_BIN" ]; then
  echo "Demo is not built, building first..."
  source /opt/ros/jazzy/setup.bash
  (cd "$WS_DIR" && colcon build --symlink-install --packages-select turbulence_stabilization)
fi

mkdir -p "$OUTPUT_DIR"
"$DEMO_BIN" "$SEVERITY" "$OUTPUT_DIR" "$SCENE"

if command -v ffmpeg >/dev/null 2>&1; then
  ffmpeg -y -loglevel error -i "$OUTPUT_DIR/comparison.avi" \
    -c:v libx264 -crf 23 -pix_fmt yuv420p "$OUTPUT_DIR/comparison.mp4"
  echo "Playable video: $OUTPUT_DIR/comparison.mp4"
else
  echo "ffmpeg not found; video stays as $OUTPUT_DIR/comparison.avi (MJPG, playable)."
fi

echo "Metrics: $OUTPUT_DIR/metrics.csv"

#!/usr/bin/env bash
# Records ONE flight of the ablation study (docs/ablation_plan.md, section 4)
# and exports it to CSV for ablation_replay.
#
#   ./scripts/ablation/record_run.sh WIND SEED OUT_ROOT [--images] [--duration S]
#
#   WIND      low | medium | high | m/s (0 = no wind), as test_env.sh
#   SEED      turbulence seed (inject_wind.py --seed)
#   OUT_ROOT  e.g. ~/ablation; the run goes to OUT_ROOT/w<WIND>_s<SEED>/
#   --images  also record /camera/image_raw (for M5, roll_fusion, video)
#
# Steps: test_env.sh (no QGC, no node, takeoff to 5 m) -> ground-truth pose
# bridge -> wait SETTLE_S -> ros2 bag record for DURATION_S (wall clock) ->
# stop everything -> export_bag.py -> meta.txt.
# Runs everything itself: do not use while another SITL session is open.
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SETTLE_S="${SETTLE_S:-20}"   # takeoff to 5 m + let the wind settle
DURATION_S=75                # 60 s evaluated + warm-up trimmed in the analysis

usage() { sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 1; }
[ $# -ge 3 ] || usage
WIND="$1"; SEED="$2"; OUT_ROOT="$3"; shift 3
IMAGES=0
while [ $# -gt 0 ]; do
  case "$1" in
    --images) IMAGES=1 ;;
    --duration) DURATION_S="${2:?--duration needs seconds}"; shift ;;
    *) echo "Unknown option: $1"; usage ;;
  esac
  shift
done

RUN="$OUT_ROOT/w${WIND}_s${SEED}"
if [ -e "$RUN/bag" ]; then
  echo "SKIP: $RUN/bag exists (delete it to record again)."
  exit 0
fi
mkdir -p "$RUN"

cleanup() { "$PROJECT_DIR/scripts/test_env.sh" --stop > "$RUN/stop.log" 2>&1 || true; }
trap cleanup EXIT

echo "=== $RUN: wind $WIND, seed $SEED, images $IMAGES ==="
"$PROJECT_DIR/scripts/test_env.sh" "$WIND" --seed "$SEED" --takeoff --no-qgc --no-node \
  --no-display > "$RUN/test_env.log" 2>&1
grep -q "Takeoff started" "$PROJECT_DIR/logs/takeoff.log" || {
  echo "ERROR: takeoff did not start, see $RUN/test_env.log"; exit 1; }
# A run without wind would look like a valid (calm) flight in the results.
pgrep -f "[i]nject_wind.py" > /dev/null && \
  grep -q "Injecting turbulence" "$PROJECT_DIR/logs/inject_wind.log" || {
  echo "ERROR: wind injection is not running, see $PROJECT_DIR/logs/inject_wind.log"; exit 1; }

set +u
# shellcheck disable=SC1091
. /opt/ros/jazzy/setup.bash
set -u
export GZ_IP=127.0.0.1
unset GZ_CONFIG_PATH
ros2 run ros_gz_bridge parameter_bridge --ros-args \
  -p config_file:="$PROJECT_DIR/config/gz_bridge_ground_truth.yaml" > "$RUN/gt_bridge.log" 2>&1 &

echo "Waiting ${SETTLE_S}s (climb + wind settle)..."
sleep "$SETTLE_S"

TOPICS=(/imu /camera/camera_info /gt/pose /clock)
[ "$IMAGES" = "1" ] && TOPICS+=(/camera/image_raw)
echo "Recording ${DURATION_S}s: ${TOPICS[*]}"
timeout -s INT "$DURATION_S" ros2 bag record -s mcap --storage-preset-profile zstd_fast \
  -o "$RUN/bag" "${TOPICS[@]}" > "$RUN/record.log" 2>&1 || true
[ -d "$RUN/bag" ] || { echo "ERROR: no bag written, see $RUN/record.log"; exit 1; }

cleanup
trap - EXIT

/usr/bin/python3 "$PROJECT_DIR/scripts/ablation/export_bag.py" "$RUN/bag" "$RUN/csv"
{
  echo "wind=$WIND"
  echo "seed=$SEED"
  echo "images=$IMAGES"
  echo "duration_s=$DURATION_S"
  echo "settle_s=$SETTLE_S"
  echo "date=$(date -Iseconds)"
  echo "commit=$(git -C "$PROJECT_DIR" rev-parse --short HEAD)$(git -C "$PROJECT_DIR" diff --quiet || echo '-dirty')"
} > "$RUN/meta.txt"
du -sh "$RUN/bag"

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
# Steps: test_env.sh (no QGC, no node, takeoff to 5 m) -> wait SETTLE_S ->
# ros2 bag record + record_gt.py for DURATION_S (wall clock) ->
# stop everything -> export_bag.py (exit 3 and move the run to
# OUT_ROOT/rejected/ if the drone flipped or Gazebo stopped) -> meta.txt.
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

echo "Waiting ${SETTLE_S}s (climb + wind settle)..."
sleep "$SETTLE_S"

TOPICS=(/imu /camera/camera_info /clock)
[ "$IMAGES" = "1" ] && TOPICS+=(/camera/image_raw)
echo "Recording ${DURATION_S}s: ${TOPICS[*]} + ground truth (gz)"
# Ground truth straight from gz-transport (record_gt.py), not through the bag.
timeout -s INT "$DURATION_S" /usr/bin/python3 "$PROJECT_DIR/scripts/ablation/record_gt.py" \
  "$RUN/gt_raw.csv" > "$RUN/gt.log" 2>&1 &
GT_PID=$!
timeout -s INT "$DURATION_S" ros2 bag record -s mcap --storage-preset-profile zstd_fast \
  -o "$RUN/bag" "${TOPICS[@]}" > "$RUN/record.log" 2>&1 || true
wait "$GT_PID" || true
[ -d "$RUN/bag" ] || { echo "ERROR: no bag written, see $RUN/record.log"; exit 1; }

cleanup
trap - EXIT

# Reject a flight in which the drone flipped or Gazebo stopped (high wind,
# LOG.md 2026-11-28): frames must span 90% of the recording, tilt <= 60 deg.
rc=0
/usr/bin/python3 "$PROJECT_DIR/scripts/ablation/export_bag.py" "$RUN/bag" "$RUN/csv" \
  --gt "$RUN/gt_raw.csv" --min-span "$((DURATION_S * 9 / 10))" --max-tilt 60 || rc=$?
if [ "$rc" = "3" ]; then
  mkdir -p "$OUT_ROOT/rejected"
  mv "$RUN" "$OUT_ROOT/rejected/$(basename "$RUN")_$(date +%Y%m%d_%H%M%S)"
  echo "REJECTED: moved to $OUT_ROOT/rejected/"
  exit 3
fi
[ "$rc" = "0" ] || exit "$rc"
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

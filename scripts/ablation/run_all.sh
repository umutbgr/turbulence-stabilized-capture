#!/usr/bin/env bash
# The whole ablation study (docs/ablation_plan.md): record the grid, replay
# every configuration, analyze.
#
#   ./scripts/ablation/run_all.sh record  OUT_ROOT   # 4 winds x 10 seeds (~2-3 min each, ~2 h)
#   ./scripts/ablation/run_all.sh replay  OUT_ROOT   # all configs on all runs
#   ./scripts/ablation/run_all.sh analyze OUT_ROOT   # tables + plots
#   ./scripts/ablation/run_all.sh synthetic OUT_ROOT # calibrated synthetic runs
#                                       (no SITL; then replay + analyze as usual)
#
# Env: WINDS (default "0 low medium high"), SEEDS (default "1..10"),
# IMAGE_SEEDS (default "1 2 3": these runs also record images).
# Recording stops after an image run whose bag is larger than
# MAX_IMAGE_BAG_MB (default 8000), so a high camera resolution does not fill
# the disk. Finished runs are skipped on the next call. A flight in which
# the drone flipped or Gazebo stopped is rejected and recorded again (3 tries).
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
HERE="$PROJECT_DIR/scripts/ablation"
WINDS="${WINDS:-0 low medium high}"
SEEDS="${SEEDS:-$(seq -s ' ' 1 10)}"
IMAGE_SEEDS="${IMAGE_SEEDS:-1 2 3}"
MAX_IMAGE_BAG_MB="${MAX_IMAGE_BAG_MB:-8000}"
REPLAY="$PROJECT_DIR/ros2_ws/install/turbulence_stabilization/lib/turbulence_stabilization/ablation_replay"

[ $# -eq 2 ] || { sed -n '2,15p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }
STEP="$1"; OUT_ROOT="$2"
mkdir -p "$OUT_ROOT"

case "$STEP" in
  record)
    for wind in $WINDS; do
      for seed in $SEEDS; do
        img=""
        [[ " $IMAGE_SEEDS " == *" $seed "* ]] && img="--images"
        # A rejected flight (exit 3: flipped / Gazebo stopped) is recorded again.
        for try in 1 2 3; do
          rc=0
          "$HERE/record_run.sh" "$wind" "$seed" "$OUT_ROOT" $img || rc=$?
          [ "$rc" = "3" ] || break
          echo "RETRY $try/3: w${wind}_s${seed} rejected"
        done
        if [ "$rc" = "3" ]; then
          echo "GIVE UP: w${wind}_s${seed} rejected 3 times, see $OUT_ROOT/rejected/"
          continue
        fi
        [ "$rc" = "0" ] || exit "$rc"
        if [ -n "$img" ]; then
          mb=$(du -sm "$OUT_ROOT/w${wind}_s${seed}/bag" | cut -f1)
          if [ "$mb" -gt "$MAX_IMAGE_BAG_MB" ]; then
            echo "STOP: image bag is ${mb} MB (> MAX_IMAGE_BAG_MB=$MAX_IMAGE_BAG_MB)."
            echo "  Lower the camera resolution or raise the limit, then run again"
            echo "  (finished runs are skipped)."
            exit 1
          fi
        fi
      done
    done ;;
  replay)
    [ -x "$REPLAY" ] || { echo "ERROR: build first (colcon build): $REPLAY"; exit 1; }
    python3 "$HERE/make_configs.py" main > "$OUT_ROOT/configs_main.csv"
    python3 "$HERE/make_configs.py" all > "$OUT_ROOT/configs_all.csv"
    for run in "$OUT_ROOT"/w*_s*/; do
      run="${run%/}"
      [ -f "$run/csv/imu.csv" ] || { echo "skip $run (no csv)"; continue; }
      # Sweeps and robustness only at medium wind (plan, section 5).
      configs="$OUT_ROOT/configs_main.csv"
      [[ "$(basename "$run")" == wmedium_* ]] && configs="$OUT_ROOT/configs_all.csv"
      "$REPLAY" "$run/csv" "$configs" "$run/replay"
    done ;;
  analyze)
    python3 "$HERE/analyze_ablation.py" "$OUT_ROOT" ;;
  synthetic)
    # Presets of sim_flight.py; the runs only check the code and compare
    # ideas, they are not results.
    for spec in "low:1.0 1.5 1.2:0.073 0.059 0.208:1.5"                 "medium:1.7 3.4 1.7:0.139 0.142 0.289:4"                 "high:7.5 8.9 9.5:0.40 0.40 0.60:7"; do
      IFS=: read -r name std step lean <<< "$spec"
      for seed in $SEEDS; do
        # shellcheck disable=SC2086
        python3 "$HERE/sim_flight.py" "$OUT_ROOT/w${name}_s${seed}/csv"           --std $std --step $step --lean "$lean" --seed "$seed"
      done
    done ;;
  *) echo "Unknown step: $STEP"; exit 1 ;;
esac

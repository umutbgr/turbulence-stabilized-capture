#!/usr/bin/env bash
# Starts PX4 SITL in a Gazebo Harmonic world with wind enabled.
#
# The PX4_GZ_WORLD mechanism is confirmed in PX4's own documentation
# (docs/en/sim_gazebo_gz/index.md, "Specify World"): PX4 looks for these
# worlds under $PX4_DIR/Tools/simulation/gz/worlds/<name>.sdf.
#
# The wind_low.sdf / wind_medium.sdf / wind_high.sdf files under this
# project's ../worlds/ are based on PX4's own windy.sdf but with different
# wind speeds (~3 / ~8.5 / ~15.8 m/s). For PX4 to find them, FIRST create a
# symbolic link as below (manual, one time) - this script does not add
# files to the PX4-Autopilot checkout automatically:
#
#   ln -s "$(pwd)/../worlds/wind_low.sdf" \
#     "$PX4_DIR/Tools/simulation/gz/worlds/wind_low.sdf"
#   (same for wind_medium.sdf and wind_high.sdf)
#
# After setup:
#   WORLD=wind_medium ./run_sitl_gazebo.sh
set -euo pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
WORLD="${WORLD:-windy}"  # without setup, use PX4's built-in 'windy' world

if [ ! -d "$PX4_DIR" ]; then
  echo "PX4-Autopilot not found: $PX4_DIR (set it with the PX4_DIR env variable)" >&2
  exit 1
fi

cd "$PX4_DIR"

export PX4_SIM_MODEL="${PX4_SIM_MODEL:-gz_x500}"
export PX4_GZ_WORLD="$WORLD"

echo "Starting PX4 SITL + Gazebo (model=$PX4_SIM_MODEL, world=$PX4_GZ_WORLD)..."
make px4_sitl "$PX4_SIM_MODEL"

# NOTE: the camera/IMU bridge to ROS2 is in scripts/test_env.sh
# (config/gz_bridge.yaml).

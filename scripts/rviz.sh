#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
rviz2 -d "$HRI_DIR/sim/hri.rviz" --ros-args -p use_sim_time:=${USE_SIM_TIME:-true}

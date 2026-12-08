#!/usr/bin/env bash
# Perception & HRI trên sim: người trong Gazebo theo kịch bản, LiDAR detector, tracker, yielding, ArUco, Web App.
#   ./scripts/03_perception.sh [kịch bản] [tham số launch khác...]
#   Kịch bản: caller_only crossing wide_corridor wide_headon narrow_corridor blocker long_blocker direction_change near_package full_demo
source "$(dirname "$0")/env.sh"
SC="${1:-full_demo}"; shift || true
ros2 launch hri_perception perception_sim.launch.py scenario:="$SC" "$@"

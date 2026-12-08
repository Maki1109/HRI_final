#!/usr/bin/env bash
# PER.01 – người giả lập không cần Gazebo:  ./scripts/mock.sh [kịch bản] [tham số launch...]
source "$(dirname "$0")/env.sh"
SC="${1:-crossing}"; shift || true
ros2 launch hri_perception mock.launch.py scenario:="$SC" "$@"

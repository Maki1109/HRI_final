#!/usr/bin/env bash
# PER.09 – cử chỉ tay bằng webcam laptop (cần setup_extras.sh --gesture).  ./scripts/gesture.sh [device]
# Robot thật: ROBOT=1 ./scripts/gesture.sh 0   (dùng robot_env.sh: Domain 0 + Discovery Server)
if [ "${ROBOT:-0}" = "1" ]; then source "$(dirname "$0")/robot_env.sh" ${ROBOT_IP:-}; else source "$(dirname "$0")/env.sh"; fi
ros2 run hri_perception gesture_command --ros-args -p source:=webcam -p device:="${1:-0}"

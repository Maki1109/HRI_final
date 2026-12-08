#!/usr/bin/env bash
# PER.08 – lệnh giọng nói.  ./scripts/voice.sh        gõ lệnh trong terminal (không cần micro)
#                           ./scripts/voice.sh vosk [device]   micro + Vosk tiếng Việt (cần setup_extras.sh --voice)
# Robot thật: ROBOT=1 ./scripts/voice.sh vosk   (dùng robot_env.sh: Domain 0 + Discovery Server)
if [ "${ROBOT:-0}" = "1" ]; then source "$(dirname "$0")/robot_env.sh" ${ROBOT_IP:-}; else source "$(dirname "$0")/env.sh"; fi
ros2 run hri_perception voice_command --ros-args -p backend:="${1:-text}" -p device:="${2:--1}"

#!/usr/bin/env bash
# Build workspace ROS 2 của dự án (hri_msgs + hri_perception).
#   ./scripts/build.sh            build tất cả
#   ./scripts/build.sh --clean    xoá build/install/log rồi build lại
set -e
source "$(dirname "$0")/env.sh"
cd "$HRI_DIR/ros2_ws"
[ "$1" = "--clean" ] && rm -rf build install log
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
echo "Xong. Mở terminal mới hoặc: source scripts/env.sh"

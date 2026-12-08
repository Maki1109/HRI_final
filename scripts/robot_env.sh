# Môi trường cho TurtleBot 4 THẬT (source, không chạy trực tiếp):
#   source scripts/robot_env.sh [IP_WiFi_robot]
# - Dùng cấu hình kết nối của turtlebot4_kit (Domain 0, Fast DDS Discovery Server trên robot, cổng 11811)
# - KHÔNG source env sim (env sim đặt ROS_DOMAIN_ID=42 cho Gazebo -> sẽ không thấy robot)
HRI_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; export HRI_DIR
KIT="${TB4_KIT_DIR:-$HRI_DIR/../turtlebot4_kit}"
[ -f "$KIT/scripts/env.sh" ] || { echo "Không thấy $KIT/scripts/env.sh (đặt TB4_KIT_DIR=...)"; return 1; }
if [ -n "$CONDA_PREFIX" ] && command -v conda >/dev/null 2>&1; then conda deactivate 2>/dev/null || true; fi
PATH="$(echo "$PATH" | tr ':' '\n' | grep -v -i -E 'anaconda|miniconda|conda/' | paste -sd: -)"; export PATH
export PYTHONNOUSERSITE=1
unset IGN_PARTITION FASTRTPS_DEFAULT_PROFILES_FILE
source "$KIT/scripts/env.sh" "$@"
[ -d "$HRI_DIR/.pydeps" ] && export PYTHONPATH="$HRI_DIR/.pydeps:$PYTHONPATH"
source "$HRI_DIR/ros2_ws/install/setup.bash"
export MAP_DIR="$HRI_DIR/maps"

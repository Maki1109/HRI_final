# Môi trường chung cho dự án HRI final (source, không chạy trực tiếp):
#   source scripts/env.sh
# - Dùng lại env của workspace mô phỏng cha (overlay ogre2, gỡ biến snap, ROS_DOMAIN_ID=42 ...)
# - Gỡ Anaconda khỏi PATH: colcon/rosidl và rclpy phải dùng /usr/bin/python3 (3.10)
# - PYTHONNOUSERSITE=1: ~/.local có numpy 2.x làm hỏng cv2 hệ thống (cần numpy 1.x)
HRI_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export HRI_DIR

if [ -n "$CONDA_PREFIX" ] && command -v conda >/dev/null 2>&1; then conda deactivate 2>/dev/null || true; fi
PATH="$(echo "$PATH" | tr ':' '\n' | grep -v -i -E 'anaconda|miniconda|conda/' | paste -sd: -)"
export PATH
export PYTHONNOUSERSITE=1

export WORLD="${WORLD:-hri_lab}"
source "$HRI_DIR/../scripts/env.sh"
# World hri_lab được sinh vào overlay của workspace cha (cùng chỗ với world room)
[ -f "$WS_DIR/overlay/share/turtlebot4_ignition_bringup/worlds/hri_lab.sdf" ] || \
  /usr/bin/python3 "$HRI_DIR/sim/make_hri_lab.py" >&2

export MAP_DIR="$HRI_DIR/maps"
export MAP_NAME="${HRI_MAP_NAME:-hri_lab}"   # env cha đã đặt MAP_NAME=map -> ghi đè

# Thư viện Python bổ sung (mediapipe, vosk, ...) do scripts/setup_extras.sh cài
[ -d "$HRI_DIR/.pydeps" ] && export PYTHONPATH="$HRI_DIR/.pydeps:$PYTHONPATH"

[ -f "$HRI_DIR/ros2_ws/install/setup.bash" ] && source "$HRI_DIR/ros2_ws/install/setup.bash"
PY=/usr/bin/python3

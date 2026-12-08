#!/usr/bin/env bash
# AMCL + map_server (maps/hri_lab.yaml – bản đồ ground truth sinh từ world) rồi Nav2. Chạy SAU 01_sim.sh.
#   GT_LOC=1 ./scripts/02_nav.sh   -> định vị bằng ground truth Gazebo thay AMCL (chỉ để thí nghiệm)
#   AMCL dùng config/localization_sim.yaml (đổi bằng LOC_PARAMS=/đường/dẫn.yaml)
#   Nav2 dùng nav2.yaml gốc của turtlebot4_navigation (đổi bằng NAV_PARAMS=/đường/dẫn.yaml)
#   GT_BIAS="dx,dy,dyaw_deg" (chỉ với GT_LOC=1): giả lập định vị lệch để thử độ bền
# Script tự chờ AMCL active, đặt initial pose (0,0,0) (robot spawn tại gốc map) và chờ có TF map->base_link
# rồi mới bật Nav2 (đặt pose quá sớm thì AMCL bỏ qua và costmap báo thiếu frame "map").
source "$(dirname "$0")/env.sh"
MAP_FILE="${1:-$MAP_DIR/$MAP_NAME.yaml}"
[ -f "$MAP_FILE" ] || { echo "Không thấy $MAP_FILE (chạy: python3 sim/make_hri_lab.py)"; exit 1; }
if [ "${GT_LOC:-0}" = "1" ]; then
  # Thí nghiệm: định vị bằng ground truth Gazebo (không AMCL) để cô lập sai số định vị
  ros2 launch hri_perception localization_gt.launch.py map:="$MAP_FILE" bias:="${GT_BIAS:-0,0,0}" &
  LOC=$!
  trap 'kill -INT $LOC 2>/dev/null' EXIT
  sleep 5
else
  LOC_PARAMS="${LOC_PARAMS:-$(ros2 pkg prefix hri_perception)/share/hri_perception/config/localization_sim.yaml}"
  ros2 launch turtlebot4_navigation localization.launch.py map:="$MAP_FILE" use_sim_time:=true params:="$LOC_PARAMS" &
  LOC=$!
  trap 'kill -INT $LOC 2>/dev/null' EXIT
  echo "[02_nav] chờ AMCL active..."
  for _ in $(seq 1 60); do
    ros2 lifecycle get /amcl 2>/dev/null | grep -q '^active' && break
    sleep 2
  done
  for _ in 1 2 3; do
    "$WS_DIR/scripts/set_initial_pose.sh" 0 0 0 >/dev/null 2>&1
    sleep 2
    timeout 4 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | grep -q "Translation" && break
  done
fi
echo "[02_nav] localization sẵn sàng – bật Nav2"
NAV_PARAMS="${NAV_PARAMS:-$(ros2 pkg prefix turtlebot4_navigation)/share/turtlebot4_navigation/config/nav2.yaml}"
echo "[02_nav] Nav2 params: $NAV_PARAMS"
ros2 launch turtlebot4_navigation nav2.launch.py use_sim_time:=true params_file:="$NAV_PARAMS"

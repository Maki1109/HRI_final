#!/usr/bin/env bash
# Một lượt thử nghiệm A -> B trên TurtleBot 4 THẬT (chạy trên laptop). Hướng dẫn: docs/Thu_nghiem_robot_that.md
#   ./scripts/06_robot_yield_test.sh <wide|narrow> <proposed|stop|baseline> [số lượt]
#     proposed : phản ứng với /hri/yield_decision, nhường đường có đứng tránh sang bên
#     stop     : phản ứng, nhường đường đứng tại chỗ (wait_aside:=false)
#     baseline : bỏ qua quyết định (chỉ Nav2). NHỚ chạy perception với publish_speed_limit:=false
# Điều kiện: robot đã chạy localization + Nav2 với bản đồ có hành lang; 05_robot_perception.sh đang chạy.
# Toạ độ A/B và lộ trình: scripts/real_experiment.conf. ROBOT_IP=10.11.x.x để chỉ định IP robot.
# USE_FSM=1: robot do behavior_manager (FSM chính thức) điều khiển; driver chỉ gửi lệnh go_to và đo (nhãn fsm_...).
# Kết quả: results/real/summary.csv + results/real/<label>_<giờ>.csv; bag: bags/<label>_<lượt>_<giờ>/
set -u
CASE="${1:-}"; COND="${2:-}"; RUN="${3:-1}"
case "$CASE" in wide|narrow) ;; *) echo "dùng: $0 <wide|narrow> <proposed|stop|baseline> [lượt]"; exit 1 ;; esac
case "$COND" in
  proposed) REACT=true;  ASIDE=true ;;
  stop)     REACT=true;  ASIDE=false ;;
  baseline) REACT=false; ASIDE=false ;;
  *) echo "điều kiện: proposed | stop | baseline"; exit 1 ;;
esac

set +u   # setup.bash của ROS dùng biến chưa đặt (AMENT_TRACE_SETUP_FILES...)
source "$(dirname "$0")/robot_env.sh" ${ROBOT_IP:-} || exit 1
set -u
source "$HRI_DIR/scripts/real_experiment.conf"
[ "$CASE" = wide ] && WP="$WP_WIDE" || WP="$WP_NARROW"

# ROS 2 coi "[0, 0]" là mảng số nguyên -> lỗi kiểu với tham số mảng số thực. Ép về float.
to_floats() { /usr/bin/python3 -c "import sys; print('[' + ', '.join(str(float(v)) for v in sys.argv[1].replace('[','').replace(']','').split(',')) + ']')" "$1"; }
WP_F="$(to_floats "$WP")" || exit 1
START_F="$(to_floats "$START_POSE")" || exit 1

# Kiểm tra nhanh trước khi cho robot chạy
# --no-daemon: daemon ROS cũ (mở trước khi source đúng env) hay trả danh sách thiếu. WiFi chập chờn -> thử 3 lần.
TOPICS=""; ACTIONS=""
for i in 1 2 3; do
  TOPICS="$(timeout 30 ros2 topic list --no-daemon 2>/dev/null)"
  ACTIONS="$(timeout 30 ros2 action list --no-daemon 2>/dev/null)"
  missing=""
  for t in /scan /hri/humans /hri/yield_decision /map; do echo "$TOPICS" | grep -qx "$t" || missing="$missing $t"; done
  echo "$ACTIONS" | grep -qx /navigate_through_poses || missing="$missing /navigate_through_poses"
  [ -z "$missing" ] && break
  echo "   (lần $i) chưa thấy:$missing – thử lại..."
  sleep 3
done
for t in /scan /hri/humans /hri/yield_decision /map; do
  echo "$TOPICS" | grep -qx "$t" || { echo "!! Chưa thấy $t – kiểm tra robot (ping) / localization / 05_robot_perception.sh"; exit 1; }
done
echo "$ACTIONS" | grep -qx /navigate_through_poses || { echo "!! Chưa thấy Nav2 (/navigate_through_poses)"; exit 1; }
if [ "$COND" = baseline ]; then
  v="$(ros2 param get /yield_decision publish_speed_limit 2>/dev/null)"
  echo "$v" | grep -qi true && { echo "!! baseline cần perception chạy với publish_speed_limit:=false (hiện: $v)"; exit 1; }
fi

LABEL="real_${CASE}_${COND}"
[ "${USE_FSM:-0}" = 1 ] && LABEL="fsm_$LABEL"
STAMP="$(date +%Y%m%d_%H%M%S)"
mkdir -p "$HRI_DIR/bags" "$HRI_DIR/results/real"
echo "=== $LABEL – lượt $RUN | A=$START_F | lộ trình=$WP_F"
echo "Robot phải đứng đúng vạch A, đã undock. Người tham gia ở vị trí chờ. Enter để bắt đầu, Ctrl+C để huỷ."
read -r _

ros2 bag record -o "$HRI_DIR/bags/${LABEL}_${RUN}_${STAMP}" \
  /hri/yield_decision /hri/yield_wait_pose /hri/avoid_path /hri/task_status /hri/humans /scan /odom /tf /tf_static /plan /cmd_vel /amcl_pose \
  >/dev/null 2>&1 &
BAG=$!
trap 'kill -INT $BAG 2>/dev/null; wait $BAG 2>/dev/null' EXIT
FSM_P=""
if [ "${USE_FSM:-0}" = 1 ]; then
  ros2 run hri_perception behavior_manager --ros-args -p use_sim_time:=false \
    -p react_to_yield:=$REACT -p wait_aside:=$ASIDE -p auto_undock:=false &
  BM=$!
  trap 'kill -INT $BM 2>/dev/null; kill -INT $BAG 2>/dev/null; wait $BM $BAG 2>/dev/null' EXIT
  FSM_P="-p use_fsm:=true"
fi
sleep 2

ros2 run hri_perception yield_test_driver --ros-args $FSM_P \
  -p use_sim_time:=false -p undock:=false \
  -p "initial_pose:=$START_F" -p "waypoints:=$WP_F" \
  -p react_to_yield:=$REACT -p wait_aside:=$ASIDE \
  -p label:=$LABEL -p timeout:=$(/usr/bin/python3 -c "print(float('$TIMEOUT'))") -p results_dir:="$HRI_DIR/results/real"
echo "=== Xong $LABEL lượt $RUN. Ghi vào phiếu: người có phải né không, có bấm dừng khẩn cấp không, ghi chú."

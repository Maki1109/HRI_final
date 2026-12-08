#!/usr/bin/env bash
# Chạy robot theo lộ trình và phản ứng với /hri/yield_decision (dừng khi YIELD, tự tiếp tục khi CLEAR_TO_RESUME).
#   ./scripts/04_yield_test.sh narrow     lộ trình qua hành lang HẸP tới storage
#   ./scripts/04_yield_test.sh wide       qua hành lang RỘNG
#   ./scripts/04_yield_test.sh narrow baseline   bỏ qua yielding (Standard Nav2) để so sánh
# DRIVER_TIMEOUT (giây mô phỏng, mặc định 180): quá thời gian -> ghi success=False.
# USE_FSM=1: robot do behavior_manager (FSM chính thức, core/fsm.py) điều khiển; driver chỉ gửi lệnh go_to và đo.
#            Nhãn kết quả có tiền tố fsm_ (vd fsm_proposed_narrow).
# Số liệu: results/summary.csv + results/<label>_<thời gian>.csv
source "$(dirname "$0")/env.sh"
case "${1:-narrow}" in
  narrow) WP="[2.4, -3.43, 7.5, -3.43, 8.6, -1.0]" ;;
  wide)   WP="[2.4, 2.675, 7.5, 2.675, 8.6, 1.0]" ;;
  cross)  WP="[2.6, -1.0, 2.6, 1.2]" ;;
  *) echo "lộ trình: narrow | wide | cross"; exit 1 ;;
esac
[ -n "$WP_OVERRIDE" ] && WP="$WP_OVERRIDE"     # lộ trình tuỳ ý: WP_OVERRIDE="[x1, y1, x2, y2, ...]"
REACT=true; LABEL="proposed_${1:-narrow}${LABEL_SUFFIX:-}"
[ "$2" = "baseline" ] && { REACT=false; LABEL="baseline_${1:-narrow}${LABEL_SUFFIX:-}"; }
if [ "${USE_FSM:-0}" = 1 ]; then
  LABEL="fsm_$LABEL"
  ros2 run hri_perception behavior_manager --ros-args -r /clock:=/clock_throttled -p use_sim_time:=true \
    -p react_to_yield:=$REACT -p auto_undock:=false ${FSM_ARGS:-} &
  BM=$!
  trap 'kill -INT $BM 2>/dev/null; wait $BM 2>/dev/null' EXIT
  DRIVER_ARGS="-p use_fsm:=true ${DRIVER_ARGS:-}"
fi
ros2 run hri_perception yield_test_driver --ros-args -r /clock:=/clock_throttled -p use_sim_time:=true -p "waypoints:=$WP" \
  -p react_to_yield:=$REACT -p label:=$LABEL -p timeout:=${DRIVER_TIMEOUT:-180.0} -p results_dir:="$HRI_DIR/results" ${DRIVER_ARGS:-}

#!/usr/bin/env bash
# Chạy thí nghiệm trên sim (headless), mỗi lượt từ đầu tới cuối:
#   sim mới -> định vị ground truth (GT_LOC=1) -> Nav2 (tự thử lại nếu bringup lỗi) -> perception -> driver -> tắt
#   ./scripts/run_experiment.sh narrow_corridor narrow             # proposed
#   ./scripts/run_experiment.sh narrow_corridor narrow baseline    # Standard Nav2 (bỏ qua yielding)
#   RUNS=5 ./scripts/run_experiment.sh wide_corridor wide          # lặp 5 lượt
#   LOC=amcl ./scripts/run_experiment.sh narrow_corridor narrow    # định vị bằng AMCL (mặc định: ground truth)
# Kết quả: results/summary.csv ; log: results/logs/<tag>_<lượt>_*.log
# Chạy trong ROS domain / Gazebo partition RIÊNG (EXP_DOMAIN, mặc định 78) và chỉ tắt tiến trình của chính nó,
# nên không ảnh hưởng ROS/Gazebo khác đang chạy trên máy.
SC=${1:?kịch bản perception}; T=${2:?lộ trình narrow|wide|cross}; B=$3; RUNS=${RUNS:-1}; LOC=${LOC:-gt}
[ "$LOC" = amcl ] && export LABEL_SUFFIX=_amcl
cd "$(dirname "$0")/.."; HRI=$PWD
export ROS_DOMAIN_ID=${EXP_DOMAIN:-78} IGN_PARTITION=hri_exp_${EXP_DOMAIN:-78}
export FASTRTPS_DEFAULT_PROFILES_FILE=$HRI/scripts/fastdds_udp.xml
source scripts/env.sh >/dev/null
L=results/logs; mkdir -p $L

cleanup() {   # chỉ các tiến trình có đúng ROS_DOMAIN_ID và IGN_PARTITION của thí nghiệm này
  local sig=$1 me=$$ p
  for p in $(pgrep -u "$(id -u)"); do
    [ "$p" = "$me" ] && continue
    tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -qx "IGN_PARTITION=$IGN_PARTITION" || continue
    # không tự giết script này và shell cha của nó
    case " $(ps -o pid= -p $me) $PPID " in *" $p "*) continue;; esac
    kill -$sig $p 2>/dev/null
  done
}
stop_exp() { cleanup INT; sleep 6; cleanup KILL; sleep 2; }
trap 'stop_exp; exit 130' INT TERM

for run in $(seq 1 $RUNS); do
  TAG=${SC}_${T}${B:+_$B}${LABEL_SUFFIX:-}_$(date +%H%M%S)
  echo "=== $TAG (lượt $run/$RUNS)"
  stop_exp
  ok=0
  for a in 1 2 3; do
    setsid ./scripts/01_sim.sh --headless > $L/${TAG}_sim.log 2>&1 < /dev/null &
    sleep 50
    timeout 15 ros2 run tf2_ros tf2_echo odom base_link 2>/dev/null | grep -q Translation && { ok=1; break; }
    echo "[exp] sim chưa phát TF odom->base_link -> khởi động lại (lần $a)"; stop_exp
  done
  [ $ok = 1 ] || { echo "[exp] sim lỗi, bỏ lượt này"; continue; }
  for a in 1 2 3; do
    GT_LOC=$([ "$LOC" = amcl ] && echo 0 || echo 1) setsid ./scripts/02_nav.sh > $L/${TAG}_nav.log 2>&1 < /dev/null &
    NAV=$!
    for i in $(seq 1 30); do sleep 3
      grep -q "lifecycle_manager_navigation.*Managed nodes are active" $L/${TAG}_nav.log && break
      grep -q "Aborting bringup" $L/${TAG}_nav.log && break; done
    grep -q "lifecycle_manager_navigation.*Managed nodes are active" $L/${TAG}_nav.log && break
    echo "[exp] Nav2 bringup lỗi -> chạy lại 02_nav.sh (lần $a)"
    kill -INT -- -$NAV 2>/dev/null; sleep 8; kill -KILL -- -$NAV 2>/dev/null; sleep 2
  done
  setsid ./scripts/03_perception.sh $SC > $L/${TAG}_perception.log 2>&1 < /dev/null &
  setsid /usr/bin/python3 scripts/loc_monitor.py $L/${TAG}_loc.log > /dev/null 2>&1 < /dev/null &
  LOCMON=$!
  setsid ros2 topic echo --csv /hri/package hri_msgs/msg/PackageDetection > $L/${TAG}_package.csv 2>/dev/null < /dev/null &
  sleep 15
  timeout 600 ./scripts/04_yield_test.sh $T $B > $L/${TAG}_driver.log 2>&1 < /dev/null
  grep -E "yield_test_driver\]" $L/${TAG}_driver.log | cut -c50-
  grep "tracker_eval\]" $L/${TAG}_perception.log | tail -1 | sed 's/.*tracker_eval\]: /tracker: /'
  kill -TERM $LOCMON 2>/dev/null
  awk '/err=/ {split($0,a,"err="); e=a[2]+0; n++; s+=e; if(e>m)m=e} END {if(n) printf "định vị: %d mẫu, sai số TB %.3f m, max %.3f m\n", n, s/n, m}' $L/${TAG}_loc.log
  # kiện hàng sim: tâm thật (9.2, 0)
  awk -F, 'NF>8 && $3=="map" {n++; dx=$6-9.2; dy=$7; e=sqrt(dx*dx+dy*dy); s+=e; if(e>m)m=e} END {if(n) printf "aruco: %d lần thấy, sai số tới tâm kiện TB %.2f m, max %.2f m\n", n, s/n, m; else print "aruco: không thấy kiện"}' $L/${TAG}_package.csv
done
stop_exp

#!/usr/bin/env bash
# run_cycle.sh <perception_scenario> <test: narrow|wide|cross> [baseline]
S=$(dirname "$0"); L=$S/logs; SC=$1; T=$2; B=$3; TAG=${SC}_${T}${B:+_$B}
$S/kill_test.sh INT >/dev/null 2>&1; sleep 6; $S/kill_test.sh KILL >/dev/null 2>&1; sleep 2
cd /home/maki/Downloads/turtlebot_simulation/hri_final; source scripts/env.sh >/dev/null 2>&1; source $S/testenv.sh
for attempt in 1 2 3; do
  setsid ./scripts/01_sim.sh --headless > $L/sim_$TAG.log 2>&1 < /dev/null &
  sleep 50
  timeout 15 ros2 run tf2_ros tf2_echo odom base_link 2>/dev/null | grep -q Translation && break
  echo "[cycle] sim chưa phát TF odom->base_link -> khởi động lại sim (lần $attempt)"
  $S/kill_test.sh INT >/dev/null 2>&1; sleep 6; $S/kill_test.sh KILL >/dev/null 2>&1; sleep 2
done
for nav_try in 1 2 3; do
  GT_LOC=1 setsid ./scripts/02_nav.sh > $L/nav_$TAG.log 2>&1 < /dev/null &
  for i in $(seq 1 30); do sleep 3; grep -q "lifecycle_manager_navigation.*Managed nodes are active" $L/nav_$TAG.log && break
    grep -q "Aborting bringup" $L/nav_$TAG.log && break; done
  grep -q "lifecycle_manager_navigation.*Managed nodes are active" $L/nav_$TAG.log && break
  echo "[cycle] Nav2 bringup lỗi -> chạy lại toàn bộ 02_nav.sh (lần $nav_try)"
  $S/killpat.sh '02_nav.sh|localization_gt.launch|nav2.launch|gt_localizer|nav2_map_server/map_server|lib/nav2_|lifecycle_manager'; sleep 5
done
setsid ./scripts/03_perception.sh $SC > $L/perc_$TAG.log 2>&1 < /dev/null &
sleep 15
(setsid timeout 400 /usr/bin/python3 $S/fp_log.py $L/fp_$TAG.log > /dev/null 2>&1 < /dev/null &)
timeout 330 ./scripts/04_yield_test.sh $T $B > $L/drv_$TAG.log 2>&1 < /dev/null
echo "== $TAG"; grep -E "gz_human_mover\].*(ERROR|model không|chưa nhận)" $L/perc_$TAG.log | head -2 | cut -c1-160
grep -E "yield_test_driver\]" $L/drv_$TAG.log | cut -c50-330
echo "-- decisions"; grep -E "yield_decision\]|Bắt đầu kịch" $L/perc_$TAG.log | cut -c60-220
grep "tracker_eval\]" $L/perc_$TAG.log | tail -1 | cut -c60-330

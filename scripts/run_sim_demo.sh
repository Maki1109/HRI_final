#!/usr/bin/env bash
# Mở toàn bộ demo sim trong các tab terminal: Gazebo, Nav2, Perception (kịch bản), RViz, rồi chạy lộ trình.
#   ./scripts/run_sim_demo.sh [kịch bản] [lộ trình]     ví dụ: ./scripts/run_sim_demo.sh narrow_corridor narrow
D="$(cd "$(dirname "$0")" && pwd)"
SC="${1:-narrow_corridor}"; RT="${2:-narrow}"
gnome-terminal --window --title="Gazebo" -- bash -c "$D/01_sim.sh; exec bash"
sleep 1
gnome-terminal --tab --title="Nav2" -- bash -c "sleep 25; $D/02_nav.sh; exec bash"
sleep 1
gnome-terminal --tab --title="Perception" -- bash -c "sleep 45; $D/03_perception.sh $SC; exec bash"
sleep 1
gnome-terminal --tab --title="RViz" -- bash -c "sleep 40; $D/rviz.sh; exec bash"
sleep 1
gnome-terminal --tab --title="Yield test" -- bash -c "sleep 60; $D/04_yield_test.sh $RT; exec bash"
echo "Đã mở 5 tab. Web App: http://localhost:8080 (sau ~50 s). Tắt: ./scripts/stop_all.sh"

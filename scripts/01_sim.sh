#!/usr/bin/env bash
# Gazebo + TurtleBot 4 trong world hri_lab (robot spawn trên dock tại gốc map).
#   ./scripts/01_sim.sh             có cửa sổ Gazebo
#   ./scripts/01_sim.sh --headless  chỉ server (nhẹ, dùng cho test tự động)
source "$(dirname "$0")/env.sh"
H=false; [ "$1" = "--headless" ] && H=true
ros2 launch hri_perception sim.launch.py headless:=$H world:="$WORLD" model:="$MODEL"

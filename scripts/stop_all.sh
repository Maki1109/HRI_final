#!/usr/bin/env bash
# Tắt sạch Gazebo + mọi node ROS (kể cả node của dự án và ros_gz_bridge do gz_human_mover mở).
pkill -INT -f "ros2 launch" ; pkill -INT -f "hri_perception" ; sleep 4
pkill -9 -f "ign gazebo"
for p in $(ps -eo pid,args | grep -E "/opt/ros/humble/(lib|bin)/|hri_final/ros2_ws/install" | grep -v grep | awk '{print $1}'); do
  kill -9 "$p" 2>/dev/null
done
ros2 daemon stop > /dev/null 2>&1
echo "Đã tắt. Còn lại: $(ps -eo args | grep -cE '[i]gn gazebo|/opt/ros/[h]umble') tiến trình"

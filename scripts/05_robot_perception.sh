#!/usr/bin/env bash
# Perception + Yielding + ArUco + Web trên TurtleBot 4 THẬT (chạy trên laptop).
# Điều kiện: robot đã chạy localization + Nav2 (turtlebot4_kit/scripts/run_navigation.sh hoặc của Quân),
#            camera OAK-D đang phát ảnh (robot đã rời dock hoặc đã gọi /oakd/start_camera).
#            Mặc định nhận diện người chạy trên LAPTOP (rgb_person_detector); NN trên chip: thêm oakd_nn:=camera.
#   ./scripts/05_robot_perception.sh                    # OAK-D (detect trên laptop) + LiDAR
#   ./scripts/05_robot_perception.sh use_lidar:=false   # chỉ OAK-D
#   ROBOT_IP=10.11.x.x ./scripts/05_robot_perception.sh
source "$(dirname "$0")/robot_env.sh" ${ROBOT_IP:-}
ros2 topic list 2>/dev/null | grep -q "^/scan$" || echo "!! Chưa thấy /scan – kiểm tra kết nối robot (turtlebot4_kit/scripts/check_robot.sh)"
ros2 topic list 2>/dev/null | grep -q "^/oakd/rgb/preview/image_raw" || echo "!! Chưa thấy ảnh OAK-D – gọi: ros2 service call /oakd/start_camera std_srvs/srv/Trigger"
ros2 launch hri_perception perception_robot.launch.py "$@"

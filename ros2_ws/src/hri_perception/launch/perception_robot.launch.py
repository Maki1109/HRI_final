"""Perception & HRI trên TurtleBot 4 THẬT (chạy trên laptop, sau localization + Nav2 của robot):
  khung người 2D + /scan -> oakd_human_detector; LiDAR -> lidar_human_detector; -> human_tracker -> yield_decision;
  aruco_detector; web_dashboard.

Nguồn khung người (oakd_nn):
  laptop (mặc định): camera chỉ phát ảnh thường; rgb_person_detector chạy MobileNet-SSD trên laptop từ ảnh nén.
  camera:            NN chạy trên chip OAK-D (/oakd/nn/detections) – trên robot này dễ gây USB over-current.
Xem docs/Huong_dan.md mục C.1.

    ros2 launch hri_perception perception_robot.launch.py
    ros2 launch hri_perception perception_robot.launch.py oakd_nn:=camera
    ros2 launch hri_perception perception_robot.launch.py use_lidar:=false   # chỉ OAK-D (ít báo nhầm hơn)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    lc = LaunchConfiguration
    share = get_package_share_directory('hri_perception')
    cfg = os.path.join(share, 'config', 'perception.yaml')
    robot = os.path.join(share, 'config', 'robot.yaml')
    topics = PythonExpression(["['/hri/humans/detections_oakd'] + (['/hri/humans/detections_lidar'] if '",
                               lc('use_lidar'), "' == 'true' else [])"])
    return LaunchDescription([
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('publish_speed_limit', default_value='true'),
        DeclareLaunchArgument('oakd_nn', default_value='laptop', description='laptop | camera'),
        Node(package='hri_perception', executable='rgb_person_detector', output='screen', parameters=[cfg, robot],
             condition=LaunchConfigurationEquals('oakd_nn', 'laptop')),
        Node(package='hri_perception', executable='oakd_human_detector', output='screen',
             parameters=[cfg, robot, {'input_topic': '/hri/oakd/detections_2d', 'nn_input_size': [0, 0]}],
             condition=LaunchConfigurationEquals('oakd_nn', 'laptop')),
        Node(package='hri_perception', executable='oakd_human_detector', output='screen', parameters=[cfg, robot],
             condition=LaunchConfigurationNotEquals('oakd_nn', 'laptop')),
        Node(package='hri_perception', executable='lidar_human_detector', output='screen', parameters=[cfg, robot],
             condition=IfCondition(lc('use_lidar'))),
        Node(package='hri_perception', executable='human_tracker', output='screen',
             parameters=[cfg, robot, {'input_topics': topics}]),
        Node(package='hri_perception', executable='yield_decision', output='screen',
             parameters=[cfg, robot, {'publish_speed_limit': lc('publish_speed_limit')}]),
        Node(package='hri_perception', executable='aruco_detector', output='screen', parameters=[cfg, robot]),
        Node(package='hri_perception', executable='web_dashboard', output='screen', parameters=[cfg, robot]),
    ])

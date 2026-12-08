"""Toàn bộ phần Perception & HRI trên sim (chạy SAU sim + localization + Nav2):
  gz_human_mover (người trong Gazebo theo kịch bản) -> lidar_human_detector -> human_tracker -> yield_decision
  + aruco_detector (camera OAK-D sim) + web_dashboard (http://localhost:8080) + tracker_eval

    ros2 launch hri_perception perception_sim.launch.py scenario:=narrow_corridor
    ros2 launch hri_perception perception_sim.launch.py scenario:=crossing perfect_perception:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lc = LaunchConfiguration
    cfg = os.path.join(get_package_share_directory('hri_perception'), 'config', 'perception.yaml')
    sim = {'use_sim_time': True}
    # node Python nghe /clock đã giảm tần số (clock_throttle trong sim.launch.py) – xem hri_sim_tools
    rm = [('/clock', '/clock_throttled')]
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='full_demo'),
        DeclareLaunchArgument('perfect_perception', default_value='false',
                              description='true: phát ground truth lên /hri/humans, bỏ qua detector + tracker'),
        DeclareLaunchArgument('publish_speed_limit', default_value='true'),
        DeclareLaunchArgument('web', default_value='true'),
        DeclareLaunchArgument('aruco', default_value='true'),
        Node(package='hri_perception', executable='gz_human_mover', output="screen", remappings=rm,
             parameters=[cfg, sim, {'scenario': lc('scenario'), 'publish_as_tracked': lc('perfect_perception')}]),
        Node(package='hri_perception', executable='lidar_human_detector', output="screen", remappings=rm,
             parameters=[cfg, sim], condition=UnlessCondition(lc('perfect_perception'))),
        Node(package='hri_perception', executable='human_tracker', output="screen", remappings=rm,
             parameters=[cfg, sim, {'input_topics': ['/hri/humans/detections_lidar']}],
             condition=UnlessCondition(lc('perfect_perception'))),
        Node(package='hri_perception', executable='tracker_eval', output='screen', remappings=rm, parameters=[sim],
             condition=UnlessCondition(lc('perfect_perception'))),
        Node(package='hri_perception', executable='yield_decision', output="screen", remappings=rm,
             parameters=[cfg, sim, {'publish_speed_limit': lc('publish_speed_limit')}]),
        Node(package='hri_perception', executable='aruco_detector', output="screen", remappings=rm,
             parameters=[cfg, sim], condition=IfCondition(lc('aruco'))),
        Node(package='hri_perception', executable='web_dashboard', output="screen", remappings=rm,
             parameters=[cfg, sim], condition=IfCondition(lc('web'))),
    ])

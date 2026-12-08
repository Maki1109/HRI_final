"""PER.01 – chỉ người giả lập, không cần Gazebo (cho Huy/Quân phát triển Approaching, FSM, Yielding).

    ros2 launch hri_perception mock.launch.py scenario:=narrow_corridor
    ros2 launch hri_perception mock.launch.py scenario:=crossing mode:=detections tracker:=true noise_std:=0.08
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='crossing'),
        DeclareLaunchArgument('mode', default_value='tracked', description='tracked | detections'),
        DeclareLaunchArgument('noise_std', default_value='0.0'),
        DeclareLaunchArgument('dropout', default_value='0.0'),
        DeclareLaunchArgument('tracker', default_value='false', description='chạy human_tracker (dùng với mode:=detections)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='hri_perception', executable='mock_human_publisher', output='screen',
             parameters=[{'scenario': lc('scenario'), 'mode': lc('mode'), 'noise_std': lc('noise_std'),
                          'dropout': lc('dropout'), 'use_sim_time': lc('use_sim_time')}]),
        Node(package='hri_perception', executable='human_tracker', output='screen', condition=IfCondition(lc('tracker')),
             parameters=[{'input_topics': ['/hri/humans/detections_mock'], 'use_sim_time': lc('use_sim_time')}]),
    ])

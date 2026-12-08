"""TurtleBot 4 trong Ignition Gazebo, world hri_lab. Giống turtlebot4_ignition.launch.py nhưng có headless:=true
(chỉ chạy server, không mở cửa sổ Gazebo – dùng cho test tự động / máy yếu).

    ros2 launch hri_perception sim.launch.py               # có GUI
    ros2 launch hri_perception sim.launch.py headless:=true
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    tb4_ign = get_package_share_directory('turtlebot4_ignition_bringup')
    create_ign = get_package_share_directory('irobot_create_ignition_bringup')
    tb4_desc = get_package_share_directory('turtlebot4_description')
    create_desc = get_package_share_directory('irobot_create_description')
    tb4_gui = get_package_share_directory('turtlebot4_ignition_gui_plugins')
    create_plugins = get_package_share_directory('irobot_create_ignition_plugins')
    ros_ign = get_package_share_directory('ros_ign_gazebo')
    world = LaunchConfiguration('world')
    model = LaunchConfiguration('model')
    gz_launch = PathJoinSubstitution([ros_ign, 'launch', 'ign_gazebo.launch.py'])
    gui_cfg = PathJoinSubstitution([tb4_ign, 'gui', model, 'gui.config'])
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='hri_lab'),
        DeclareLaunchArgument('model', default_value='standard'),
        DeclareLaunchArgument('headless', default_value='false'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', ':'.join([
            os.path.join(tb4_ign, 'worlds'), os.path.join(create_ign, 'worlds'),
            str(Path(tb4_desc).parent.resolve()), str(Path(create_desc).parent.resolve())])),
        SetEnvironmentVariable('IGN_GUI_PLUGIN_PATH', ':'.join([
            os.path.join(tb4_gui, 'lib'), os.path.join(create_plugins, 'lib')])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource([gz_launch]),
                                 launch_arguments=[('ign_args', [world, '.sdf -r -v 2 --gui-config ', gui_cfg])],
                                 condition=UnlessCondition(LaunchConfiguration('headless'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource([gz_launch]),
                                 launch_arguments=[('ign_args', [world, '.sdf -r -s -v 2'])],
                                 condition=IfCondition(LaunchConfiguration('headless'))),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock']),
        # /clock ~150-330 Hz làm mỗi node rclpy tốn ~25% CPU -> các node Python của dự án nghe /clock_throttled (50 Hz)
        Node(package='hri_sim_tools', executable='clock_throttle', output='screen',
             parameters=[{'rate': 50.0, 'use_sim_time': False}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([os.path.join(tb4_ign, 'launch', 'turtlebot4_spawn.launch.py')]),
            launch_arguments=[('rviz', 'false'), ('model', model), ('world', world)]),
    ])

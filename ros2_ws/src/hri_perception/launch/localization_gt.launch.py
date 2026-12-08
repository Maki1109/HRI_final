"""CHỈ SIM: map_server + gt_localizer (định vị bằng ground truth Gazebo) thay cho AMCL."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('bias', default_value='0,0,0'),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[sim, {'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
             output='screen', parameters=[sim, {'autostart': True, 'node_names': ['map_server']}]),
        Node(package='hri_perception', executable='gt_localizer', output='screen',
             parameters=[sim, {'bias': LaunchConfiguration('bias')}],
             remappings=[('/clock', '/clock_throttled')]),
    ])

"""SDF mô hình người cho Ignition Gazebo Fortress (PER.02).

Người = hình trụ (thân + chân, LiDAR nhìn thấy) + đầu hình cầu, link tắt trọng lực và nâng 2 cm khỏi sàn để
không có ma sát -> điều khiển vận tốc chính xác. Hai plugin:
  - VelocityControl: nhận /model/<name>/cmd_vel (ignition.msgs.Twist, frame thân; yaw giữ cố định = 0
    nên vận tốc thân = vận tốc world)
  - OdometryPublisher: phát /model/<name>/odometry (vị trí thật – ground truth cho đánh giá tracker)
"""

BODY_RADIUS = 0.2
BODY_HEIGHT = 1.45


def human_sdf(name: str, color=(0.85, 0.55, 0.4)) -> str:
    r, g, b = color
    return f"""<?xml version="1.0"?>
<sdf version="1.8">
  <model name="{name}">
    <link name="body">
      <pose>0 0 0 0 0 0</pose>
      <gravity>false</gravity>
      <inertial>
        <mass>70</mass>
        <pose>0 0 0.9 0 0 0</pose>
        <inertia><ixx>12</ixx><iyy>12</iyy><izz>1.4</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="body_col">
        <pose>0 0 {0.02 + BODY_HEIGHT / 2:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>{BODY_RADIUS}</radius><length>{BODY_HEIGHT}</length></cylinder></geometry>
      </collision>
      <visual name="body_vis">
        <pose>0 0 {0.02 + BODY_HEIGHT / 2:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>{BODY_RADIUS}</radius><length>{BODY_HEIGHT}</length></cylinder></geometry>
        <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
      </visual>
      <visual name="head_vis">
        <pose>0 0 {0.02 + BODY_HEIGHT + 0.13:.3f} 0 0 0</pose>
        <geometry><sphere><radius>0.12</radius></sphere></geometry>
        <material><ambient>0.95 0.8 0.65 1</ambient><diffuse>0.95 0.8 0.65 1</diffuse></material>
      </visual>
    </link>
    <plugin filename="ignition-gazebo-velocity-control-system" name="ignition::gazebo::systems::VelocityControl">
      <topic>/model/{name}/cmd_vel</topic>
    </plugin>
    <plugin filename="ignition-gazebo-odometry-publisher-system" name="ignition::gazebo::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>{name}</robot_base_frame>
      <odom_publish_frequency>20</odom_publish_frequency>
      <dimensions>2</dimensions>
    </plugin>
  </model>
</sdf>
"""

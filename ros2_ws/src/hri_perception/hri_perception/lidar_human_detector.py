"""Phát hiện người bằng LiDAR 2D (dùng trong sim; trên robot thật kết hợp với OAK-D).

/scan (sensor_msgs/LaserScan) + TF map<-laser + /map (lọc vật cản tĩnh)
  -> /hri/humans/detections_lidar (hri_msgs/HumanDetectionArray, frame map)  [PER.05 vị trí, PER.06 sang map]
"""
import collections

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from hri_msgs.msg import HumanDetection, HumanDetectionArray
from hri_perception.core import lidar_detection as ld
from hri_perception.core.grid_map import GridMap
from hri_perception.ros_utils import tf_to_matrix


class LidarHumanDetector(Node):
    def __init__(self):
        super().__init__('lidar_human_detector')
        P = ld.LidarParams()
        for k, v in vars(P).items():
            self.declare_parameter(k, v)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('scan_frame_override', '')     # sim đôi khi đặt frame_id kiểu gz: "turtlebot4/rplidar_link/rplidar"
        self.declare_parameter('static_tol', 0.12)            # m: điểm cách vật cản bản đồ < tol coi là tĩnh
        self.declare_parameter('static_max_fraction', 0.4)    # cụm có > tỉ lệ này điểm tĩnh -> bỏ
        self.declare_parameter('use_map', True)
        self.declare_parameter('confidence', 0.7)
        # Robot quay nhanh (undock, xoay tại chỗ) làm scan bị nhoè (một vòng quét mất 0.1 s) và lệch thời gian với TF
        # -> người đứng yên trông như đang chạy. Bỏ qua scan khi |ω| lớn hơn ngưỡng này (rad/s, theo /odom).
        self.declare_parameter('max_angular_speed', 0.5)
        self.p = ld.LidarParams(**{k: self.get_parameter(k).value for k in vars(P)})
        self.map_frame = self.get_parameter('map_frame').value
        self.frame_override = self.get_parameter('scan_frame_override').value
        self.static_tol = float(self.get_parameter('static_tol').value)
        self.static_max = float(self.get_parameter('static_max_fraction').value)
        self.conf = float(self.get_parameter('confidence').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.w = 0.0
        self.grid = None

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        if self.get_parameter('use_map').value:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(OccupancyGrid, '/map', self._on_map, qos)
        # TF odom->base_link có thể đến trễ (sim tải cao: tới ~1 s). Thay vì chờ 0.1 s rồi bỏ scan, xếp hàng scan
        # và xử lý khi đã có TF tại đúng stamp; bỏ scan cũ hơn max_tf_wait so với scan mới nhất.
        self.declare_parameter('max_tf_wait', 1.5)
        self.max_wait = float(self.get_parameter('max_tf_wait').value)
        self.queue = collections.deque(maxlen=40)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_timer(0.02, self._process)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'w', m.twist.twist.angular.z), 10)
        self.pub = self.create_publisher(HumanDetectionArray, '/hri/humans/detections_lidar', 10)
        self._warned = False

    def _on_map(self, m: OccupancyGrid):
        self.grid = GridMap.from_ros_like(m.info.width, m.info.height, m.info.resolution,
                                          m.info.origin.position.x, m.info.origin.position.y, m.data)
        _ = self.grid.dist     # tính trước distance transform
        self.get_logger().info(f'Nhận map {m.info.width}x{m.info.height} – bật lọc vật cản tĩnh')

    def _on_scan(self, scan: LaserScan):
        if abs(self.w) > self.max_w:
            return
        self.queue.append(scan)

    def _process(self):
        while self.queue:
            scan = self.queue[0]
            frame = self.frame_override or scan.header.frame_id
            st = Time.from_msg(scan.header.stamp)
            if self.tf_buf.can_transform(self.map_frame, frame, st):
                self.queue.popleft()
                self._detect(scan, self.tf_buf.lookup_transform(self.map_frame, frame, st))
                continue
            newest = Time.from_msg(self.queue[-1].header.stamp)
            if (newest - st).nanoseconds > self.max_wait * 1e9:
                self.queue.popleft()
                if not self._warned:
                    self.get_logger().warn(f'bỏ scan: chưa có TF {self.map_frame} <- {frame} sau {self.max_wait} s')
                    self._warned = True
                continue
            break

    def _detect(self, scan: LaserScan, tf):
        M = tf_to_matrix(tf)
        clusters = ld.detect_humans(scan.ranges, scan.angle_min, scan.angle_increment,
                                    scan.range_min, scan.range_max, self.p)
        out = HumanDetectionArray()
        out.header.frame_id = self.map_frame
        out.header.stamp = scan.header.stamp
        out.source = 'lidar'
        for c in clusters:
            pts = np.array([[x, y, 0.0, 1.0] for x, y in c.points]).T
            pm = (M @ pts)[:2].T
            if self.grid is not None:
                frac = ld.static_fraction([tuple(p) for p in pm], self.grid.distance_to_obstacle, self.static_tol)
                if frac > self.static_max:
                    continue
            cx, cy, _, _ = M @ np.array([c.cx, c.cy, 0.0, 1.0])
            if self.grid is not None and self.grid.is_obstacle(cx, cy):
                continue
            d = HumanDetection()
            d.position.x, d.position.y = float(cx), float(cy)
            d.confidence = self.conf
            d.yaw_valid = False
            out.detections.append(d)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = LidarHumanDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

"""CHỈ DÙNG TRÊN SIM – định vị hoàn hảo thay cho AMCL để thí nghiệm perception / yielding không bị ảnh hưởng
bởi sai số định vị (cô lập biến khi so sánh các phương pháp).

Lấy pose thật của robot từ Gazebo (/sim_ground_truth_pose, frame world = map của hri_lab) và TF odom->base_link,
rồi phát TF map->odom = T_map_base · (T_odom_base)^-1, giống cách AMCL phát.
Bật bằng:  GT_LOC=1 ./scripts/02_nav.sh
"""
import collections

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from hri_perception.ros_utils import tf_to_matrix


def _pose_matrix(p):
    q = p.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    M[:3, 3] = [p.position.x, p.position.y, p.position.z]
    return M


class GtLocalizer(Node):
    def __init__(self):
        super().__init__('gt_localizer')
        self.declare_parameter('future_dating', 0.2)    # s, giống transform_tolerance của AMCL
        # "dx,dy,dyaw_deg": cộng sai số cố định vào pose ước lượng (frame map) để thử độ bền khi định vị lệch
        self.declare_parameter('bias', '0,0,0')
        bx, by, bth = (float(v) for v in str(self.get_parameter('bias').value).split(','))
        self.bias = np.array([[np.cos(np.radians(bth)), -np.sin(np.radians(bth)), 0, bx],
                              [np.sin(np.radians(bth)), np.cos(np.radians(bth)), 0, by], [0, 0, 1, 0], [0, 0, 0, 1]])
        if (bx, by, bth) != (0.0, 0.0, 0.0):
            self.get_logger().warn(f'gt_localizer: thêm sai số định vị giả lập dx={bx} dy={by} dyaw={bth}°')
        self.future = Duration(seconds=float(self.get_parameter('future_dating').value))
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.br = TransformBroadcaster(self)
        self.map_odom = None
        # TF odom->base_link trên sim có thể đến trễ ~1 s khi máy tải cao. Ghép pose GT với TF odom ở THỜI ĐIỂM
        # KHÁC NHAU sẽ làm lệch map->odom (robot đang chạy 0.26 m/s -> lệch hàng chục cm / vài chục độ), khiến
        # vật cản tĩnh bị chiếu lệch khỏi bản đồ và thành "người" giả. Vì vậy xếp hàng pose GT và chỉ dùng khi
        # đã có TF odom tại đúng stamp của nó.
        self.pending = collections.deque(maxlen=200)
        self.create_subscription(Odometry, '/sim_ground_truth_pose', self.pending.append, qos_profile_sensor_data)
        self.create_timer(0.02, self._process)
        self.create_timer(0.05, self._publish)
        self.get_logger().warn('gt_localizer: định vị bằng ground truth của Gazebo (chỉ dùng cho thí nghiệm trên sim)')

    def _process(self):
        newest = None
        while self.pending:
            m = self.pending[0]
            st = Time.from_msg(m.header.stamp)
            if self.tf_buf.can_transform('odom', 'base_link', st):
                newest = (m, self.tf_buf.lookup_transform('odom', 'base_link', st))
                self.pending.popleft()
                continue
            # chưa có TF tại stamp này: chờ, trừ khi pose đã quá cũ (> 2 s so với pose mới nhất)
            last = Time.from_msg(self.pending[-1].header.stamp)
            if (last - st).nanoseconds > 2e9:
                self.pending.popleft()
                continue
            break
        if newest is None:
            return
        m, tf = newest
        T_map_base = _pose_matrix(m.pose.pose)
        T_map_base[2, 3] = 0.0
        # bias quay quanh tâm robot rồi dịch trong frame map
        R = self.bias.copy()
        T_est = T_map_base.copy()
        T_est[:3, :3] = R[:3, :3] @ T_map_base[:3, :3]
        T_est[:2, 3] += R[:2, 3]
        self.map_odom = T_est @ np.linalg.inv(tf_to_matrix(tf))

    def _publish(self):
        if self.map_odom is None:
            return
        M = self.map_odom
        t = TransformStamped()
        t.header.stamp = (self.get_clock().now() + self.future).to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'odom'
        t.transform.translation.x, t.transform.translation.y = float(M[0, 3]), float(M[1, 3])
        yaw = float(np.arctan2(M[1, 0], M[0, 0]))
        t.transform.rotation.z, t.transform.rotation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
        self.br.sendTransform(t)


def main():
    rclpy.init()
    node = GtLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

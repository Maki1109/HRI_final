"""PER.10 – Phát hiện kiện hàng gắn ArUco bằng camera OAK-D (RGB) và định vị trên bản đồ.

Vào:  image_topic (sensor_msgs/Image), camera_info_topic, TF map <- camera
Ra:   /hri/package (hri_msgs/PackageDetection, frame map) – chỉ phát khi marker thấy ổn định >= min_hits khung
      /hri/aruco/debug_image (ảnh có vẽ marker + trục), /hri/aruco/markers (RViz)
Tham số: dictionary (6X6_50), marker_size (m, cạnh ô đen), labels ['7:jetson', ...], frame_override.
Sim: /oakd/rgb/preview/image_raw. Robot thật: /oakd/rgb/preview/image_raw hoặc /oakd/rgb/image_raw (xem docs).
"""
import collections
import math

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from hri_msgs.msg import PackageDetection
from hri_perception.core.aruco import ArucoDetector, box_center_from_marker
from hri_perception.ros_utils import quat_from_yaw, tf_to_matrix


class ArucoDetectorNode(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        self.declare_parameter('image_topic', '/oakd/rgb/preview/image_raw')
        self.declare_parameter('camera_info_topic', '/oakd/rgb/preview/camera_info')
        self.declare_parameter('dictionary', '6X6_50')
        self.declare_parameter('marker_size', 0.3)
        self.declare_parameter('labels', ['7:jetson'])
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('frame_override', '')
        self.declare_parameter('min_hits', 3)
        self.declare_parameter('max_distance', 5.0)
        self.declare_parameter('publish_debug_image', True)
        # độ sâu hộp theo pháp tuyến mặt dán marker (m): pose phát ra là TÂM hộp; 0 = phát vị trí mặt marker
        self.declare_parameter('box_depth', 0.0)
        self.declare_parameter('optical_frame_is_body', False)   # True nếu frame camera là frame "thân" (x trước) chứ không phải frame quang học
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.det = ArucoDetector(g('dictionary'), float(g('marker_size')))
        self.labels = {}
        for s in g('labels'):
            k, _, v = str(s).partition(':')
            self.labels[int(k)] = v or f'marker_{k}'
        self.map_frame, self.frame_override = g('map_frame'), g('frame_override')
        self.min_hits, self.max_dist = int(g('min_hits')), float(g('max_distance'))
        self.debug = bool(g('publish_debug_image'))
        self.body_frame = bool(g('optical_frame_is_body'))
        self.box_depth = float(g('box_depth'))
        self.K = self.D = None
        self.hits = {}
        self.bridge = CvBridge()
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.create_subscription(CameraInfo, g('camera_info_topic'), self._on_info, qos_profile_sensor_data)
        self.create_subscription(Image, g('image_topic'), self._on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(PackageDetection, '/hri/package', 10)
        self.pub_dbg = self.create_publisher(Image, '/hri/aruco/debug_image', 2)
        self.pub_markers = self.create_publisher(MarkerArray, '/hri/aruco/markers', 10)
        self._warned = False
        # TF có thể đến trễ: xếp hàng các khung có marker, chỉ phát khi đã có TF tại đúng stamp ảnh
        # (không bao giờ phát toạ độ frame camera trên /hri/package)
        self.declare_parameter('max_tf_wait', 1.5)
        self.max_wait = float(self.get_parameter('max_tf_wait').value)
        self.pending = collections.deque(maxlen=30)
        self.create_timer(0.03, self._process)

    def _on_info(self, m: CameraInfo):
        self.K = np.array(m.k, dtype=np.float64).reshape(3, 3)
        self.D = np.array(m.d, dtype=np.float64) if len(m.d) else np.zeros(5)

    def _on_image(self, m: Image):
        if self.K is None or self.K[0, 0] == 0:
            return
        img = self.bridge.imgmsg_to_cv2(m, desired_encoding='bgr8')
        markers = [mk for mk in self.det.detect(img, self.K, self.D) if mk.distance <= self.max_dist]
        if self.debug and self.pub_dbg.get_subscription_count() > 0:
            dbg = self.bridge.cv2_to_imgmsg(self.det.draw(img, markers, self.K, self.D), encoding='bgr8')
            dbg.header = m.header
            self.pub_dbg.publish(dbg)
        seen = {mk.marker_id for mk in markers}
        for k in list(self.hits):
            if k not in seen:
                self.hits[k] = 0
        if not markers:
            return
        frame = self.frame_override or m.header.frame_id
        self.pending.append((m.header.stamp, frame, markers))

    def _process(self):
        while self.pending:
            stamp, frame, markers = self.pending[0]
            st = Time.from_msg(stamp)
            if self.tf_buf.can_transform(self.map_frame, frame, st):
                self.pending.popleft()
                self._publish(stamp, tf_to_matrix(self.tf_buf.lookup_transform(self.map_frame, frame, st)), markers)
                continue
            if (Time.from_msg(self.pending[-1][0]) - st).nanoseconds > self.max_wait * 1e9:
                self.pending.popleft()
                if not self._warned:
                    self.get_logger().warn(f'bỏ khung: chưa có TF {self.map_frame} <- {frame} sau {self.max_wait} s')
                    self._warned = True
                continue
            break

    def _publish(self, stamp, M, markers):
        out_frame = self.map_frame
        ma = MarkerArray()
        for mk in markers:
            self.hits[mk.marker_id] = self.hits.get(mk.marker_id, 0) + 1
            if self.hits[mk.marker_id] < self.min_hits:
                continue
            t = box_center_from_marker(mk.tvec, mk.rvec, self.box_depth)
            if self.body_frame:      # quang học (z trước, x phải, y xuống) -> thân (x trước, y trái, z lên)
                t = np.array([t[2], -t[0], -t[1]])
            p = M @ np.array([t[0], t[1], t[2], 1.0])
            det = PackageDetection()
            det.header.stamp, det.header.frame_id = stamp, out_frame
            det.marker_id = mk.marker_id
            det.label = self.labels.get(mk.marker_id, f'marker_{mk.marker_id}')
            det.pose.position.x, det.pose.position.y, det.pose.position.z = float(p[0]), float(p[1]), float(p[2])
            cam = M @ np.array([0, 0, 0, 1.0])
            det.pose.orientation = quat_from_yaw(math.atan2(cam[1] - p[1], cam[0] - p[0]))
            det.distance = float(mk.distance)
            self.pub.publish(det)
            mm = Marker()
            mm.header = det.header
            mm.ns, mm.id, mm.type = 'aruco', mk.marker_id, Marker.CUBE
            mm.pose = det.pose
            mm.scale.x = mm.scale.y = mm.scale.z = self.box_depth if self.box_depth > 0 else 0.3
            mm.color.r, mm.color.g, mm.color.b, mm.color.a = 0.95, 0.6, 0.1, 0.8
            mm.lifetime.sec = 2
            ma.markers.append(mm)
        if ma.markers:
            self.pub_markers.publish(ma)


def main():
    rclpy.init()
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

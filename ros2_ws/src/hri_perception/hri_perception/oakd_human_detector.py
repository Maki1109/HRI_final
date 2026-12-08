"""PER.03 / PER.05 / PER.06 – Phát hiện người bằng OAK-D trên TurtleBot 4 thật.

Camera OAK-D chạy mạng MobileNet-SSD phát hiện người ngay trên chip (Myriad X). Node có 2 chế độ:

  mode: rgb_lidar (mặc định)
    Khung 2D từ NN trên chip OAK-D, HOẶC từ rgb_person_detector chạy MobileNet-SSD trên laptop (input_topic
    /hri/oakd/detections_2d, nn_input_size [0, 0]) khi camera chỉ phát ảnh thường.
    Với NN trên chip: OAK-D chỉ chạy NN trên ảnh màu (oakd_pro.yaml: i_pipeline_type RGB, i_nn_type rgb) -> khung 2D
    vision_msgs/Detection2DArray trên /oakd/nn/detections. HƯỚNG tới người lấy từ vị trí khung trong ảnh
    (camera_info), KHOẢNG CÁCH lấy từ /scan theo đúng hướng đó (core/camera_lidar.py).
    Lý do: RGBD + spatial NN làm Pi báo USB over-current, camera/LiDAR rớt (đã thử 12/2026).

  mode: spatial
    OAK-D chạy RGBD + spatial NN (cần cấp nguồn riêng cho camera) -> vision_msgs/Detection3DArray trên
    /oakd/nn/spatial_detections, đã có toạ độ 3D trong frame camera.

Cả hai chế độ: lọc lớp "person", đổi sang frame map bằng TF, phát HumanDetectionArray lên
/hri/humans/detections_oakd cho human_tracker.

Tham số chính:
  mode, input_topic, person_labels ['15','person'] (MobileNet-SSD VOC: 15 = person), min_score, min/max_range
  rgb_lidar: camera_info_topic, scan_topic, nn_input_size [300, 300] (hệ toạ độ của khung NN trên chip; [0, 0] = khung đã ở pixel ảnh,
             dùng với rgb_person_detector chạy trên laptop),
             hfov_deg (0 = dùng K trong camera_info), center_frac, cluster_depth, min_points,
             max_scan_dt, odom_frame (bù chuyển động giữa lúc chụp ảnh và lúc quét), debug
Chi tiết bật NN trên robot: docs/Huong_dan.md mục C.1.
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray, Detection3DArray

from hri_msgs.msg import HumanDetection, HumanDetectionArray
from hri_perception.core import camera_lidar as cl
from hri_perception.ros_utils import stamp_to_sec, tf_to_matrix


class OakdHumanDetector(Node):
    def __init__(self):
        super().__init__('oakd_human_detector')
        P = self.declare_parameter
        P('mode', 'rgb_lidar')
        P('input_topic', '')                         # rỗng = theo mode
        P('person_labels', ['15', 'person'])
        P('min_score', 0.5)
        P('min_range', 0.3)
        P('max_range', 6.0)
        P('map_frame', 'map')
        P('frame_override', '')
        P('meas_std_per_m', 0.03)                     # sai số tăng theo khoảng cách (tracker dùng)
        # --- rgb_lidar
        P('camera_info_topic', '/oakd/rgb/preview/camera_info')
        P('scan_topic', '/scan')
        P('nn_input_size', [300, 300])
        P('hfov_deg', 0.0)
        P('center_frac', 0.5)
        P('cluster_depth', 0.5)
        P('min_points', 2)
        P('center_offset', 0.08)
        P('max_scan_dt', 0.3)
        P('odom_frame', 'odom')
        P('debug', False)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.mode = g('mode')
        self.labels = set(str(x) for x in g('person_labels'))
        self.min_score = float(g('min_score'))
        self.rmin, self.rmax = float(g('min_range')), float(g('max_range'))
        self.map_frame = g('map_frame')
        self.frame_override = g('frame_override')
        self.nn_w, self.nn_h = (float(x) for x in g('nn_input_size'))
        self.hfov = float(g('hfov_deg'))
        self.max_scan_dt = float(g('max_scan_dt'))
        self.odom_frame = g('odom_frame')
        self.debug = bool(g('debug'))
        self.fp = cl.FusionParams(center_frac=float(g('center_frac')), cluster_depth=float(g('cluster_depth')),
                                  min_points=int(g('min_points')), min_range=self.rmin, max_range=self.rmax,
                                  center_offset=float(g('center_offset')))

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.pub = self.create_publisher(HumanDetectionArray, '/hri/humans/detections_oakd', 10)
        self._warned = set()

        topic = g('input_topic')
        if self.mode == 'spatial':
            topic = topic or '/oakd/nn/spatial_detections'
            self.create_subscription(Detection3DArray, topic, self._on_det3d, qos_profile_sensor_data)
        elif self.mode == 'rgb_lidar':
            topic = topic or '/oakd/nn/detections'
            self.intr = None
            self.img_wh = None
            self.scans = deque(maxlen=15)
            self.create_subscription(CameraInfo, g('camera_info_topic'), self._on_info, qos_profile_sensor_data)
            self.create_subscription(LaserScan, g('scan_topic'), lambda m: self.scans.append(m), qos_profile_sensor_data)
            self.create_subscription(Detection2DArray, topic, self._on_det2d, qos_profile_sensor_data)
        else:
            raise ValueError(f"mode phải là 'rgb_lidar' hoặc 'spatial', nhận '{self.mode}'")
        self.get_logger().info(f'mode={self.mode} input={topic}')

    # ------------------------------------------------------------------ chung
    def _warn_once(self, key, msg):
        if key not in self._warned:
            self._warned.add(key)
            self.get_logger().warn(msg)

    def _best_person(self, results):
        best = None
        for hyp in results:
            if str(hyp.hypothesis.class_id) in self.labels and hyp.hypothesis.score >= self.min_score:
                if best is None or hyp.hypothesis.score > best.hypothesis.score:
                    best = hyp
        return best

    def _lookup(self, target, source, stamp, key):
        try:
            return self.tf_buf.lookup_transform(target, source, stamp, timeout=Duration(seconds=0.1))
        except TransformException as e:
            self._warn_once(key, f'chưa có TF {target} <- {source}: {e}')
            return None

    def _new_out(self, stamp):
        out = HumanDetectionArray()
        out.header.frame_id = self.map_frame
        out.header.stamp = stamp
        out.source = 'oakd'
        return out

    # ------------------------------------------------------------------ rgb_lidar
    def _on_info(self, msg: CameraInfo):
        self.img_wh = (msg.width, msg.height)
        if self.hfov > 0:
            self.intr = cl.intrinsics_from_hfov(msg.width, msg.height, self.hfov)
        elif msg.k[0] > 0:
            self.intr = cl.intrinsics_from_k(msg.k)

    def _nearest_scan(self, t):
        if not self.scans:
            return None
        s = min(self.scans, key=lambda m: abs(stamp_to_sec(m.header.stamp) - t))
        return s if abs(stamp_to_sec(s.header.stamp) - t) <= self.max_scan_dt else None

    def _cam_in_laser(self, laser, cam, scan_stamp, det_stamp):
        """Pose camera (lúc chụp) trong frame laser (lúc quét), bù chuyển động qua odom; lỗi thì dùng TF tĩnh."""
        try:
            return self.tf_buf.lookup_transform_full(laser, Time.from_msg(scan_stamp), cam, Time.from_msg(det_stamp),
                                                     self.odom_frame, timeout=Duration(seconds=0.1))
        except TransformException:
            return self._lookup(laser, cam, Time(), 'laser_cam')

    def _on_det2d(self, msg: Detection2DArray):
        out = self._new_out(msg.header.stamp)
        persons = [(d, b) for d in msg.detections for b in [self._best_person(d.results)] if b is not None]
        if not persons:
            self.pub.publish(out)
            return
        if self.intr is None:
            self._warn_once('info', 'chưa nhận camera_info – chưa tính được hướng tới người')
            return
        scan = self._nearest_scan(stamp_to_sec(msg.header.stamp))
        if scan is None:
            self._warn_once('scan', f'không có /scan trong ±{self.max_scan_dt}s quanh ảnh – kiểm tra LiDAR/đồng bộ giờ')
            return
        cam = self.frame_override or msg.header.frame_id
        laser = scan.header.frame_id
        tf_lc = self._cam_in_laser(laser, cam, scan.header.stamp, msg.header.stamp)
        tf_ml = self._lookup(self.map_frame, laser, Time.from_msg(scan.header.stamp), 'map_laser')
        if tf_lc is None or tf_ml is None:
            return
        M_lc, M_ml = tf_to_matrix(tf_lc), tf_to_matrix(tf_ml)
        pts = cl.scan_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
        W, H = self.img_wh
        for det, best in persons:
            c, sx = det.bbox.center.position, det.bbox.size_x
            norm = max(c.x, c.y, sx, det.bbox.size_y) <= 1.5        # một số bản driver trả toạ độ chuẩn hoá 0..1
            if norm:
                kx, ky = W, H
            elif self.nn_w > 0 and self.nn_h > 0:
                kx, ky = W / self.nn_w, H / self.nn_h                  # khung NN trên chip (300x300) -> ảnh preview
            else:
                kx = ky = 1.0                                          # khung đã ở pixel ảnh (rgb_person_detector)
            az_c, half = cl.bbox_azimuths(c.x * kx, sx * kx, c.y * ky, self.intr, M_lc[:3, :3], self.fp.center_frac)
            hit = cl.locate_in_scan(pts, M_lc[:2, 3], az_c, half, self.fp)
            if self.debug:
                self.get_logger().info(
                    f'nguoi score={best.hypothesis.score:.2f} az={math.degrees(az_c):+.1f}° '
                    f'±{math.degrees(half):.1f}° -> ' + (f'{hit[3]:.2f} m ({hit[2]} điểm)' if hit else 'không có điểm LiDAR'),
                    throttle_duration_sec=0.5)
            if hit is None:
                continue
            pm = M_ml @ np.array([hit[0], hit[1], 0.0, 1.0])
            d = HumanDetection()
            d.position.x, d.position.y = float(pm[0]), float(pm[1])
            d.confidence = float(best.hypothesis.score)
            d.yaw_valid = False
            out.detections.append(d)
        self.pub.publish(out)

    # ------------------------------------------------------------------ spatial
    def _on_det3d(self, msg: Detection3DArray):
        frame = self.frame_override or msg.header.frame_id
        tf = self._lookup(self.map_frame, frame, Time.from_msg(msg.header.stamp), 'tf')
        if tf is None:
            return
        M = tf_to_matrix(tf)
        out = self._new_out(msg.header.stamp)
        for det in msg.detections:
            best = self._best_person(det.results)
            if best is None:
                continue
            # depthai_ros_driver điền vị trí vào bbox.center; một số bản điền vào results[].pose
            c = det.bbox.center.position
            if c.x == 0 and c.y == 0 and c.z == 0:
                c = best.pose.pose.position
            r = math.sqrt(c.x * c.x + c.y * c.y + c.z * c.z)
            if not (self.rmin <= r <= self.rmax):
                continue
            pm = M @ np.array([c.x, c.y, c.z, 1.0])
            d = HumanDetection()
            d.position.x, d.position.y = float(pm[0]), float(pm[1])
            d.confidence = float(best.hypothesis.score)
            d.yaw_valid = False
            out.detections.append(d)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = OakdHumanDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

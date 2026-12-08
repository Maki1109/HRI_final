"""PER.03 (biến thể laptop) – Phát hiện người trên ảnh màu OAK-D, chạy MobileNet-SSD trên LAPTOP.

Camera trên robot chỉ phát ảnh màu thường (oakd_pro.yaml: i_pipeline_type RGB, i_nn_type none) – chế độ duy nhất
chưa gây USB over-current trên Pi. Node nhận ảnh nén qua WiFi, chạy MobileNet-SSD (OpenCV DNN, ~20 ms/khung trên
CPU), phát vision_msgs/Detection2DArray cùng định dạng /oakd/nn/detections (toạ độ pixel của ảnh, class_id "15").
oakd_human_detector (mode rgb_lidar) nhận tiếp, lấy khoảng cách từ /scan.

    ros2 run hri_perception rgb_person_detector
    ros2 run hri_perception rgb_person_detector --ros-args -p publish_debug:=true   # ảnh có khung: .../debug/compressed

Tham số: image_topic (/oakd/rgb/preview/image_raw/compressed – ảnh nén ~10 KB, đỡ WiFi; ảnh thô thì bỏ
/compressed), output_topic (/hri/oakd/detections_2d), min_score, model_dir (rỗng = tự tìm models/mobilenet_ssd),
threads, publish_debug.
"""
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from hri_perception.core.ssd_detector import PERSON, SsdDetector
from hri_perception.ros_utils import stamp_to_sec


class RgbPersonDetector(Node):
    def __init__(self):
        super().__init__('rgb_person_detector')
        P = self.declare_parameter
        P('image_topic', '/oakd/rgb/preview/image_raw/compressed')
        P('output_topic', '/hri/oakd/detections_2d')
        P('min_score', 0.5)
        P('model_dir', '')
        P('threads', 2)
        P('publish_debug', False)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.min_score = float(g('min_score'))
        self.det = SsdDetector(g('model_dir') or None, int(g('threads')))
        topic = g('image_topic')
        self.compressed = topic.rstrip('/').endswith('compressed')
        self.create_subscription(CompressedImage if self.compressed else Image, topic, self._on_image,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(Detection2DArray, g('output_topic'), 10)
        self.dbg = self.create_publisher(CompressedImage, g('output_topic') + '/debug/compressed', 2) \
            if g('publish_debug') else None
        self.n_img = self.n_person = 0
        self.lat = []
        self.t0 = time.time()
        self.create_timer(5.0, self._report)
        self.get_logger().info(f'nghe {topic} -> {g("output_topic")}')

    def _decode(self, msg):
        if self.compressed:
            return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding.lower().startswith('rgb') else img

    def _on_image(self, msg):
        img = self._decode(msg)
        if img is None:
            return
        boxes = self.det.detect(img, self.min_score)
        out = Detection2DArray()
        out.header = msg.header
        for b in boxes:
            d = Detection2D()
            d.header = msg.header
            d.bbox.center.position.x, d.bbox.center.position.y = float(b.cx), float(b.cy)
            d.bbox.size_x, d.bbox.size_y = float(b.w), float(b.h)
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id = str(b.label)
            h.hypothesis.score = float(b.score)
            d.results.append(h)
            out.detections.append(d)
        self.pub.publish(out)
        self.n_img += 1
        self.n_person += sum(b.label == PERSON for b in boxes)
        self.lat.append(time.time() - stamp_to_sec(msg.header.stamp))
        if self.dbg is not None:
            for b in boxes:
                cv2.rectangle(img, (int(b.cx - b.w / 2), int(b.cy - b.h / 2)), (int(b.cx + b.w / 2), int(b.cy + b.h / 2)),
                              (0, 0, 255), 2)
                cv2.putText(img, f'{b.score:.2f}', (int(b.cx - b.w / 2), max(10, int(b.cy - b.h / 2) - 3)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
            m = CompressedImage()
            m.header, m.format, m.data = msg.header, 'jpeg', cv2.imencode('.jpg', img)[1].tobytes()
            self.dbg.publish(m)

    def _report(self):
        dt = time.time() - self.t0
        if self.n_img == 0:
            self.get_logger().warn('chưa nhận ảnh nào – camera đã start_camera chưa? WiFi?', throttle_duration_sec=15.0)
        else:
            lat = float(np.median(self.lat))
            self.get_logger().info(f'{self.n_img / dt:.1f} ảnh/s, {self.n_person} lần thấy người, '
                                   f'trễ (giờ laptop - stamp ảnh) ~{lat:.2f} s')
        self.n_img = self.n_person = 0
        self.lat = []
        self.t0 = time.time()


def main():
    rclpy.init()
    node = RgbPersonDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

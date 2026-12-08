"""PER.09 – Nhận lệnh bằng cử chỉ tay (MediaPipe Hands) -> /hri/command.

source:=webcam  camera laptop (device:=0) – cách dễ nhất cho người ngồi ở bàn làm việc
source:=ros     ảnh từ topic (image_topic, mặc định /oakd/rgb/preview/image_raw) – camera trên robot
Cử chỉ: xoè tay / vẫy tay -> come_here, nắm tay -> stop, giơ ngón cái -> confirm (core/gestures.py).
Cần: ./scripts/setup_extras.sh --gesture (cài mediapipe vào .pydeps). show:=true mở cửa sổ xem trước.
"""
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from hri_msgs.msg import HriCommand
from hri_perception.core.gestures import GESTURE_TO_INTENT, GestureFilter, classify


class GestureCommandNode(Node):
    def __init__(self):
        super().__init__('gesture_command')
        self.declare_parameter('source', 'webcam')
        self.declare_parameter('device', 0)
        self.declare_parameter('image_topic', '/oakd/rgb/preview/image_raw')
        self.declare_parameter('show', True)
        self.declare_parameter('caller_xy', [1.5, 2.2])
        self.declare_parameter('min_detection_confidence', 0.6)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        try:
            import cv2
            import mediapipe as mp
        except ImportError as e:
            raise SystemExit(f'Thiếu thư viện ({e}). Chạy: ./scripts/setup_extras.sh --gesture')
        self.cv2 = cv2
        self.hands = mp.solutions.hands.Hands(max_num_hands=1, model_complexity=0,
                                              min_detection_confidence=float(g('min_detection_confidence')),
                                              min_tracking_confidence=0.5)
        self.draw = mp.solutions.drawing_utils
        self.mp_hands = mp.solutions.hands
        self.filter = GestureFilter()
        self.show = bool(g('show'))
        xy = list(g('caller_xy'))
        self.caller = (float(xy[0]), float(xy[1])) if len(xy) == 2 else None
        self.pub = self.create_publisher(HriCommand, '/hri/command', 10)
        self.pub_dbg = self.create_publisher(Image, '/hri/gesture/debug_image', 2)
        self.last_label = ''
        if g('source') == 'ros':
            from cv_bridge import CvBridge
            self.bridge = CvBridge()
            self.create_subscription(Image, g('image_topic'),
                                     lambda m: self.process(self.bridge.imgmsg_to_cv2(m, 'bgr8')), qos_profile_sensor_data)
        else:
            threading.Thread(target=self._webcam_loop, args=(int(g('device')),), daemon=True).start()

    def _webcam_loop(self, device):
        cap = self.cv2.VideoCapture(device)
        if not cap.isOpened():
            self.get_logger().error(f'Không mở được webcam {device}')
            return
        while rclpy.ok():
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            self.process(self.cv2.flip(frame, 1))
        cap.release()

    def process(self, bgr):
        cv2 = self.cv2
        t = time.monotonic()
        res = self.hands.process(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        gesture, wrist_x = None, 0.0
        if res.multi_hand_landmarks:
            hl = res.multi_hand_landmarks[0]
            lm = [(p.x, p.y) for p in hl.landmark]
            gesture, wrist_x = classify(lm), lm[0][0]
            self.draw.draw_landmarks(bgr, hl, self.mp_hands.HAND_CONNECTIONS)
        fired = self.filter.update(t, gesture, wrist_x)
        if fired and fired in GESTURE_TO_INTENT:
            self._publish(fired)
            self.last_label = f'{fired} -> {GESTURE_TO_INTENT[fired]}'
        cv2.putText(bgr, f'{gesture or "-"}   {self.last_label}', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (0, 255, 0), 2)
        if self.show:
            cv2.imshow('gesture_command (q: thoat)', bgr)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                rclpy.shutdown()

    def _publish(self, gesture):
        m = HriCommand()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.intent, m.modality, m.raw_text, m.confidence = GESTURE_TO_INTENT[gesture], 'gesture', gesture, 0.8
        if self.caller:
            m.caller_position.x, m.caller_position.y = self.caller
            m.caller_position_valid = True
        self.pub.publish(m)
        self.get_logger().info(f'Cử chỉ {gesture} -> {m.intent}')


def main():
    rclpy.init()
    try:
        node = GestureCommandNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit) as e:
        if isinstance(e, SystemExit) and e.code:
            print(e.code)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

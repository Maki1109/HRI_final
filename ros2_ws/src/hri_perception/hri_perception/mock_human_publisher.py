"""PER.01 – Mock Human Publisher.

Phát người giả lập theo kịch bản (core/scenarios.py) để cả nhóm làm Approaching / Yielding / FSM khi chưa có
perception thật. Không cần Gazebo.

  mode:=tracked     -> /hri/humans (TrackedHumanArray) – thay thế toàn bộ perception
  mode:=detections  -> /hri/humans/detections_mock (HumanDetectionArray) – để thử human_tracker

Tham số: scenario (xem `ros2 run hri_perception mock_human_publisher --ros-args -p scenario:=list`),
rate (Hz), noise_std (m, nhiễu vị trí), dropout (xác suất mất phép đo mỗi chu kỳ), frame_id.
Service /hri/mock/restart (std_srvs/Trigger): chạy lại kịch bản từ đầu.
"""
import math
import random

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from hri_msgs.msg import HumanDetection, HumanDetectionArray, TrackedHumanArray
from hri_perception.core import scenarios
from hri_perception.ros_utils import humans_markers, tracked_human_msg


class MockHumanPublisher(Node):
    def __init__(self):
        super().__init__('mock_human_publisher')
        self.declare_parameter('scenario', 'crossing')
        self.declare_parameter('mode', 'tracked')
        self.declare_parameter('rate', 10.0)
        self.declare_parameter('noise_std', 0.0)
        self.declare_parameter('dropout', 0.0)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('seed', 0)
        name = self.get_parameter('scenario').value
        if name == 'list':
            for k, fn in sorted(scenarios.SCENARIOS.items()):
                self.get_logger().info(f'{k}: {fn.__doc__.strip().splitlines()[0]}')
            raise SystemExit(0)
        self.paths = scenarios.get_scenario(name)
        self.mode = self.get_parameter('mode').value
        self.noise = float(self.get_parameter('noise_std').value)
        self.dropout = float(self.get_parameter('dropout').value)
        self.frame = self.get_parameter('frame_id').value
        self.rng = random.Random(int(self.get_parameter('seed').value))

        if self.mode == 'tracked':
            self.pub = self.create_publisher(TrackedHumanArray, '/hri/humans', 10)
        elif self.mode == 'detections':
            self.pub = self.create_publisher(HumanDetectionArray, '/hri/humans/detections_mock', 10)
        else:
            raise ValueError('mode phải là tracked hoặc detections')
        self.pub_markers = self.create_publisher(MarkerArray, '/hri/humans/mock_markers', 10)
        self.create_service(Trigger, '/hri/mock/restart', self._restart)
        self.t0 = None
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._tick)
        self.get_logger().info(f'Kịch bản "{name}" ({len(self.paths)} người), mode={self.mode}')

    def _restart(self, req, res):
        self.t0 = None
        res.success, res.message = True, 'kịch bản chạy lại từ đầu'
        return res

    def _tick(self):
        now = self.get_clock().now()
        if self.t0 is None:
            self.t0 = now
        t = (now - self.t0).nanoseconds * 1e-9
        stamp = now.to_msg()
        humans = []
        for i, hp in enumerate(self.paths):
            x, y, vx, vy, heading, moving = hp.state(t)
            yaw = scenarios.CALLER_YAW if hp.name == 'user' else heading
            if self.noise > 0:
                x += self.rng.gauss(0, self.noise)
                y += self.rng.gauss(0, self.noise)
            humans.append(tracked_human_msg(i + 1, stamp, x, y, vx, vy, yaw, True, 1.0,
                                            [[self.noise ** 2 + 1e-4, 0], [0, self.noise ** 2 + 1e-4]], 'mock'))
        if self.mode == 'tracked':
            msg = TrackedHumanArray()
            msg.header.frame_id, msg.header.stamp = self.frame, stamp
            msg.humans = humans
        else:
            msg = HumanDetectionArray()
            msg.header.frame_id, msg.header.stamp = self.frame, stamp
            msg.source = 'mock'
            for h in humans:
                if self.rng.random() < self.dropout:
                    continue
                d = HumanDetection()
                d.position = h.position
                d.confidence = 0.9
                d.yaw, d.yaw_valid = 0.0, False
                msg.detections.append(d)
        self.pub.publish(msg)
        self.pub_markers.publish(humans_markers(humans, self.frame, stamp, ns='mock'))


def main():
    rclpy.init()
    try:
        node = MockHumanPublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

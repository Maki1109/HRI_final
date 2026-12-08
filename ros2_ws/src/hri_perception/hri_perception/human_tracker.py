"""PER.04 / PER.07 – Human Tracking & ID + ước lượng vận tốc.

Nhận một hoặc nhiều nguồn HumanDetectionArray (frame map), chạy core.tracker.HumanTracker (Kalman CV + Hungarian)
và phát /hri/humans (TrackedHumanArray) với: ID, timestamp, vị trí, vận tốc, orientation (+validity), confidence.

Tham số: input_topics (danh sách), rate (Hz phát), và mọi trường của TrackerParams.
"""
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from visualization_msgs.msg import MarkerArray

from hri_msgs.msg import HumanDetectionArray, TrackedHumanArray
from hri_perception.core.tracker import Detection, HumanTracker, TrackerParams
from hri_perception.ros_utils import humans_markers, stamp_to_sec, tracked_human_msg


class HumanTrackerNode(Node):
    def __init__(self):
        super().__init__('human_tracker')
        self.declare_parameter('input_topics', ['/hri/humans/detections_lidar', '/hri/humans/detections_oakd'])
        self.declare_parameter('rate', 10.0)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('source_meas_std.lidar', 0.08)
        self.declare_parameter('source_meas_std.oakd', 0.20)
        self.declare_parameter('source_meas_std.mock', 0.10)
        P = TrackerParams()
        for k, v in vars(P).items():
            self.declare_parameter(k, v)
        self.tracker = HumanTracker(TrackerParams(**{k: self.get_parameter(k).value for k in vars(P)}))
        self.frame = self.get_parameter('frame_id').value
        self.meas_std = {s: float(self.get_parameter(f'source_meas_std.{s}').value) for s in ('lidar', 'oakd', 'mock')}
        for topic in self.get_parameter('input_topics').value:
            self.create_subscription(HumanDetectionArray, topic, self._on_dets, 10)
        self.pub = self.create_publisher(TrackedHumanArray, '/hri/humans', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/hri/humans/markers', 10)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._publish)
        self.get_logger().info(f'Tracker nghe: {self.get_parameter("input_topics").value}')

    def _on_dets(self, msg: HumanDetectionArray):
        t = stamp_to_sec(msg.header.stamp)
        std = self.meas_std.get(msg.source)
        dets = [Detection(d.position.x, d.position.y, d.confidence, d.yaw if d.yaw_valid else None,
                          msg.source, std) for d in msg.detections]
        self.tracker.update(t, dets)

    def _publish(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        tracks = self.tracker.tick(t) if self.tracker.t is not None else []
        stamp = now.to_msg()
        out = TrackedHumanArray()
        out.header.frame_id, out.header.stamp = self.frame, stamp
        for tr in tracks:
            last = Time(seconds=tr.t_last_update).to_msg()
            x, y = tr.position
            vx, vy = tr.velocity
            out.humans.append(tracked_human_msg(tr.id, last, x, y, vx, vy, tr.yaw, tr.yaw_valid,
                                                tr.confidence(t, self.tracker.p), tr.P[:2, :2], tr.source))
        self.pub.publish(out)
        self.pub_markers.publish(humans_markers(out.humans, self.frame, stamp, ns='tracked'))


def main():
    rclpy.init()
    node = HumanTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

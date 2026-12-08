"""Đánh giá perception trên sim: so /hri/humans (tracker) với /hri/humans_ground_truth (gz_human_mover).

Chỉ tính những người robot *có thể thấy*: cách robot <= max_range và không bị tường che (theo /map).
Chỉ số: recall (tỉ lệ người thấy được có track khớp <= match_dist), RMSE vị trí, sai số vận tốc trung bình,
số lần đổi ID (ID switch), số track thừa (false positive) trung bình mỗi chu kỳ. In mỗi report_period giây.
"""
import math

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from hri_msgs.msg import TrackedHumanArray
from hri_perception.core.grid_map import GridMap
from hri_perception.core.yielding import line_of_sight


class TrackerEval(Node):
    def __init__(self):
        super().__init__('tracker_eval')
        self.declare_parameter('max_range', 5.0)
        self.declare_parameter('match_dist', 0.5)
        self.declare_parameter('report_period', 10.0)
        self.declare_parameter('ignore_names', [''])
        self.rng = float(self.get_parameter('max_range').value)
        self.match = float(self.get_parameter('match_dist').value)
        self.gt = None
        self.grid = None
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos)
        self.create_subscription(TrackedHumanArray, '/hri/humans_ground_truth', lambda m: setattr(self, 'gt', m), 10)
        self.create_subscription(TrackedHumanArray, '/hri/humans', self._on_tracks, 10)
        self.n_vis = self.n_hit = self.n_fp = self.n_frames = self.id_switch = 0
        self.se_pos = 0.0
        self.e_vel = 0.0
        self.assoc = {}
        self.create_timer(float(self.get_parameter('report_period').value), self.report)

    def _on_map(self, m):
        self.grid = GridMap.from_ros_like(m.info.width, m.info.height, m.info.resolution,
                                          m.info.origin.position.x, m.info.origin.position.y, m.data)

    def _on_tracks(self, m):
        if self.gt is None:
            return
        try:
            tf = self.tf_buf.lookup_transform('map', 'base_link', Time(), timeout=Duration(seconds=0.05))
        except TransformException:
            return
        rx, ry = tf.transform.translation.x, tf.transform.translation.y
        tracks = list(m.humans)
        used = set()
        self.n_frames += 1
        for g in self.gt.humans:
            gx, gy = g.position.x, g.position.y
            if math.hypot(gx - rx, gy - ry) > self.rng or not line_of_sight(self.grid, (rx, ry), (gx, gy)):
                continue
            self.n_vis += 1
            best, bd = None, self.match
            for k, t in enumerate(tracks):
                d = math.hypot(t.position.x - gx, t.position.y - gy)
                if k not in used and d < bd:
                    best, bd = k, d
            if best is None:
                continue
            used.add(best)
            t = tracks[best]
            self.n_hit += 1
            self.se_pos += bd * bd
            self.e_vel += math.hypot(t.velocity.x - g.velocity.x, t.velocity.y - g.velocity.y)
            if g.id in self.assoc and self.assoc[g.id] != t.id:
                self.id_switch += 1
            self.assoc[g.id] = t.id
        self.n_fp += len(tracks) - len(used)

    def report(self):
        if not self.n_frames:
            self.get_logger().info('chưa có dữ liệu (cần /hri/humans, /hri/humans_ground_truth, TF map->base_link)')
            return
        recall = self.n_hit / self.n_vis if self.n_vis else float('nan')
        rmse = math.sqrt(self.se_pos / self.n_hit) if self.n_hit else float('nan')
        ev = self.e_vel / self.n_hit if self.n_hit else float('nan')
        self.get_logger().info(
            f'recall {recall:.2%} | RMSE vị trí {rmse:.3f} m | sai số vận tốc TB {ev:.3f} m/s | '
            f'ID switch {self.id_switch} | track thừa/chu kỳ {self.n_fp / self.n_frames:.2f} '
            f'({self.n_vis} lượt người thấy được, {self.n_frames} chu kỳ)')


def main():
    rclpy.init()
    node = TrackerEval()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.report()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

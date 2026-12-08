#!/usr/bin/env python3
"""Đo sai số định vị trên SIM: so TF map->base_link (AMCL hoặc gt_localizer) với pose thật /sim_ground_truth_pose.

  /usr/bin/python3 scripts/loc_monitor.py [file_log]        (source scripts/env.sh trước; Ctrl+C để dừng và in tổng kết)
Mỗi giây ghi: t, pose thật, pose ước lượng, sai số vị trí (m), sai số góc (độ).
"""
import math
import signal
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LocMonitor(Node):
    def __init__(self, path):
        super().__init__('loc_monitor', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        self.gt = None
        self.out = open(path, 'w') if path else sys.stdout
        self.errs, self.yerrs = [], []
        self.create_subscription(Odometry, '/sim_ground_truth_pose', lambda m: setattr(self, 'gt', m),
                                 qos_profile_sensor_data)
        self.create_timer(1.0, self._tick)

    def _tick(self):
        if self.gt is None:
            return
        st = Time.from_msg(self.gt.header.stamp)
        if not self.buf.can_transform('map', 'base_link', st):
            return
        tf = self.buf.lookup_transform('map', 'base_link', st)
        p, t = self.gt.pose.pose, tf.transform
        e = math.hypot(p.position.x - t.translation.x, p.position.y - t.translation.y)
        ye = math.degrees((yaw(t.rotation) - yaw(p.orientation) + math.pi) % (2 * math.pi) - math.pi)
        self.errs.append(e)
        self.yerrs.append(abs(ye))
        self.out.write(f'{st.nanoseconds * 1e-9:.1f} gt=({p.position.x:.2f},{p.position.y:.2f},'
                       f'{math.degrees(yaw(p.orientation)):.0f}) est=({t.translation.x:.2f},{t.translation.y:.2f},'
                       f'{math.degrees(yaw(t.rotation)):.0f}) err={e:.3f}m {ye:.1f}deg\n')
        self.out.flush()

    def summary(self):
        if not self.errs:
            return 'loc_monitor: chưa có mẫu'
        n = len(self.errs)
        s = sorted(self.errs)
        return (f'loc_monitor: {n} mẫu | sai số vị trí TB {sum(s) / n:.3f} m, p95 {s[int(0.95 * (n - 1))]:.3f} m, '
                f'max {s[-1]:.3f} m | sai số góc TB {sum(self.yerrs) / n:.1f}°, max {max(self.yerrs):.1f}°')


def main():
    rclpy.init(args=['loc_monitor', '--ros-args', '-r', '/clock:=/clock_throttled'])
    node = LocMonitor(sys.argv[1] if len(sys.argv) > 1 else None)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    print(node.summary(), flush=True)
    if node.out is not sys.stdout:
        node.out.write(node.summary() + '\n')
        node.out.close()


if __name__ == '__main__':
    main()

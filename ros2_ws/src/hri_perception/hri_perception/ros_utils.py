"""Tiện ích ROS dùng chung cho các node của hri_perception."""
import math

import numpy as np
from geometry_msgs.msg import Point, Quaternion
from visualization_msgs.msg import Marker, MarkerArray

from hri_msgs.msg import TrackedHuman


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def tf_to_matrix(tf) -> np.ndarray:
    """geometry_msgs/TransformStamped -> ma trận 4x4."""
    t, q = tf.transform.translation, tf.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = [t.x, t.y, t.z]
    return M


def tf_yaw(tf) -> float:
    return yaw_from_quat(tf.transform.rotation)


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def tracked_human_msg(tr_id, stamp, x, y, vx, vy, yaw, yaw_valid, conf, cov=None, source=''):
    m = TrackedHuman()
    m.id = int(tr_id)
    m.stamp = stamp
    m.position = Point(x=float(x), y=float(y), z=0.0)
    m.velocity.x, m.velocity.y = float(vx), float(vy)
    m.orientation = float(yaw)
    m.orientation_valid = bool(yaw_valid)
    m.confidence = float(conf)
    if cov is not None:
        m.position_covariance = [float(cov[0][0]), float(cov[0][1]), float(cov[1][0]), float(cov[1][1])]
    m.source = source
    return m


COLORS = [(0.9, 0.3, 0.2), (0.2, 0.6, 0.9), (0.3, 0.8, 0.3), (0.9, 0.7, 0.1), (0.7, 0.3, 0.8), (0.1, 0.8, 0.8)]


def humans_markers(humans, frame, stamp, ns='humans', lifetime=0.5) -> MarkerArray:
    """Hình trụ + mũi tên vận tốc + nhãn ID cho RViz."""
    ma = MarkerArray()
    clear = Marker()
    clear.action = Marker.DELETEALL
    clear.ns = ns
    ma.markers.append(clear)
    life = int(lifetime * 1e9)
    for h in humans:
        r, g, b = COLORS[h.id % len(COLORS)]
        cyl = Marker()
        cyl.header.frame_id, cyl.header.stamp = frame, stamp
        cyl.ns, cyl.id, cyl.type = ns, h.id * 3, Marker.CYLINDER
        cyl.pose.position.x, cyl.pose.position.y, cyl.pose.position.z = h.position.x, h.position.y, 0.85
        cyl.pose.orientation.w = 1.0
        cyl.scale.x = cyl.scale.y = 0.4
        cyl.scale.z = 1.7
        cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = r, g, b, 0.35 + 0.5 * h.confidence
        cyl.lifetime.nanosec = life
        ma.markers.append(cyl)
        sp = math.hypot(h.velocity.x, h.velocity.y)
        if sp > 0.05:
            arr = Marker()
            arr.header = cyl.header
            arr.ns, arr.id, arr.type = ns, h.id * 3 + 1, Marker.ARROW
            arr.points = [Point(x=h.position.x, y=h.position.y, z=0.1),
                          Point(x=h.position.x + h.velocity.x, y=h.position.y + h.velocity.y, z=0.1)]
            arr.scale.x, arr.scale.y, arr.scale.z = 0.05, 0.12, 0.15
            arr.color.r, arr.color.g, arr.color.b, arr.color.a = r, g, b, 1.0
            arr.lifetime.nanosec = life
            ma.markers.append(arr)
        txt = Marker()
        txt.header = cyl.header
        txt.ns, txt.id, txt.type = ns, h.id * 3 + 2, Marker.TEXT_VIEW_FACING
        txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = h.position.x, h.position.y, 1.95
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.25
        txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
        txt.text = f'#{h.id} {sp:.2f}m/s'
        txt.lifetime.nanosec = life
        ma.markers.append(txt)
    return ma

"""Social Yielding (P4) – node quyết định hành vi cho Behavior Manager.

Vào:  /hri/humans (TrackedHumanArray)      người đang theo dõi (frame map)
      /plan (nav_msgs/Path)                global plan hiện tại của Nav2
      /map (OccupancyGrid, transient local) để đo độ rộng lối đi / bỏ người sau tường
      TF map -> base_link, /odom           tư thế + vận tốc robot
Ra:   /hri/yield_decision (hri_msgs/YieldDecision)   CONTINUE/AVOID/SLOW_DOWN/YIELD/CLEAR_TO_RESUME/BLOCKED
      /speed_limit (nav2_msgs/SpeedLimit)  nếu publish_speed_limit:=true (SLOW_DOWN -> slow_speed)
      /hri/yield_wait_pose (PoseStamped)   chỗ đứng chờ tránh sang bên khi YIELD (chỉ phát khi có); FSM nên
                                           cho robot tới đó (NavigateToPose) thay vì đứng yên giữa lối người đi
      /hri/avoid_path (nav_msgs/Path)      khi AVOID: 2 điểm lệch làn (vào, ra) quanh chỗ gặp người; FSM chèn vào
                                           đầu lộ trình còn lại để Nav2 đi vòng thay vì dừng
      /hri/yield_decision/markers          hiển thị RViz
Mọi tham số của YieldParams (core/yielding.py) đều khai báo được qua --ros-args / file yaml.
"""
import math

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from hri_msgs.msg import TrackedHumanArray, YieldDecision
from hri_perception.core import yielding as Y
from hri_perception.core.grid_map import GridMap
from hri_perception.ros_utils import stamp_to_sec, tf_yaw

DECISION_COLORS = {Y.CONTINUE: (0.2, 0.8, 0.2), Y.AVOID: (0.2, 0.6, 1.0), Y.SLOW_DOWN: (1.0, 0.8, 0.1),
                   Y.YIELD: (1.0, 0.3, 0.1), Y.CLEAR_TO_RESUME: (0.4, 1.0, 0.6), Y.BLOCKED: (0.8, 0.1, 0.8)}


class YieldDecisionNode(Node):
    def __init__(self):
        super().__init__('yield_decision')
        P = Y.YieldParams()
        for k, v in vars(P).items():
            self.declare_parameter(k, v)
        self.declare_parameter('rate', 10.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('humans_timeout', 1.0)   # s: bỏ mảng người cũ hơn
        self.declare_parameter('path_timeout', 5.0)     # s: plan không được cập nhật lâu hơn -> coi như không điều hướng
        self.declare_parameter('goal_reached_dist', 0.3)
        self.declare_parameter('min_confidence', 0.3)
        self.declare_parameter('publish_speed_limit', False)
        self.p = Y.YieldParams(**{k: self.get_parameter(k).value for k in vars(P)})
        self.policy = Y.YieldPolicy(self.p)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.map_frame, self.base_frame = g('map_frame'), g('base_frame')
        self.humans_timeout, self.path_timeout = float(g('humans_timeout')), float(g('path_timeout'))
        self.goal_reached = float(g('goal_reached_dist'))
        self.min_conf = float(g('min_confidence'))
        self.humans_msg = None
        self.path, self.t_path = None, None
        self.grid = None
        self.robot_v = (0.0, 0.0)
        self.speed_limited = False
        self.last_decision = None

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        qos_map = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos_map)
        self.create_subscription(TrackedHumanArray, '/hri/humans', lambda m: setattr(self, 'humans_msg', m), 10)
        self.create_subscription(Path, '/plan', self._on_path, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.pub = self.create_publisher(YieldDecision, '/hri/yield_decision', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/hri/yield_decision/markers', 10)
        self.pub_wait = self.create_publisher(PoseStamped, '/hri/yield_wait_pose', 10)
        self.pub_avoid = self.create_publisher(Path, '/hri/avoid_path', 10)
        self.pub_speed = (self.create_publisher(SpeedLimit, '/speed_limit', 10)
                          if g('publish_speed_limit') else None)
        self.create_timer(1.0 / float(g('rate')), self._tick)

    def _on_map(self, m):
        self.grid = GridMap.from_ros_like(m.info.width, m.info.height, m.info.resolution,
                                          m.info.origin.position.x, m.info.origin.position.y, m.data)
        _ = self.grid.dist

    def _on_path(self, m: Path):
        self.path = [(ps.pose.position.x, ps.pose.position.y) for ps in m.poses]
        self.t_path = self.get_clock().now()

    def _on_odom(self, m: Odometry):
        self._odom_twist = m.twist.twist

    def _tick(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        try:
            tf = self.tf_buf.lookup_transform(self.map_frame, self.base_frame, Time(), timeout=Duration(seconds=0.05))
        except TransformException:
            return
        yaw = tf_yaw(tf)
        tw = getattr(self, '_odom_twist', None)
        v = tw.linear.x if tw else 0.0
        robot = Y.RobotState(tf.transform.translation.x, tf.transform.translation.y, yaw,
                             v * math.cos(yaw), v * math.sin(yaw))

        humans = []
        hm = self.humans_msg
        if hm is not None and t - stamp_to_sec(hm.header.stamp) <= self.humans_timeout:
            humans = [Y.Human(h.id, h.position.x, h.position.y, h.velocity.x, h.velocity.y)
                      for h in hm.humans if h.confidence >= self.min_conf]

        path = self.path
        if path is not None:
            stale = self.t_path is None or (now - self.t_path).nanoseconds * 1e-9 > self.path_timeout
            at_goal = math.hypot(path[-1][0] - robot.x, path[-1][1] - robot.y) < self.goal_reached if path else True
            if stale or at_goal or len(path) < 2:
                path = None

        d = self.policy.step(t, robot, humans, path, self.grid)
        msg = YieldDecision()
        msg.header.stamp, msg.header.frame_id = now.to_msg(), self.map_frame
        msg.decision, msg.decision_name = d.decision, d.name
        msg.human_id = d.human_id
        msg.ttca, msg.min_distance, msg.current_distance = float(d.ttca), float(d.min_distance), float(d.current_distance)
        msg.free_width, msg.speed_limit = float(d.free_width), float(d.speed_limit)
        msg.state_duration = float(d.state_duration)
        msg.reason = d.reason if path is not None or humans else 'robot không điều hướng'
        self.pub.publish(msg)
        if d.wait_pose is not None:
            wp = PoseStamped()
            wp.header = msg.header
            wp.pose.position.x, wp.pose.position.y = float(d.wait_pose[0]), float(d.wait_pose[1])
            # giữ hướng hiện tại (hướng đi tiếp lộ trình) để lúc tiếp tục không phải quay đầu ở chỗ chật
            wp.pose.orientation.z, wp.pose.orientation.w = math.sin(robot.yaw / 2), math.cos(robot.yaw / 2)
            self.pub_wait.publish(wp)
        if d.avoid_path:
            ap = Path()
            ap.header = msg.header
            prev = (robot.x, robot.y)
            for (x, y) in d.avoid_path:
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                yaw = math.atan2(y - prev[1], x - prev[0])
                ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                ap.poses.append(ps)
                prev = (x, y)
            self.pub_avoid.publish(ap)
        if self.last_decision != d.decision:
            self.get_logger().info(f'{d.name}: {d.reason}')
            self.last_decision = d.decision
        self._speed_limit(d)
        self._markers(robot, d, humans, msg.header)

    def _speed_limit(self, d):
        if self.pub_speed is None:
            return
        want = d.decision == Y.SLOW_DOWN
        if want or self.speed_limited:
            m = SpeedLimit()
            m.percentage = False
            m.speed_limit = self.p.slow_speed if want else 0.0   # 0 = bỏ giới hạn (quy ước Nav2)
            self.pub_speed.publish(m)
            self.speed_limited = want

    def _markers(self, robot, d, humans, header):
        ma = MarkerArray()
        r, g, b = DECISION_COLORS[d.decision]
        txt = Marker()
        txt.header = header
        txt.ns, txt.id, txt.type = 'yield', 0, Marker.TEXT_VIEW_FACING
        txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = robot.x, robot.y, 0.8
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.3
        txt.color.r, txt.color.g, txt.color.b, txt.color.a = r, g, b, 1.0
        txt.text = d.name
        ma.markers.append(txt)
        line = Marker()
        line.header = header
        line.ns, line.id, line.type = 'yield', 1, Marker.LINE_LIST
        line.scale.x = 0.04
        line.color.r, line.color.g, line.color.b, line.color.a = r, g, b, 0.9
        for h in humans:
            if h.id == d.human_id:
                line.points = [Point(x=robot.x, y=robot.y, z=0.3), Point(x=h.x, y=h.y, z=0.3)]
        if not line.points:
            line.action = Marker.DELETE
        ma.markers.append(line)
        # điểm lệch làn (AVOID) / chỗ chờ (YIELD)
        pts = Marker()
        pts.header = header
        pts.ns, pts.id, pts.type = 'yield', 2, Marker.SPHERE_LIST
        pts.scale.x = pts.scale.y = pts.scale.z = 0.15
        pts.color.r, pts.color.g, pts.color.b, pts.color.a = r, g, b, 0.9
        pts.pose.orientation.w = 1.0
        for (x, y) in (d.avoid_path or ([d.wait_pose] if d.wait_pose else [])):
            pts.points.append(Point(x=float(x), y=float(y), z=0.1))
        if not pts.points:
            pts.action = Marker.DELETE
        ma.markers.append(pts)
        self.pub_markers.publish(ma)


def main():
    rclpy.init()
    node = YieldDecisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

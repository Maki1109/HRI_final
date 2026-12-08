"""Context-Aware Behavior Manager (TL.06) + Task Management & Resuming (TL.07) – node ROS bọc core/fsm.py.

Vào:  /hri/command (HriCommand)          lệnh người dùng: come_here, find_package, go_to, go_home, stop, resume, cancel
      /hri/yield_decision, /hri/yield_wait_pose, /hri/avoid_path   quyết định xã hội từ yield_decision
      /hri/humans (vị trí người – bỏ qua người gọi khi tiếp cận), /hri/package (ArUco), /map, /dock_status, TF
Ra:   /hri/task_status (std_msgs/String, "TRẠNG_THÁI | chi tiết" – web_dashboard hiển thị)
      /hri/fsm_state (std_msgs/String, chỉ tên trạng thái)
      /cmd_lightring, /cmd_audio (Create 3) khi signals:=true
Thực thi: Nav2 navigate_through_poses, backup, spin; dịch vụ clear costmap; Create 3 /undock.

Lệnh go_to (không có trong HriCommand chuẩn – dùng cho thử nghiệm A->B): target = tên lộ trình trong `routes`
hoặc "x1,y1,x2,y2,...". Ví dụ:
    ros2 topic pub --once /hri/command hri_msgs/msg/HriCommand "{intent: go_to, target: '2.4,-3.43,7.5,-3.43,8.6,-1.0'}"
"""
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp, NavigateThroughPoses, Spin
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from hri_msgs.msg import HriCommand, PackageDetection, TrackedHumanArray, YieldDecision
from hri_perception.core import fsm as F
from hri_perception.core.grid_map import GridMap
from hri_perception.ros_utils import quat_from_yaw

try:
    from irobot_create_msgs.action import Undock
    from irobot_create_msgs.msg import AudioNote, AudioNoteVector, DockStatus, LedColor, LightringLeds
except ImportError:                      # máy không có irobot_create_msgs: bỏ undock / tín hiệu
    Undock = DockStatus = None

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_ABORTED: 'aborted',
          GoalStatus.STATUS_CANCELED: 'canceled'}

# tín hiệu cho người xung quanh (TL.08): màu vòng đèn + chuỗi nốt (Hz, s)
SIGNALS = {
    'ack':     ((0, 0, 255), [(880, 0.1), (1320, 0.1)]),
    'yield':   ((255, 160, 0), [(660, 0.15)]),
    'blocked': ((255, 0, 0), [(440, 0.2), (440, 0.2)]),
    'resume':  ((0, 255, 0), [(990, 0.1)]),
    'arrived': ((0, 255, 255), [(1320, 0.1), (1760, 0.15)]),
    'found':   ((255, 0, 255), [(1046, 0.12), (1318, 0.12), (1568, 0.2)]),
}


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Nav2Adapter:
    """Cài giao diện `nav` mà BehaviorFSM cần bằng các action / service của Nav2 và Create 3."""

    def __init__(self, node: 'BehaviorManager'):
        self.n = node
        self.nav = ActionClient(node, NavigateThroughPoses, 'navigate_through_poses')
        self.backup_cli = ActionClient(node, BackUp, 'backup')
        self.spin_cli = ActionClient(node, Spin, 'spin')
        self.undock_cli = ActionClient(node, Undock, '/undock') if Undock is not None else None
        self.clear_cli = [node.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'),
                          node.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')]
        self.handles = {}                # token -> goal handle (goal điều hướng)
        self.latest = 0                  # token mới nhất đã gửi
        self.cancel_upto = 0             # goal có token <= số này: huỷ ngay khi được chấp nhận
        self.spin_handle = None
        self.undock_handle = None
        self.pending = None              # goal chờ Nav2 sẵn sàng

    def poll(self):
        if self.pending is not None and self.nav.server_is_ready():
            token, goal = self.pending
            self.pending = None
            if token > self.cancel_upto:
                self.nav.send_goal_async(goal).add_done_callback(lambda f, tok=token: self._on_goal_response(f, tok))

    @property
    def fsm(self):
        return self.n.fsm

    def _pose(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.n.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation = quat_from_yaw(yaw)
        return ps

    # ---------------------------------------------------------------- điều hướng
    def send_route(self, token, pts, final_yaw):
        self.latest = token
        goal = NavigateThroughPoses.Goal()
        prev = self.fsm.pose[:2] if self.fsm.pose else pts[0]
        for i, (x, y) in enumerate(pts):
            yaw = math.atan2(y - prev[1], x - prev[0]) if (x, y) != tuple(prev) else 0.0
            if i == len(pts) - 1 and final_yaw is not None:
                yaw = final_yaw
            goal.poses.append(self._pose(x, y, yaw))
            prev = (x, y)
        self.n.get_logger().info(f'[nav #{token}] ' + ' -> '.join(f'({x:.2f}, {y:.2f})' for x, y in pts))
        if not self.nav.server_is_ready():
            self.n.get_logger().warn('Chưa có Nav2 (navigate_through_poses) – chờ rồi gửi')
            self.pending = (token, goal)
            return
        self.pending = None
        self.nav.send_goal_async(goal).add_done_callback(lambda f, tok=token: self._on_goal_response(f, tok))

    def _on_goal_response(self, fut, token):
        gh = fut.result()
        if not gh.accepted:
            self.n.get_logger().warn(f'Nav2 từ chối goal #{token}')
            self.fsm.on_nav_result(token, 'aborted')
            return
        if token <= self.cancel_upto:    # đã bị huỷ trong lúc chờ chấp nhận
            gh.cancel_goal_async()
            return
        self.handles[token] = gh
        gh.get_result_async().add_done_callback(lambda f, tok=token: self._on_result(f, tok))

    def _on_result(self, fut, token):
        self.handles.pop(token, None)
        status = STATUS.get(fut.result().status, 'aborted')
        self.fsm.on_nav_result(token, status)

    def cancel(self):
        self.cancel_upto = self.latest
        self.pending = None
        futs = [gh.cancel_goal_async() for gh in self.handles.values()]
        self.handles.clear()
        if self.spin_handle is not None:
            futs.append(self.spin_handle.cancel_goal_async())
            self.spin_handle = None
        if not futs:
            self.n.defer(self.fsm.on_cancel_done)
            return
        left = [len(futs)]

        def _done(_f):
            left[0] -= 1
            if left[0] == 0:
                self.fsm.on_cancel_done()
        for f in futs:
            f.add_done_callback(_done)

    def clear_costmaps(self):
        futs = [c.call_async(ClearEntireCostmap.Request()) for c in self.clear_cli if c.service_is_ready()]
        if not futs:
            self.n.defer(self.fsm.on_clear_done)
            return
        left = [len(futs)]

        def _done(_f):
            left[0] -= 1
            if left[0] == 0:
                self.fsm.on_clear_done()
        for f in futs:
            f.add_done_callback(_done)

    # ---------------------------------------------------------------- behavior
    def _run(self, cli, goal, on_done, what, store=None):
        if not cli.server_is_ready():
            self.n.get_logger().warn(f'Chưa có action {what} – bỏ qua')
            self.n.defer(lambda: on_done(False))
            return

        def _resp(f):
            gh = f.result()
            if not gh.accepted:
                on_done(False)
                return
            if store:
                setattr(self, store, gh)
            gh.get_result_async().add_done_callback(
                lambda r: on_done(r.result().status == GoalStatus.STATUS_SUCCEEDED))
        cli.send_goal_async(goal).add_done_callback(_resp)

    def backup(self, dist):
        g = BackUp.Goal()
        g.target.x, g.speed = float(dist), 0.05
        g.time_allowance.sec = 10
        self._run(self.backup_cli, g, lambda ok: self.fsm.on_backup_done(), 'backup')

    def spin(self, angle):
        g = Spin.Goal()
        g.target_yaw = float(angle)
        g.time_allowance.sec = int(10 + 15 * abs(angle) / math.pi)

        def _done(ok):
            self.spin_handle = None
            self.fsm.on_spin_done(ok)
        self._run(self.spin_cli, g, _done, 'spin', store='spin_handle')

    def undock(self):
        if self.undock_cli is None:
            self.n.defer(lambda: self.fsm.on_undock_done(False))
            return
        if self.undock_handle is not None:          # lần gửi trước bị treo
            self.undock_handle.cancel_goal_async()
            self.undock_handle = None
        self.undock_cli.wait_for_server(timeout_sec=2.0)
        self._run(self.undock_cli, Undock.Goal(), self.fsm.on_undock_done, '/undock', store='undock_handle')


class BehaviorManager(Node):
    def __init__(self):
        super().__init__('behavior_manager')
        P = F.FsmParams()
        d = self.declare_parameter
        for name in ('react_to_yield', 'wait_aside', 'avoid', 'wait_pose_timeout', 'resume_min', 'resume_max',
                     'passed_dist', 'goal_check_dist', 'backup_dist', 'max_aborts', 'undock_timeout', 'undock_tries',
                     'stall_timeout', 'stall_dist', 'approach_distance', 'approach_clearance', 'caller_ignore_radius', 'scan_angle'):
            d(name, getattr(P, name))
        d('home', list(P.home))
        d('user_xy', [1.5, 2.2])         # vị trí người gọi mặc định (khi lệnh không có caller_position)
        d('zones', ['Workspace:-2:-4:3:4', 'Hành lang:3:-4:7:4', 'Storage Room:7:-4:10.5:4'])
        d('search_viewpoints', ['Storage Room:7.8:1.5:-0.6', 'Storage Room:7.8:-1.5:0.6'])
        d('routes', ['narrow:2.4,-3.43,7.5,-3.43,8.6,-1.0', 'wide:2.4,2.675,7.5,2.675,8.6,1.0'])
        d('auto_undock', True)
        d('signals', True)
        d('rate', 10.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        kw = {n: g(n) for n in ('react_to_yield', 'wait_aside', 'avoid', 'wait_pose_timeout', 'resume_min',
                                'resume_max', 'passed_dist', 'goal_check_dist', 'backup_dist', 'max_aborts',
                                'undock_timeout', 'undock_tries', 'stall_timeout', 'stall_dist', 'approach_distance', 'approach_clearance',
                                'caller_ignore_radius', 'scan_angle')}
        kw['home'] = tuple(float(v) for v in g('home'))
        self.params = F.FsmParams(**kw)
        ux = list(g('user_xy'))
        self._deferred = []
        self.nav = Nav2Adapter(self)
        self.pub_status = self.create_publisher(String, '/hri/task_status', 10)
        self.pub_state = self.create_publisher(String, '/hri/fsm_state', 10)
        self.signals = bool(g('signals')) and DockStatus is not None
        if self.signals:
            self.pub_light = self.create_publisher(LightringLeds, '/cmd_lightring', 10)
            self.pub_audio = self.create_publisher(AudioNoteVector, '/cmd_audio', 10)
        self.fsm = F.BehaviorFSM(
            self.nav, self.params, status_cb=self._on_status, signal_cb=self._signal,
            log=lambda s: self.get_logger().info(s),
            zones=F.parse_zones(g('zones')), viewpoints=F.parse_viewpoints(g('search_viewpoints')),
            routes=F.parse_routes(g('routes')), user_xy=(float(ux[0]), float(ux[1])) if len(ux) == 2 else None)
        self.auto_undock = bool(g('auto_undock'))

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        qos_map = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos_map)
        self.create_subscription(HriCommand, '/hri/command', self._on_command, 10)
        self.create_subscription(YieldDecision, '/hri/yield_decision',
                                 lambda m: self.fsm.on_decision(m.decision_name, int(m.human_id)), 10)
        self.create_subscription(PoseStamped, '/hri/yield_wait_pose', self._on_wait_pose, 10)
        self.create_subscription(Path, '/hri/avoid_path', self._on_avoid_path, 10)
        self.create_subscription(TrackedHumanArray, '/hri/humans', lambda m: self.fsm.on_humans(
            [(h.id, h.position.x, h.position.y) for h in m.humans]), 10)
        self.create_subscription(PackageDetection, '/hri/package', self._on_package, 10)
        if DockStatus is not None:
            self.create_subscription(DockStatus, '/dock_status', self._on_dock, qos_profile_sensor_data)
        self.create_timer(1.0 / float(g('rate')), self._tick)
        self.create_timer(1.0, lambda: self._on_status(self.fsm.status))   # nhắc lại cho web mới mở
        self.get_logger().info(f'Behavior Manager sẵn sàng (react_to_yield={self.params.react_to_yield}, '
                               f'wait_aside={self.params.wait_aside}, avoid={self.params.avoid})')

    # ---------------------------------------------------------------- tiện ích
    def defer(self, fn):
        """Gọi fn ở tick sau (tránh gọi ngược vào FSM khi FSM đang xử lý)."""
        self._deferred.append(fn)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _robot_pose(self):
        try:
            tf = self.tf_buf.lookup_transform('map', 'base_link', Time(), timeout=Duration(seconds=0.0))
        except TransformException:
            return None
        t = tf.transform
        return t.translation.x, t.translation.y, _yaw(t.rotation)

    def _on_status(self, s):
        self.pub_status.publish(String(data=s))
        self.pub_state.publish(String(data=self.fsm.state if hasattr(self, 'fsm') else s.split(' |')[0]))

    def _signal(self, kind):
        self.get_logger().info(f'[tín hiệu] {kind}')
        if not self.signals or kind not in SIGNALS:
            return
        (r, g_, b), notes = SIGNALS[kind]
        m = LightringLeds()
        m.override_system = True
        m.leds = [LedColor(red=r, green=g_, blue=b) for _ in range(6)]
        self.pub_light.publish(m)
        a = AudioNoteVector()
        for hz, s in notes:
            n = AudioNote()
            n.frequency = hz
            n.max_runtime = Duration(seconds=s).to_msg()
            a.notes.append(n)
        self.pub_audio.publish(a)

    # ---------------------------------------------------------------- callbacks
    def _on_map(self, m):
        grid = GridMap.from_ros_like(m.info.width, m.info.height, m.info.resolution,
                                     m.info.origin.position.x, m.info.origin.position.y, m.data)
        _ = grid.dist
        self.fsm.grid = grid

    def _on_command(self, m: HriCommand):
        caller = (m.caller_position.x, m.caller_position.y) if m.caller_position_valid else None
        self.get_logger().info(f'Lệnh: {m.intent} "{m.target}" ({m.modality})')
        self.fsm.on_command(m.intent, m.target, caller)

    def _on_wait_pose(self, m: PoseStamped):
        self.fsm.on_wait_pose(m.pose.position.x, m.pose.position.y, _yaw(m.pose.orientation))

    def _on_avoid_path(self, m: Path):
        self.fsm.on_avoid_path([(ps.pose.position.x, ps.pose.position.y) for ps in m.poses])

    def _on_package(self, m: PackageDetection):
        if m.header.frame_id == 'map':
            self.fsm.on_package(m.label, m.pose.position.x, m.pose.position.y)

    def _on_dock(self, m):
        if self.auto_undock:
            self.fsm.set_docked(m.is_docked)

    def _tick(self):
        pending, self._deferred = self._deferred, []
        for fn in pending:
            fn()
        self.nav.poll()
        self.fsm.tick(self._now(), self._robot_pose())


def main():
    rclpy.init()
    node = BehaviorManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

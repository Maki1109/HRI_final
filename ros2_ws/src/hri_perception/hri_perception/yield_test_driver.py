"""Công cụ THỬ NGHIỆM Social Yielding trên sim (không phải FSM chính thức – FSM là việc của TL.06).

Cho robot chạy một lộ trình (NavigateThroughPoses) và phản ứng với /hri/yield_decision giống cách FSM sẽ làm:
  YIELD / BLOCKED   -> huỷ goal (robot dừng), nhớ phần lộ trình còn lại; nếu yield_decision gợi ý chỗ chờ
                       (/hri/yield_wait_pose) thì đi tới đó để đứng tránh sang bên (wait_aside:=false để tắt)
  CLEAR_TO_RESUME   -> gửi lại phần còn lại (tự tiếp tục nhiệm vụ, không cần người ra lệnh lại)
  AVOID             -> nếu yield_decision gợi ý điểm lệch làn (/hri/avoid_path) thì chèn vào đầu lộ trình còn lại
                       (preempt goal, không dừng) để đi vòng người; mỗi người chỉ một lần (avoid:=false để tắt)
  SLOW_DOWN         -> do yield_decision phát /speed_limit (publish_speed_limit:=true)
react_to_yield:=false -> bỏ qua quyết định (baseline "Standard Nav2" để so sánh).
use_fsm:=true -> driver KHÔNG điều khiển robot: gửi lệnh go_to qua /hri/command cho behavior_manager (FSM chính thức)
                 và chỉ đo số liệu theo /hri/task_status (trạng thái FSM). Phản ứng xã hội do FSM quyết định.

Ghi số liệu vào CSV (results_dir) và in tóm tắt: thời gian hoàn thành, khoảng cách nhỏ nhất tới người
(theo ground truth nếu có), số lần dừng, tổng thời gian nhường, thời gian khôi phục sau khi đường thông.
"""
import csv
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import BackUp, NavigateThroughPoses
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from std_msgs.msg import String

from hri_msgs.msg import HriCommand, TrackedHumanArray, YieldDecision
from hri_perception.ros_utils import quat_from_yaw

try:
    from irobot_create_msgs.action import Undock
except ImportError:      # pragma: no cover
    Undock = None


class YieldTestDriver(Node):
    def __init__(self):
        super().__init__('yield_test_driver')
        self.declare_parameter('waypoints', [2.5, -3.43, 7.5, -3.43, 8.6, -1.0])   # x1,y1,x2,y2,...
        self.declare_parameter('react_to_yield', True)
        self.declare_parameter('undock', True)
        self.declare_parameter('initial_pose', [0.0, 0.0, 0.0])   # [] để không đặt
        self.declare_parameter('results_dir', '')
        self.declare_parameter('label', 'proposed')
        self.declare_parameter('timeout', 300.0)
        self.declare_parameter('passed_dist', 0.6)
        self.declare_parameter('wait_aside', True)
        self.declare_parameter('avoid', True)
        self.declare_parameter('use_fsm', False)
        wp = list(self.get_parameter('waypoints').value)
        self.route = [(wp[i], wp[i + 1]) for i in range(0, len(wp) - 1, 2)]
        self.use_fsm = bool(self.get_parameter('use_fsm').value)
        self.react = bool(self.get_parameter('react_to_yield').value) and not self.use_fsm
        self.label = self.get_parameter('label').value
        self.timeout = float(self.get_parameter('timeout').value)
        self.passed_dist = float(self.get_parameter('passed_dist').value)
        self.next_idx = 0
        self.nav = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        # Nav2 abort (thường do kẹt sát góc tường sau khi dừng nhường) -> lùi một đoạn rồi mới gửi lại
        self.declare_parameter('abort_backup_dist', 0.2)
        self.backup_dist = float(self.get_parameter('abort_backup_dist').value)
        self.backup = ActionClient(self, BackUp, 'backup')
        self.aborts = 0
        self.goal_handle = None
        self.state = 'INIT'
        self.decision = None
        self.gt = None
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.create_subscription(YieldDecision, '/hri/yield_decision', self._on_decision, 10)
        self.create_subscription(TrackedHumanArray, '/hri/humans_ground_truth', lambda m: setattr(self, 'gt', m), 10)
        self.create_subscription(TrackedHumanArray, '/hri/humans', self._on_tracked, 10)
        self.wait_aside = bool(self.get_parameter('wait_aside').value)
        self.wait_handle = None
        self.wait_sent = False
        self.cancel_fut = None
        self.resume_via = None
        self.t_resume_req = None
        self.clear_futs = []
        self.clear_cli = [self.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'),
                          self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')]
        self.asides = 0
        self.create_subscription(PoseStamped, '/hri/yield_wait_pose', self._on_wait_pose, 10)
        self.avoid = bool(self.get_parameter('avoid').value)
        self.avoided_ids = set()
        self.avoids = 0
        self.create_subscription(Path, '/hri/avoid_path', self._on_avoid_path, 10)
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.fsm_state = None
        if self.use_fsm:
            self.pub_cmd = self.create_publisher(HriCommand, '/hri/command', 10)
            self.create_subscription(String, '/hri/task_status', self._on_task_status, 10)
        self.tracked = None
        # số liệu
        self.rows = []
        self.t_start = None
        self.min_dist = math.inf
        self.stops = 0
        self.yield_time = 0.0
        self.t_paused = None
        self.t_clear = None
        self.resume_delays = []
        self.prev_pos = None
        self.t_last_move = None
        self.create_timer(0.1, self._tick)

    # ---------- callbacks ----------
    def _on_tracked(self, m):
        self.tracked = m

    def _on_decision(self, m: YieldDecision):
        self.decision = m
        if not self.react or self.state not in ('NAVIGATING', 'PAUSED'):
            return
        if m.decision in (YieldDecision.YIELD, YieldDecision.BLOCKED) and self.state == 'NAVIGATING':
            self.get_logger().info(f'>>> {m.decision_name}: dừng – {m.reason}')
            # Có chỗ chờ thì gửi goal tới đó để THAY THẾ goal lộ trình (preempt). Không cancel trước: Nav2 huỷ
            # luôn goal đang chờ nếu nhận cancel ngay sau đó. Không có chỗ chờ sau 0.25 s -> cancel (đứng yên).
            self.state = 'PAUSED'
            self.stops += 1
            self.t_paused = self._now()
            self.wait_sent = False
            if not self.wait_aside:
                self._cancel()
        elif m.decision == YieldDecision.CLEAR_TO_RESUME and self.state == 'PAUSED':
            self.get_logger().info(f'>>> CLEAR_TO_RESUME: tiếp tục lộ trình từ waypoint {self.next_idx}')
            self.yield_time += self._now() - self.t_paused
            self.t_clear = self._now()
            # Đã tránh sang bên: đi lại qua waypoint vừa bỏ (thường là cửa hành lang) để không để planner tự chọn
            # đường vòng khác. Không quay về đúng điểm nhường: người vừa đi qua đó, Nav2 coi là vật cản -> kẹt.
            self.resume_via = [self.route[self.next_idx - 1]] if self.wait_sent and self.next_idx > 0 else None
            wh, self.wait_handle = self.wait_handle, None
            if self.wait_sent:
                # - KHÔNG preempt goal chỗ chờ bằng goal lộ trình: Nav2 có thể báo "succeeded" ngay cho goal mới khi
                #   robot đang đứng ở chỗ chờ. Cancel, đợi xong rồi mới gửi.
                # - Xoá costmap: từ chỗ chờ robot không quét lại được cửa lối đi, vết của người vừa đi qua còn nằm
                #   trong costmap -> "Failed to make progress", lượn vòng ~25 s. yield_decision đã xác nhận người
                #   đi khỏi nên xoá là an toàn (lớp obstacle sẽ đánh dấu lại ngay nếu còn vật cản).
                self.state = 'RESUMING'
                self.t_resume_req = self._now()
                self.cancel_fut = wh.cancel_goal_async() if wh is not None else None
                self.clear_futs = [c.call_async(ClearEntireCostmap.Request()) for c in self.clear_cli
                                   if c.service_is_ready()]
            else:
                self._send_goal()

    def _on_task_status(self, m: String):
        """use_fsm: đo số liệu theo trạng thái FSM (behavior_manager)."""
        st, _, detail = m.data.partition(' | ')
        prev, self.fsm_state = self.fsm_state, st
        if self.t_start is None or self.state in ('DONE', 'FINISHED'):
            return
        if st != prev:
            self.get_logger().info(f'[FSM] {m.data}')
        if st in ('YIELDING', 'BLOCKED'):
            if prev not in ('YIELDING', 'BLOCKED'):
                self.stops += 1
                self.t_paused = self._now()
            if 'tránh sang bên tới' in detail and not self.wait_sent:
                self.wait_sent = True
                self.asides += 1
            self.state = 'PAUSED'
            return
        if prev in ('YIELDING', 'BLOCKED') and self.t_paused is not None:
            self.yield_time += self._now() - self.t_paused
            self.t_paused = None
            self.t_clear = self._now()
            self.wait_sent = False
        if st == 'AVOIDING' and prev != 'AVOIDING':
            self.avoids += 1
        if st == 'IDLE' and prev not in (None, 'IDLE'):
            self.state = 'DONE'
            self._finish(detail.startswith('Hoàn thành'))
            return
        self.state = 'NAVIGATING'

    def _on_avoid_path(self, m: Path):
        """AVOID: chèn điểm lệch làn vào đầu lộ trình còn lại và gửi lại (preempt, robot không dừng)."""
        if not (self.react and self.avoid) or self.state != 'NAVIGATING' or not m.poses:
            return
        if self.decision is None or self.decision.decision != YieldDecision.AVOID:
            return
        hid = self.decision.human_id
        pos = self._robot_pose()
        if hid in self.avoided_ids or pos is None:
            return
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in m.poses]
        if pts == getattr(self, 'last_avoid_pts', None):
            return                       # cùng một lần lệch làn (tracker đổi ID người) -> không gửi lại
        d_exit = math.dist(pos, pts[-1])
        if math.dist(pos, self.route[-1]) < d_exit:
            return                       # đích ở ngay trước, trong vùng lệch làn -> để Nav2 tự xử lý
        self.avoided_ids.add(hid)
        self.last_avoid_pts = pts
        self.avoids += 1
        # waypoint lộ trình nằm trong vùng lệch làn (gần hơn điểm ra) -> bỏ, tránh quay lại
        while self.next_idx < len(self.route) - 1 and math.dist(pos, self.route[self.next_idx]) < d_exit:
            self.next_idx += 1
        self.get_logger().info(f'>>> AVOID: lệch làn tránh người #{hid} qua '
                               + ' -> '.join(f'({x:.2f}, {y:.2f})' for x, y in pts))
        self.goal_handle = None          # goal cũ bị goal mới thay thế (preempt); bỏ qua kết quả của nó
        self.resume_via = pts
        self._send_goal()

    def _on_wait_pose(self, m: PoseStamped):
        if not (self.react and self.wait_aside) or self.state != 'PAUSED' or self.wait_sent:
            return
        if self.goal_handle is None and self.cancel_fut is not None and not self.cancel_fut.done():
            return        # đang huỷ goal cũ: gửi goal mới lúc này Nav2 có thể huỷ luôn cả goal mới
        self.goal_handle = None          # goal lộ trình bị goal chỗ chờ thay thế; bỏ qua kết quả của nó
        self.wait_sent = True
        self.asides += 1
        x, y = m.pose.position.x, m.pose.position.y
        self.get_logger().info(f'>>> tránh sang bên: tới chỗ chờ ({x:.2f}, {y:.2f})')
        goal = NavigateThroughPoses.Goal()
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose = m.pose
        goal.poses.append(ps)

        def _resp(fut):
            gh = fut.result()
            if gh.accepted and self.state == 'PAUSED':
                self.wait_handle = gh

                def _done(_f, gh=gh):
                    if self.wait_handle is gh:
                        self.wait_handle = None      # đã tới chỗ chờ (hoặc thất bại) -> không cần cancel
                gh.get_result_async().add_done_callback(_done)
        self.nav.send_goal_async(goal).add_done_callback(_resp)

    # ---------- tiện ích ----------
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _robot_pose(self):
        try:
            tf = self.tf_buf.lookup_transform('map', 'base_link', Time(), timeout=Duration(seconds=0.05))
            return tf.transform.translation.x, tf.transform.translation.y
        except TransformException:
            return None

    def _pose(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation = quat_from_yaw(yaw)
        return ps

    def _send_goal(self):
        pts = self.route[self.next_idx:]
        if not pts:
            return
        if self.resume_via:
            pts = list(self.resume_via) + pts
        self.resume_via = None
        goal = NavigateThroughPoses.Goal()
        prev = self._robot_pose() or pts[0]
        for (x, y) in pts:
            goal.poses.append(self._pose(x, y, math.atan2(y - prev[1], x - prev[0])))
            prev = (x, y)
        self.state = 'NAVIGATING'
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().error('Nav2 từ chối goal')
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(lambda f, gh=gh: self._on_result(f, gh))

    def _on_result(self, fut, gh):
        if gh is not self.goal_handle:
            return        # kết quả của goal đã bị huỷ (do YIELD)
        status = fut.result().status
        if status == GoalStatus.STATUS_SUCCEEDED and self.state == 'NAVIGATING':
            pos = self._robot_pose()
            if pos is not None and math.dist(pos, self.route[-1]) > 0.5:
                self.get_logger().warn(f'Nav2 báo succeeded nhưng robot còn cách đích {math.dist(pos, self.route[-1]):.2f} m'
                                       ' -> gửi lại')
                self._send_goal()
                return
            self.state = 'DONE'
            self._finish(True)
        elif status == GoalStatus.STATUS_ABORTED and self.state == 'NAVIGATING':
            self.aborts += 1
            if self.backup_dist > 0 and self.backup.wait_for_server(timeout_sec=0.5):
                self.get_logger().warn(f'Nav2 abort (lần {self.aborts}) – lùi {self.backup_dist} m rồi gửi lại')
                g = BackUp.Goal()
                g.target.x, g.speed = self.backup_dist, 0.05
                g.time_allowance.sec = 10
                self.state = 'RECOVERING'

                def _after_backup(_f):
                    if self.state == 'RECOVERING':
                        self.state = 'NAVIGATING'
                        self._send_goal()
                self.backup.send_goal_async(g).add_done_callback(
                    lambda f: f.result().get_result_async().add_done_callback(_after_backup)
                    if f.result().accepted else _after_backup(None))
            else:
                self.get_logger().warn(f'Nav2 abort (lần {self.aborts}) – thử gửi lại')
                self._send_goal()

    def _cancel(self):
        if self.goal_handle is not None:
            gh, self.goal_handle = self.goal_handle, None
            self.cancel_fut = gh.cancel_goal_async()

    # ---------- vòng lặp ----------
    def _tick(self):
        t = self._now()
        if self.state == 'WAIT_FSM':
            self._start()
            return
        if self.state == 'INIT':
            if not self.nav.wait_for_server(timeout_sec=0.0):
                return
            ip = list(self.get_parameter('initial_pose').value)
            if len(ip) == 3:
                m = PoseWithCovarianceStamped()
                m.header.frame_id = 'map'
                m.pose.pose = self._pose(*ip).pose
                m.pose.covariance[0] = m.pose.covariance[7] = 0.05
                m.pose.covariance[35] = 0.03
                self.pub_init.publish(m)
            if self.get_parameter('undock').value and Undock is not None:
                self.undock_cli = ActionClient(self, Undock, '/undock')
                if self.undock_cli.wait_for_server(timeout_sec=5.0):
                    self.state = 'UNDOCKING'
                    self.undock_tries = 0
                    self._send_undock(t)
                    return
            self._start()
            return
        if self.state == 'UNDOCKING' and t - self.t_undock > 30.0:
            # trên sim (máy tải cao) motion_control đôi khi nhận goal undock mà không chạy, không trả kết quả
            if self.undock_tries < 3:
                self.get_logger().warn(f'Undock không xong sau 30 s – gửi lại (lần {self.undock_tries + 1})')
                if self.undock_handle is not None:
                    self.undock_handle.cancel_goal_async()
                self._send_undock(t)
            else:
                self.get_logger().error('Undock thất bại 3 lần – vẫn bắt đầu lộ trình')
                self._start()
        if self.state == 'RESUMING':
            ready = (self.cancel_fut is None or self.cancel_fut.done()) and all(f.done() for f in self.clear_futs)
            if ready and t - self.t_resume_req > 0.3 or t - self.t_resume_req > 3.0:
                self._send_goal()
        if self.state == 'PAUSED' and not self.wait_sent and self.goal_handle is not None and \
                t - self.t_paused > 0.25:
            self._cancel()               # không có chỗ chờ -> dừng tại chỗ
        if self.state in ('NAVIGATING', 'PAUSED', 'RECOVERING', 'RESUMING', 'DONE'):
            pos = self._robot_pose()
            if pos is None:
                return
            # bỏ các waypoint đã đi qua
            while self.next_idx < len(self.route) - 1 and math.dist(pos, self.route[self.next_idx]) < self.passed_dist:
                self.next_idx += 1
            if self.prev_pos is not None and math.dist(pos, self.prev_pos) > 0.004:   # > 4 cm/s
                if self.t_clear is not None:
                    self.resume_delays.append(t - self.t_clear)
                    self.t_clear = None
            self.prev_pos = pos
            src = self.gt or self.tracked
            d_h = math.inf
            if src is not None:
                d_h = min([math.dist(pos, (h.position.x, h.position.y)) for h in src.humans] or [math.inf])
                self.min_dist = min(self.min_dist, d_h)
            dec = self.decision.decision_name if self.decision else ''
            self.rows.append([f'{t - self.t_start:.2f}', f'{pos[0]:.3f}', f'{pos[1]:.3f}', self.state, dec,
                              f'{d_h:.3f}' if math.isfinite(d_h) else ''])
            if self.state != 'DONE' and t - self.t_start > self.timeout:
                self.get_logger().error('Quá thời gian')
                self._cancel()
                if self.use_fsm:
                    self.pub_cmd.publish(HriCommand(intent='cancel', modality='text'))
                self._finish(False)

    def _send_undock(self, t):
        self.undock_tries += 1
        self.t_undock = t
        self.undock_handle = None

        def _resp(f):
            gh = f.result()
            if not gh.accepted:
                return
            self.undock_handle = gh
            gh.get_result_async().add_done_callback(lambda _r: self._start() if self.state == 'UNDOCKING' else None)
        self.undock_cli.send_goal_async(Undock.Goal()).add_done_callback(_resp)
        self.get_logger().info('Undock...')

    def _start(self):
        if self.t_start is not None:
            return                       # đã bắt đầu (kết quả undock đến muộn)
        if self.use_fsm:
            if self.pub_cmd.get_subscription_count() == 0:
                if not getattr(self, '_warned_bm', False):
                    self.get_logger().warn('Chờ behavior_manager (chưa có node nghe /hri/command)...')
                    self._warned_bm = True
                self.state = 'WAIT_FSM'
                return
            self.t_start = self._now()
            cmd = HriCommand()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.intent, cmd.modality = 'go_to', 'text'
            cmd.target = ','.join(f'{v:.3f}' for p in self.route for v in p)
            self.pub_cmd.publish(cmd)
            self.state = 'NAVIGATING'
            self.get_logger().info(f'Bắt đầu lộ trình {self.route} – FSM (behavior_manager) điều khiển')
            return
        self.t_start = self._now()
        self.get_logger().info(f'Bắt đầu lộ trình {self.route} (react_to_yield={self.react})')
        self._send_goal()

    def _finish(self, ok):
        T = self._now() - self.t_start
        if self.state == 'PAUSED' and self.t_paused:
            self.yield_time += self._now() - self.t_paused
        summary = {
            'label': self.label, 'success': ok, 'time_s': round(T, 1),
            'min_human_distance_m': round(self.min_dist, 2) if math.isfinite(self.min_dist) else None,
            'stops': self.stops, 'yield_time_s': round(self.yield_time, 1),
            'resume_delay_s': [round(x, 2) for x in self.resume_delays],
        }
        self.get_logger().info(f'KẾT QUẢ: {summary}')
        self.get_logger().info(f'số lần tránh sang bên: {self.asides}')
        self.get_logger().info(f'số lần lệch làn (AVOID): {self.avoids}')
        out = self.get_parameter('results_dir').value
        if out:
            os.makedirs(out, exist_ok=True)
            stamp = time.strftime('%Y%m%d_%H%M%S')
            with open(os.path.join(out, f'{self.label}_{stamp}.csv'), 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t', 'x', 'y', 'state', 'decision', 'min_human_dist'])
                w.writerows(self.rows)
            with open(os.path.join(out, 'summary.csv'), 'a', newline='') as f:
                w = csv.writer(f)
                if f.tell() == 0:
                    w.writerow(list(summary))
                w.writerow([summary[k] for k in summary])
        self.state = 'FINISHED'
        raise SystemExit(0 if ok else 1)


def main():
    rclpy.init()
    node = YieldTestDriver()
    code = 0
    try:
        rclpy.spin(node)
    except SystemExit as e:
        code = e.code or 0
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    main()

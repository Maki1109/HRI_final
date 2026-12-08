"""Context-Aware Behavior Manager (TL.06) + Task Management & Resuming (TL.07) – lõi không phụ thuộc ROS.

Máy trạng thái điều phối nhiệm vụ của robot theo lệnh người dùng (/hri/command) và quyết định xã hội
(/hri/yield_decision, /hri/yield_wait_pose, /hri/avoid_path). Thực thi qua giao diện `Nav` (node ROS cài bằng Nav2;
unit test cài bằng FakeNav) – nhờ vậy toàn bộ logic, kể cả các cách vá Nav2, kiểm thử được không cần ROS.

Trạng thái:
  IDLE              chờ lệnh
  UNDOCKING         rời dock trước khi bắt đầu nhiệm vụ
  APPROACHING       tiếp cận người gọi (come_here)
  WAITING_TASK      đã tới cạnh người, chờ giao nhiệm vụ
  NAVIGATING        đi theo lộ trình (go_to)
  SEARCHING         tìm kiện: đi tới các điểm quan sát, quay quét (find_package)
  RETURNING         về vị trí nhà (go_home)
  AVOIDING          lệch làn tránh người (AVOID + /hri/avoid_path), không dừng
  YIELDING          nhường đường (YIELD): dừng hoặc đứng tránh sang bên (/hri/yield_wait_pose)
  BLOCKED           nhường quá lâu (BLOCKED): tiếp tục chờ, phát tín hiệu xin nhường đường
  RESUMING          đường đã thông (CLEAR_TO_RESUME): khôi phục nhiệm vụ đang dở
  RECOVERING        Nav2 abort: lùi một đoạn rồi gửi lại
  PAUSED            người dùng ra lệnh stop (resume để tiếp tục)
  REPORTING         đã tìm thấy kiện (hoặc không thấy) – giữ kết quả tới lệnh mới
APPROACHING / NAVIGATING / SEARCHING / RETURNING là các trạng thái "di chuyển cơ sở" (motion): sau AVOIDING /
YIELDING / RESUMING / RECOVERING / PAUSED robot quay về đúng trạng thái cơ sở và phần nhiệm vụ còn lại.

Các cách vá Nav2 (đã kiểm chứng trên sim, xem docs/Huong_dan.md B.8d):
  - YIELD có chỗ chờ: gửi goal chỗ chờ THAY THẾ goal lộ trình (preempt), không cancel trước – Nav2 huỷ luôn goal
    gửi ngay sau cancel. Không có chỗ chờ sau wait_pose_timeout -> cancel (đứng yên).
  - CLEAR sau khi đã tránh sang bên: cancel goal chỗ chờ, xoá costmap, chờ xong (>= resume_min, <= resume_max) rồi
    mới gửi lộ trình; thêm lại waypoint vừa đi qua để Nav2 không chọn đường vòng khác.
  - Nav2 báo succeeded mà robot còn xa đích -> gửi lại. Abort -> lùi backup_dist rồi gửi lại (tối đa max_aborts).
  - Undock không xong sau undock_timeout -> gửi lại (tối đa undock_tries).
  - Đang di chuyển mà robot không nhích trong stall_timeout (Nav2 treo, vd planner "missed deadline" khi máy quá
    tải) -> gửi lại goal (preempt), tính như một lần abort.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

XY = Tuple[float, float]

IDLE, UNDOCKING, APPROACHING, WAITING_TASK, NAVIGATING, SEARCHING, RETURNING = (
    'IDLE', 'UNDOCKING', 'APPROACHING', 'WAITING_TASK', 'NAVIGATING', 'SEARCHING', 'RETURNING')
AVOIDING, YIELDING, BLOCKED, RESUMING, RECOVERING, PAUSED, REPORTING = (
    'AVOIDING', 'YIELDING', 'BLOCKED', 'RESUMING', 'RECOVERING', 'PAUSED', 'REPORTING')
MOTION = (APPROACHING, NAVIGATING, SEARCHING, RETURNING)
ACTIVE = MOTION + (UNDOCKING, AVOIDING, YIELDING, BLOCKED, RESUMING, RECOVERING)

# quyết định từ yield_decision (YieldDecision.decision_name)
D_CONTINUE, D_AVOID, D_SLOW, D_YIELD, D_CLEAR, D_BLOCKED = (
    'CONTINUE', 'AVOID', 'SLOW_DOWN', 'YIELD', 'CLEAR_TO_RESUME', 'BLOCKED')


@dataclass
class FsmParams:
    react_to_yield: bool = True          # false = baseline: bỏ qua mọi quyết định xã hội
    wait_aside: bool = True              # đi tới /hri/yield_wait_pose khi YIELD
    avoid: bool = True                   # lệch làn theo /hri/avoid_path khi AVOID
    avoid_cooldown: float = 4.0          # s, sau một lần lệch làn không nhận lần mới trong chừng này
    avoid_same_radius: float = 1.0       # m, người cách vị trí một người vừa tránh chừng này -> coi là cùng người
    wait_pose_timeout: float = 0.25      # s, YIELD mà chưa có chỗ chờ thì cancel (đứng yên)
    resume_min: float = 0.3              # s, sau CLEAR (đã tránh sang bên): chờ cancel + xoá costmap ít nhất ...
    resume_max: float = 3.0              # s, ... và nhiều nhất chừng này rồi gửi lộ trình
    passed_dist: float = 0.6             # m, coi như đã qua waypoint
    goal_check_dist: float = 0.5         # m, Nav2 báo succeeded mà còn xa đích hơn -> gửi lại
    backup_dist: float = 0.2             # m, lùi khi Nav2 abort
    max_aborts: int = 5
    stall_timeout: float = 30.0          # s, đang di chuyển mà robot không nhích quá stall_dist -> gửi lại goal
    stall_dist: float = 0.1              # m
    undock_timeout: float = 30.0         # s
    undock_tries: int = 3
    approach_distance: float = 1.0       # m, khoảng cách giao tiếp khi tiếp cận người
    approach_clearance: float = 0.35     # m, goal tiếp cận cách vật cản ít nhất
    caller_ignore_radius: float = 1.2    # m, khi APPROACHING bỏ qua quyết định do chính người gọi gây ra
    scan_angle: float = 2 * math.pi      # rad, quay quét tại mỗi điểm quan sát
    home: Tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass
class Viewpoint:
    zone: str
    x: float
    y: float
    yaw: float


@dataclass
class Task:
    kind: str                            # 'approach' | 'find_package' | 'go_to' | 'go_home'
    target: str = ''
    route: List[XY] = field(default_factory=list)     # waypoint còn lại của chặng hiện tại (điểm cuối = đích chặng)
    final_yaw: Optional[float] = None
    person: Optional[XY] = None          # approach: vị trí người gọi
    viewpoints: List[Viewpoint] = field(default_factory=list)
    vp_idx: int = 0
    scanning: bool = False
    found: Optional[Tuple[str, float, float]] = None
    last_passed: Optional[XY] = None     # waypoint vừa đi qua (để quay lại khi tiếp tục sau khi tránh sang bên)


def parse_zones(items: Sequence[str]) -> List[Tuple[str, float, float, float, float]]:
    """'Tên:xmin:ymin:xmax:ymax' (cùng định dạng với web_dashboard)."""
    out = []
    for s in items:
        parts = str(s).split(':')
        if len(parts) == 5:
            try:
                out.append((parts[0], *[float(v) for v in parts[1:]]))
            except ValueError:
                pass
    return out


def zone_of(x: float, y: float, zones) -> str:
    for name, x0, y0, x1, y1 in zones:
        if x0 <= x <= x1 and y0 <= y <= y1:
            return name
    return ''


def parse_viewpoints(items: Sequence[str]) -> List[Viewpoint]:
    """'Khu:x:y:yaw' – điểm quan sát khi tìm kiện."""
    out = []
    for s in items:
        parts = str(s).split(':')
        if len(parts) == 4:
            try:
                out.append(Viewpoint(parts[0], float(parts[1]), float(parts[2]), float(parts[3])))
            except ValueError:
                pass
    return out


def parse_route(text: str, routes: Optional[Dict[str, List[XY]]] = None) -> List[XY]:
    """go_to: tên lộ trình đã khai báo, hoặc 'x1,y1,x2,y2,...'."""
    text = (text or '').strip()
    if routes and text in routes:
        return list(routes[text])
    try:
        v = [float(t) for t in text.replace('[', '').replace(']', '').replace(';', ',').split(',') if t.strip()]
    except ValueError:
        return []
    return [(v[i], v[i + 1]) for i in range(0, len(v) - 1, 2)]


def parse_routes(items: Sequence[str]) -> Dict[str, List[XY]]:
    """'tên:x1,y1,x2,y2,...'."""
    out = {}
    for s in items:
        name, _, rest = str(s).partition(':')
        pts = parse_route(rest)
        if name and pts:
            out[name] = pts
    return out


def simple_approach_goal(person: XY, robot: Optional[XY], grid, p: FsmParams):
    """Goal tiếp cận đơn giản: điểm trên vòng tròn bán kính approach_distance quanh người, ưu tiên phía robot đang
    đứng, phải cách vật cản approach_clearance; robot quay mặt về người. Trả (x, y, yaw) hoặc None.
    (Social Approaching đầy đủ với hàm chi phí – task 3.3 – sẽ thay hàm này.)"""
    px, py = person
    base = math.atan2(robot[1] - py, robot[0] - px) if robot else 0.0
    for r in (p.approach_distance, p.approach_distance + 0.2, p.approach_distance + 0.5):
        for k in sorted(range(-12, 12), key=abs):
            a = base + math.radians(15 * k)
            x, y = px + r * math.cos(a), py + r * math.sin(a)
            if grid is None or grid.distance_to_obstacle(x, y) >= p.approach_clearance:
                return x, y, math.atan2(py - y, px - x)
    return None


class BehaviorFSM:
    """Máy trạng thái. Node ROS gọi các on_*() khi có sự kiện và tick() định kỳ; FSM gọi `nav` để thực thi:
       nav.send_route(token, pts, final_yaw)   NavigateThroughPoses (gửi goal mới = thay thế goal đang chạy)
       nav.cancel()                            huỷ goal điều hướng / spin đang chạy -> on_cancel_done()
       nav.clear_costmaps()                    -> on_clear_done()
       nav.backup(dist) -> on_backup_done()    nav.undock() -> on_undock_done(ok)    nav.spin(angle) -> on_spin_done(ok)
    Kết quả goal: on_nav_result(token, 'succeeded' | 'aborted' | 'canceled'); token cũ (goal đã bị thay thế) bị bỏ qua.
    """

    def __init__(self, nav, params: Optional[FsmParams] = None, status_cb: Optional[Callable[[str], None]] = None,
                 signal_cb: Optional[Callable[[str], None]] = None, log: Optional[Callable[[str], None]] = None,
                 zones=(), viewpoints=(), routes=None, user_xy: Optional[XY] = None):
        self.nav = nav
        self.p = params or FsmParams()
        self.status_cb = status_cb or (lambda s: None)
        self.signal_cb = signal_cb or (lambda s: None)
        self.log = log or (lambda s: None)
        self.zones = list(zones)
        self.viewpoints = list(viewpoints)
        self.routes = routes or {}
        self.user_xy = user_xy
        self.grid = None
        self.state = IDLE
        self.motion = None               # trạng thái di chuyển cơ sở để quay về
        self.task: Optional[Task] = None
        self.detail = 'chờ lệnh'
        self.t = 0.0
        self.pose = None                 # (x, y, yaw)
        self.docked = False
        self.humans: Dict[int, XY] = {}
        self.decision = D_CONTINUE
        self.dec_hid = 0
        # điều hướng
        self.token = 0
        self.goal_token = None           # token của goal mà FSM đang chờ kết quả
        self.goal_active = False
        self.spinning = False
        self.cancel_pending = False
        self.clear_pending = False
        # nhường đường
        self.t_yield = None
        self.wait_sent = False
        self.wait_done = False
        self.t_resume_req = None
        self.resume_via: Optional[XY] = None
        # lệch làn
        self.avoided: set = set()
        self.avoided_at: List[XY] = []   # vị trí người lúc tránh (tracker đổi ID vẫn nhận ra)
        self.last_avoid = None
        self.t_avoid = -1e9
        # phục hồi
        self.aborts = 0
        self.t_undock = None
        self.undock_n = 0
        self.paused_from = None
        self.stall_ref = None            # (t, x, y) mốc để phát hiện robot đứng yên khi đang di chuyển
        # thống kê
        self.stats = {'yields': 0, 'asides': 0, 'avoids': 0, 'aborts': 0}
        self._emit()

    # ------------------------------------------------------------------ tiện ích
    def _set(self, state, detail=None):
        changed = state != self.state or (detail is not None and detail != self.detail)
        if state != self.state:
            self.log(f'{self.state} -> {state}' + (f': {detail}' if detail else ''))
        self.state = state
        if detail is not None:
            self.detail = detail
        if changed:
            self._emit()

    def _emit(self):
        self.status_cb(f'{self.state} | {self.detail}')

    @property
    def status(self):
        return f'{self.state} | {self.detail}'

    def _robot_xy(self) -> Optional[XY]:
        return (self.pose[0], self.pose[1]) if self.pose else None

    def _send_leg(self, prefix: Sequence[XY] = (), via: Optional[XY] = None):
        pts = list(prefix) + ([via] if via is not None else []) + list(self.task.route)
        if not pts:
            return
        self.token += 1
        self.goal_token = self.token
        self.goal_active = True
        self.stall_ref = None
        self.nav.send_route(self.token, pts, self.task.final_yaw)

    def _cancel_all(self):
        if self.goal_active or self.spinning:
            self.cancel_pending = True
            self.nav.cancel()
        self.goal_active = False
        self.spinning = False
        self.goal_token = None

    def _ignored(self, hid) -> bool:
        """Khi tiếp cận người gọi: người gọi (và người đứng sát họ) không phải là xung đột cần tránh/nhường."""
        if self.state != APPROACHING and self.motion != APPROACHING:
            return False
        t = self.task
        h = self.humans.get(hid)
        return t is not None and t.person is not None and h is not None and \
            math.dist(h, t.person) <= self.p.caller_ignore_radius

    def _motion_detail(self):
        t = self.task
        if t is None:
            return ''
        if t.kind == 'find_package':
            if t.vp_idx < len(t.viewpoints):
                vp = t.viewpoints[t.vp_idx]
                act = 'quét' if t.scanning else 'tới điểm quan sát'
                return f'tìm {t.target}: {act} {t.vp_idx + 1}/{len(t.viewpoints)} ({vp.zone})'
            return f'tìm {t.target}'
        if t.kind == 'approach':
            return 'tiếp cận người dùng'
        if t.kind == 'go_home':
            return 'về vị trí nhà'
        return f'đi theo lộ trình, còn {len(t.route)} điểm'

    # ------------------------------------------------------------------ lệnh người dùng
    def on_command(self, intent: str, target: str = '', caller: Optional[XY] = None):
        intent = (intent or '').strip().lower()
        if intent == 'stop':
            if self.state in ACTIVE:
                self.paused_from = self.motion
                self._cancel_all()
                self._set(PAUSED, f'dừng theo lệnh – nói "tiếp tục" để {self._motion_detail() or "đi tiếp"}')
            return
        if intent == 'resume':
            if self.state == PAUSED and self.task is not None:
                self.motion = self.paused_from
                self._continue_task('tiếp tục theo lệnh')
            elif self.state in (YIELDING, BLOCKED):
                self._resume('người dùng cho đi tiếp')
            return
        if intent == 'cancel':
            self._cancel_all()
            self.task = None
            self.motion = None
            self._set(IDLE, 'đã huỷ nhiệm vụ')
            return
        if intent == 'confirm':
            if self.state == WAITING_TASK:
                self._set(WAITING_TASK, 'đã xác nhận – chờ nhiệm vụ')
            return
        task = None
        if intent == 'come_here':
            person = caller or self.user_xy
            if person is None:
                self._set(self.state, 'không biết vị trí người gọi')
                return
            task = Task('approach', person=tuple(person))
        elif intent == 'find_package':
            if not self.viewpoints:
                self._set(self.state, 'chưa khai báo điểm quan sát (search_viewpoints)')
                return
            task = Task('find_package', target=target or '', viewpoints=list(self.viewpoints))
        elif intent == 'go_home':
            hx, hy, hyaw = self.p.home
            task = Task('go_home', route=[(hx, hy)], final_yaw=hyaw)
        elif intent == 'go_to':
            route = parse_route(target, self.routes)
            if not route:
                self._set(self.state, f'lộ trình không hợp lệ: "{target}"')
                return
            task = Task('go_to', target=target, route=route)
        else:
            return
        self.start_task(task)

    def start_task(self, task: Task):
        self.task = task
        self.aborts = 0
        self.avoided.clear()
        self.avoided_at.clear()
        self.last_avoid = None
        self.t_avoid = -1e9
        self.signal_cb('ack')
        if self.spinning:                # spin chạy trên action server khác: huỷ rồi gửi goal ngay được
            self.nav.cancel()
            self.spinning = False
        if self.docked:
            self.undock_n = 0
            self._set(UNDOCKING, 'rời dock')
            self._send_undock()
            return
        self._begin_task()

    def _begin_task(self):
        t = self.task
        if t.kind == 'approach':
            g = simple_approach_goal(t.person, self._robot_xy(), self.grid, self.p)
            if g is None:
                self._finish('FAILED', 'không tìm được chỗ đứng cạnh người gọi')
                return
            t.route, t.final_yaw = [(g[0], g[1])], g[2]
            self.motion = APPROACHING
        elif t.kind == 'find_package':
            self.motion = SEARCHING
            self._go_viewpoint()
            return
        elif t.kind == 'go_home':
            self.motion = RETURNING
        else:
            self.motion = NAVIGATING
        self._send_leg()                 # gửi đè (preempt) nếu đang có goal – không cancel trước
        self._set(self.motion, self._motion_detail())

    def _go_viewpoint(self):
        t = self.task
        vp = t.viewpoints[t.vp_idx]
        t.route, t.final_yaw, t.scanning = [(vp.x, vp.y)], vp.yaw, False
        t.last_passed = None
        self._send_leg()
        self._set(SEARCHING, self._motion_detail())

    def _finish(self, state, detail):
        """Kết thúc nhiệm vụ: IDLE (xong), REPORTING (giữ kết quả tìm kiện tới lệnh mới) hoặc 'FAILED' (-> IDLE)."""
        self._cancel_all()
        self.motion = None
        if state == REPORTING:
            self._set(REPORTING, detail)
            return
        self.task = None
        self._set(IDLE, f'THẤT BẠI: {detail}' if state == 'FAILED' else detail)

    # ------------------------------------------------------------------ quyết định xã hội
    def on_humans(self, humans: Sequence[Tuple[int, float, float]]):
        self.humans = {int(i): (x, y) for i, x, y in humans}

    def on_decision(self, name: str, human_id: int = 0):
        self.decision, self.dec_hid = name, human_id
        if not self.p.react_to_yield:
            return
        if self.state in MOTION or self.state == AVOIDING:
            if self._ignored(human_id) or (self.task is not None and self.task.scanning):
                return                   # người gọi khi tiếp cận; đang quay quét tại chỗ (không có lộ trình)
            if name in (D_YIELD, D_BLOCKED):
                self._enter_yield()
            elif self.state == AVOIDING and name == D_CONTINUE:
                self._set(self.motion, self._motion_detail())
        elif self.state in (YIELDING, BLOCKED):
            if name == D_BLOCKED and self.state == YIELDING:
                self.signal_cb('blocked')
                self._set(BLOCKED, 'bị chặn lâu – xin nhường đường, vẫn chờ')
            elif name == D_CLEAR:
                self._resume('lối đi đã thông')

    def _enter_yield(self):
        self.stats['yields'] += 1
        self.t_yield = self.t
        self.wait_sent = self.wait_done = False
        self.signal_cb('yield')
        if not self.p.wait_aside:
            self._cancel_all()
        self._set(YIELDING, 'nhường đường – dừng chờ người đi qua')

    def on_wait_pose(self, x: float, y: float, yaw: float):
        if not (self.p.react_to_yield and self.p.wait_aside) or self.state != YIELDING or self.wait_sent:
            return
        if not self.goal_active and self.cancel_pending:
            return                       # đang huỷ goal cũ: gửi goal mới lúc này Nav2 có thể huỷ luôn
        self.wait_sent = True
        self.stats['asides'] += 1
        self.token += 1
        self.goal_token = self.token     # goal lộ trình bị goal chỗ chờ thay thế
        self.goal_active = True
        self.nav.send_route(self.token, [(x, y)], yaw)
        self._set(YIELDING, f'nhường đường – tránh sang bên tới ({x:.2f}, {y:.2f})')

    def _resume(self, why):
        t = self.task
        if t is None:
            self._set(IDLE, 'chờ lệnh')
            return
        self.signal_cb('resume')
        if t.found is not None:
            self._report_found()
            return
        if self.wait_sent:
            # quay lại qua waypoint vừa đi qua (thường là cửa hành lang), không về đúng điểm nhường (vết người)
            self.resume_via = t.last_passed
            self.t_resume_req = self.t
            if self.goal_active and not self.wait_done:
                self._cancel_all()
            else:
                self.goal_active = False
            self.clear_pending = True
            self.nav.clear_costmaps()
            self._set(RESUMING, f'{why} – quay lại lộ trình')
        else:
            self._continue_task(why)

    def _continue_task(self, why):
        t = self.task
        if self.motion is None:          # bị dừng trước khi kịp bắt đầu (vd lúc rời dock)
            self._begin_task()
            return
        if t.kind == 'find_package' and t.scanning:
            self.spinning = True
            self.nav.spin(self.p.scan_angle)
        else:
            self._send_leg(via=self.resume_via)
        self.resume_via = None
        self._set(self.motion, f'{self._motion_detail()} ({why})')

    def on_avoid_path(self, pts: Sequence[XY]):
        pts = [tuple(p) for p in pts]
        if not (self.p.react_to_yield and self.p.avoid) or not pts or self.task is None:
            return
        if self.state not in MOTION and self.state != AVOIDING:
            return
        if self.decision != D_AVOID or self.dec_hid in self.avoided or pts == self.last_avoid:
            return
        if self.t - self.t_avoid < self.p.avoid_cooldown:
            return
        hpos = self.humans.get(self.dec_hid)
        if hpos is None:
            return                       # không rõ người gây xung đột (human_id 0 khi xung đột vừa mất) -> bỏ qua
        if any(math.dist(hpos, a) < self.p.avoid_same_radius for a in self.avoided_at):
            return                       # cùng người (đứng yên) nhưng tracker đã đổi ID
        if self._ignored(self.dec_hid) or (self.task.kind == 'find_package' and self.task.scanning):
            return
        pos = self._robot_xy()
        if pos is None or not self.task.route:
            return
        d_exit = math.dist(pos, pts[-1])
        if math.dist(pos, self.task.route[-1]) < d_exit:
            return                       # đích ở ngay trong vùng lệch làn -> để Nav2 tự xử lý
        while len(self.task.route) > 1 and math.dist(pos, self.task.route[0]) < d_exit:
            self.task.last_passed = self.task.route.pop(0)
        self.avoided.add(self.dec_hid)
        self.avoided_at.append(hpos)
        self.last_avoid = pts
        self.t_avoid = self.t
        self.stats['avoids'] += 1
        self._send_leg(prefix=pts)       # preempt, không dừng
        self._set(AVOIDING, f'lệch làn tránh người #{self.dec_hid} qua '
                  + ' -> '.join(f'({x:.2f}, {y:.2f})' for x, y in pts))

    # ------------------------------------------------------------------ kiện hàng
    def on_package(self, label: str, x: float, y: float):
        t = self.task
        if t is None or t.kind != 'find_package' or t.found is not None:
            return
        if t.target and t.target.lower() not in (label or '').lower():
            return
        t.found = (label, x, y)
        if self.state in (SEARCHING, AVOIDING):
            self._report_found()
        # đang nhường đường / tạm dừng: ghi nhận, báo cáo khi đường thông

    def _report_found(self):
        label, x, y = self.task.found
        zone = zone_of(x, y, self.zones) or 'khu vực chưa đặt tên'
        self.signal_cb('found')
        self._finish(REPORTING, f'Package found in {zone}: {label} tại ({x:.2f}, {y:.2f})')

    # ------------------------------------------------------------------ kết quả từ Nav
    def on_nav_result(self, token: int, status: str):
        if token != self.goal_token:
            return                       # goal đã bị thay thế / huỷ
        self.goal_active = False
        self.goal_token = None
        if self.state in (YIELDING, BLOCKED):
            self.wait_done = True        # đã tới chỗ chờ (hoặc goal chỗ chờ thất bại) – đứng chờ
            return
        if self.state not in MOTION and self.state != AVOIDING:
            return
        if status == 'succeeded':
            pos = self._robot_xy()
            end = self.task.route[-1] if self.task.route else None
            if pos is not None and end is not None and math.dist(pos, end) > self.p.goal_check_dist:
                self.log(f'Nav2 báo succeeded nhưng còn cách đích {math.dist(pos, end):.2f} m -> gửi lại')
                self._send_leg()
                return
            self._leg_done()
        elif status == 'aborted':
            self.aborts += 1
            self.stats['aborts'] += 1
            if self.aborts > self.p.max_aborts:
                self._finish('FAILED', f'Nav2 thất bại {self.aborts} lần')
                return
            self._set(RECOVERING, f'Nav2 abort (lần {self.aborts}) – lùi {self.p.backup_dist} m rồi thử lại')
            self.nav.backup(self.p.backup_dist)

    def on_backup_done(self):
        if self.state == RECOVERING and self.task is not None:
            self._send_leg()
            self._set(self.motion, self._motion_detail())

    def _leg_done(self):
        t = self.task
        if t.kind == 'approach':
            self.signal_cb('arrived')
            self.motion = None
            self._set(WAITING_TASK, 'đã tới cạnh người dùng – chờ nhiệm vụ')
        elif t.kind == 'find_package':
            t.scanning = True
            self.spinning = True
            self.nav.spin(self.p.scan_angle)
            self._set(SEARCHING, self._motion_detail())
        else:
            what = 'về nhà' if t.kind == 'go_home' else 'đi tới đích'
            self._finish(IDLE, f'Hoàn thành: {what}')

    def on_spin_done(self, ok: bool = True):
        if not self.spinning:
            return
        self.spinning = False
        t = self.task
        if self.state != SEARCHING or t is None or t.kind != 'find_package':
            return
        t.vp_idx += 1
        if t.vp_idx < len(t.viewpoints):
            self._go_viewpoint()
        else:
            self._finish(REPORTING, f'Không tìm thấy {t.target or "kiện hàng"} sau {len(t.viewpoints)} điểm quan sát')

    def on_cancel_done(self):
        self.cancel_pending = False

    def on_clear_done(self):
        self.clear_pending = False

    # ------------------------------------------------------------------ dock
    def set_docked(self, docked: bool):
        self.docked = bool(docked)

    def _send_undock(self):
        self.undock_n += 1
        self.t_undock = self.t
        self.nav.undock()

    def on_undock_done(self, ok: bool = True):
        if self.state != UNDOCKING:
            return
        self.docked = False
        self._begin_task()

    # ------------------------------------------------------------------ chu kỳ
    def _check_stall(self, t):
        moving = (self.state in MOTION or self.state == AVOIDING) and self.goal_active and not self.spinning
        if not moving or self.pose is None:
            self.stall_ref = None
            return
        if self.stall_ref is None or math.dist(self.pose[:2], self.stall_ref[1:]) > self.p.stall_dist:
            self.stall_ref = (t, self.pose[0], self.pose[1])
            return
        if t - self.stall_ref[0] > self.p.stall_timeout:
            self.aborts += 1
            self.stats['aborts'] += 1
            if self.aborts > self.p.max_aborts:
                self._finish('FAILED', f'robot không di chuyển, đã thử lại {self.aborts - 1} lần')
                return
            self.log(f'Robot không di chuyển {self.p.stall_timeout:.0f} s – gửi lại goal (lần {self.aborts})')
            self._send_leg()

    def tick(self, t: float, pose: Optional[Tuple[float, float, float]]):
        self.t = t
        if pose is not None:
            self.pose = pose
        if self.state == UNDOCKING and t - self.t_undock > self.p.undock_timeout:
            if self.undock_n < self.p.undock_tries:
                self.log(f'Undock không xong sau {self.p.undock_timeout:.0f} s – gửi lại (lần {self.undock_n + 1})')
                self._send_undock()
            else:
                self.log('Undock thất bại – vẫn bắt đầu nhiệm vụ')
                self.docked = False
                self._begin_task()
        if self.state == YIELDING and not self.wait_sent and self.goal_active and \
                t - self.t_yield > self.p.wait_pose_timeout:
            self._cancel_all()           # không có chỗ chờ -> đứng yên tại chỗ
        if self.state == RESUMING:
            ready = not self.cancel_pending and not self.clear_pending
            if (ready and t - self.t_resume_req >= self.p.resume_min) or t - self.t_resume_req > self.p.resume_max:
                self.cancel_pending = self.clear_pending = False
                self._continue_task('lối đi đã thông')
        self._check_stall(t)
        # bỏ các waypoint đã đi qua (giữ đích chặng)
        t_ = self.task
        if t_ is not None and self.pose is not None and (self.state in MOTION or self.state == AVOIDING):
            while len(t_.route) > 1 and math.dist(self.pose[:2], t_.route[0]) < self.p.passed_dist:
                t_.last_passed = t_.route.pop(0)

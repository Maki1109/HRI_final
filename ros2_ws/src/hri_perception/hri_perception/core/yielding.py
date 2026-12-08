"""Social Yielding & Avoidance (P4) – không phụ thuộc ROS.

P4.1 Human Motion Prediction  : mô hình vận tốc không đổi  p̂_h(t+Δt) = p_h(t) + v_h(t)·Δt
P4.2 Social Conflict Detection: (a) TTCA giải tích cho hai chuyển động thẳng đều;
                                (b) TTCA theo đường đi: robot đi dọc global plan với tốc độ danh định, người đi
                                    thẳng đều -> khoảng cách nhỏ nhất d_min và thời điểm t* trong horizon;
                                (c) kiểm tra đi vòng: tại điểm xung đột đo khoảng trống hai bên người trên bản đồ.
P4.3 Yielding Decision Policy : luật ưu tiên (an toàn trước) + máy trạng thái có hysteresis:
      - tăng mức thận trọng (CONTINUE < AVOID < SLOW_DOWN < YIELD) thì đổi ngay;
      - giảm mức thì phải giữ ý định mới >= min_dwell giây;
      - rời YIELD/BLOCKED chỉ khi thông thoáng liên tục clear_time giây -> CLEAR_TO_RESUME (giữ resume_hold giây);
      - YIELD quá blocked_timeout giây -> BLOCKED;
      - ngưỡng khoảng cách xung đột có độ trễ (conflict_hysteresis) cho người đang gây xung đột.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

CONTINUE, AVOID, SLOW_DOWN, YIELD, CLEAR_TO_RESUME, BLOCKED = range(6)
NAMES = ['CONTINUE', 'AVOID', 'SLOW_DOWN', 'YIELD', 'CLEAR_TO_RESUME', 'BLOCKED']
SEVERITY = {CONTINUE: 0, CLEAR_TO_RESUME: 0, AVOID: 1, SLOW_DOWN: 2, YIELD: 3, BLOCKED: 3}


@dataclass
class YieldParams:
    horizon: float = 6.0                 # s, cửa sổ dự đoán
    dt: float = 0.1                      # s, bước lấy mẫu
    nominal_speed: float = 0.26          # m/s, tốc độ robot dọc đường đi (max_vel_x của Nav2 TurtleBot 4)
    conflict_distance: float = 1.2       # m, d_min nhỏ hơn -> xung đột
    conflict_hysteresis: float = 0.3     # m, người đang xung đột phải ra xa conflict_distance + hyst mới hết
    stop_distance: float = 0.7           # m, người ở phía trước gần hơn -> YIELD ngay
    yield_distance: float = 2.5          # m, xung đột không đi vòng được và gần hơn -> YIELD (xa hơn: SLOW_DOWN)
    yield_ttca: float = 6.0              # s, hoặc t* nhỏ hơn -> YIELD
    reassess_distance: float = 3.0       # m, người đổi hướng trong bán kính này -> SLOW_DOWN (đánh giá lại)
    passing_distance: float = 0.5        # m, khoảng cách xã hội tối thiểu từ tâm người tới mép robot khi đi vòng
    robot_width: float = 0.36            # m
    wall_margin: float = 0.08            # m, chừa với tường khi đi vòng
    standing_speed: float = 0.15         # m/s, người chậm hơn coi là đứng yên (chắn đường)
    front_half_angle: float = math.radians(110)   # người ngoài nón phía trước và không tiến lại -> bỏ qua
    direction_change_angle: float = math.radians(60)
    direction_change_window: float = 1.0          # s
    direction_change_memory: float = 2.0          # s, giữ cờ "vừa đổi hướng"
    min_heading_speed: float = 0.3                # m/s, chỉ xét đổi hướng khi người đi đủ nhanh
    direction_change_samples: int = 3             # số mẫu liên tiếp cùng hướng cần có trước và sau khi rẽ
    min_dwell: float = 1.0               # s
    clear_time: float = 2.0              # s
    resume_hold: float = 1.5             # s
    # Khi đang YIELD robot đứng yên: chưa CLEAR nếu còn người tiến về VỊ TRÍ HIỆN TẠI của robot (không phụ thuộc
    # /plan – plan cũ/nhiễu định vị từng làm xung đột "tắt" vài giây trong khi người vẫn đang đi tới).
    hold_distance: float = 3.0           # m, chỉ xét người trong bán kính này
    hold_closing_speed: float = 0.1      # m/s, tốc độ tiến lại tối thiểu để coi là "đang đi tới"
    # Đứng tránh sang bên khi YIELD vì người đang đi tới: chọn chỗ chờ gần đó, xa quỹ đạo dự đoán của người
    wait_aside: bool = True
    wait_radius_min: float = 0.4         # m, khoảng cách di chuyển tới chỗ chờ
    wait_radius_max: float = 1.0
    wait_wall_clearance: float = 0.35    # m, chỗ chờ phải cách tường (tâm robot) ít nhất
    wait_path_clearance: float = 0.22    # m, đoạn đường tới chỗ chờ cách tường ít nhất
    wait_person_clearance: float = 1.0   # m, chỗ chờ cách MỌI người (cả người đứng yên) ít nhất
    wait_min_human_dist: float = 1.5     # m, chỉ tránh sang bên khi mọi người còn xa hơn (nhường có kế hoạch);
                                         # người đã sát robot (dừng khẩn cấp) -> đứng yên, không di chuyển cạnh người
    wait_min_gain: float = 0.3           # m, chỉ di chuyển nếu khoảng cách tới quỹ đạo người tăng ít nhất
    wait_target_clearance: float = 1.5   # m, đủ xa rồi thì ưu tiên chỗ gần hơn
    wait_search_time: float = 2.0        # s, sau khi vào YIELD còn tìm chỗ chờ nếu lần đầu chưa thấy
    wait_heading_unc: float = math.radians(12)    # sai số hướng đi của người khi dự đoán xa
    wait_lateral_unc_max: float = 0.35            # m, trần của độ bất định ngang
    passage_snap_clearance: float = 0.8           # m, người cách tường ít hơn -> coi là đang trong lối hẹp
    passage_snap_angle: float = math.radians(20)  # tìm trục lối đi trong ± góc này quanh hướng vận tốc
    # AVOID -> lệch làn: hai điểm (trước / sau chỗ gặp người) lệch ngang về phía khe rộng hơn để Nav2 đi vòng,
    # không phải dừng. FSM chèn chúng vào lộ trình (/hri/avoid_path)
    avoid: bool = True
    avoid_separation: float = 1.0        # m, khoảng cách ngang tâm-tâm muốn có khi đi ngang qua người
    avoid_wall_clearance: float = 0.4    # m, điểm lệch làn cách tường ít nhất (tâm robot)
    avoid_min_ahead: float = 0.8         # m, chỗ gặp gần hơn (dọc đường đi) -> không kịp lệch làn
    avoid_span: float = 0.6              # m, điểm vào / ra làn cách chỗ gặp dọc đường đi
    avoid_min_shift: float = 0.15        # m, cần lệch ít hơn -> không cần lệch
    avoid_keep_right: float = 0.1        # m, ưu tiên vòng bên phải nếu khoảng cách đạt được kém không quá chừng này
    # Người bị che khuất khi đang nhường (vd robot đã tránh sang bên, góc tường che hành lang): giữ "bóng ma" dự
    # đoán vận tốc không đổi, để mất dấu không bị hiểu là đường đã thông
    ghost_max: float = 8.0               # s, giữ tối đa
    ghost_match: float = 1.0             # m, track thật gần vị trí dự đoán -> coi là thấy lại
    ghost_visible_range: float = 4.0     # m, vị trí dự đoán trong tầm nhìn (không bị tường che) mà ...
    ghost_visible_grace: float = 2.5     # s, ... vẫn không thấy quá chừng này -> bỏ bóng ma (tracker có thể
                                         # mất dấu 1–2 s khi định vị nhiễu)
    blocked_timeout: float = 20.0        # s
    slow_speed: float = 0.12             # m/s cho SLOW_DOWN
    assume_bypass_without_map: bool = False
    path_lookahead: float = 0.0          # m, 0 = horizon*nominal_speed + 1


@dataclass
class Human:
    id: int
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)


@dataclass
class RobotState:
    x: float
    y: float
    yaw: float
    vx: float = 0.0          # vận tốc trong frame map
    vy: float = 0.0


@dataclass
class Conflict:
    human: Human
    t_star: float            # thời điểm gần nhất (s) theo đường đi
    d_min: float
    d_now: float
    in_front: bool
    approaching: bool
    gap: float = -1.0        # khe trống lớn nhất bên cạnh người (m), -1 nếu không tính được
    bypass_ok: Optional[bool] = None
    conflict_point: Tuple[float, float] = (0.0, 0.0)
    ttca_linear: float = -1.0
    pass_point: Optional[Tuple[float, float, float]] = None   # điểm trên path ngang chỗ người (x, y, hướng)
    pass_s: float = -1.0                 # quãng đường dọc path từ robot tới pass_point (-1: không theo path)


@dataclass
class Decision:
    decision: int
    reason: str
    human_id: int = 0
    ttca: float = -1.0
    min_distance: float = -1.0
    current_distance: float = -1.0
    free_width: float = -1.0
    speed_limit: float = -1.0
    state_duration: float = 0.0
    wait_pose: Optional[Tuple[float, float]] = None   # chỗ đứng chờ tránh sang bên (frame map), None = đứng yên
    avoid_path: Optional[List[Tuple[float, float]]] = None   # AVOID: điểm lệch làn (vào, ra) để chèn vào lộ trình

    @property
    def name(self):
        return NAMES[self.decision]


# ------------------------------------------------------------------ P4.1 / P4.2 hình học

def predict_cv(x, y, vx, vy, dt):
    """P4.1: mô hình vận tốc không đổi."""
    return x + vx * dt, y + vy * dt


def analytic_ttca(pr, vr, ph, vh):
    """TTCA cho hai chuyển động thẳng đều. Trả về (t*, d_min) với t* >= 0.
    Δp = p_r - p_h, Δv = v_r - v_h;  t* = -(Δp·Δv)/|Δv|²;  d_min = |Δp + Δv t*|."""
    dpx, dpy = pr[0] - ph[0], pr[1] - ph[1]
    dvx, dvy = vr[0] - vh[0], vr[1] - vh[1]
    dv2 = dvx * dvx + dvy * dvy
    if dv2 < 1e-9:
        return 0.0, math.hypot(dpx, dpy)
    t = max(0.0, -(dpx * dvx + dpy * dvy) / dv2)
    return t, math.hypot(dpx + dvx * t, dpy + dvy * t)


def remaining_path(path: Sequence[Tuple[float, float]], robot: RobotState, max_len: float):
    """Phần đường đi phía trước robot: bắt đầu từ điểm gần robot nhất, cắt ở max_len mét."""
    if not path:
        return []
    k0 = min(range(len(path)), key=lambda k: (path[k][0] - robot.x) ** 2 + (path[k][1] - robot.y) ** 2)
    out = [(robot.x, robot.y)]
    L = 0.0
    for k in range(k0, len(path)):
        p = path[k]
        d = math.dist(out[-1], p)
        if d < 1e-6:
            continue
        if L + d > max_len:
            r = (max_len - L) / d
            out.append((out[-1][0] + r * (p[0] - out[-1][0]), out[-1][1] + r * (p[1] - out[-1][1])))
            break
        out.append(p)
        L += d
    return out


def point_along(path, s):
    """Điểm và hướng tại quãng đường s dọc polyline (dừng ở cuối)."""
    if len(path) == 1:
        return path[0][0], path[0][1], 0.0
    acc = 0.0
    for a, b in zip(path[:-1], path[1:]):
        d = math.dist(a, b)
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        if acc + d >= s:
            r = (s - acc) / d if d > 0 else 0.0
            return a[0] + r * (b[0] - a[0]), a[1] + r * (b[1] - a[1]), heading
        acc += d
    a, b = path[-2], path[-1]
    return b[0], b[1], math.atan2(b[1] - a[1], b[0] - a[0])


def robot_trajectory(robot: RobotState, path, p: YieldParams):
    """Dãy (t, x, y, heading) robot dự kiến: dọc path với tốc độ danh định, hoặc thẳng đều nếu không có path."""
    n = int(round(p.horizon / p.dt)) + 1
    traj = []
    if path and len(path) >= 2:
        for k in range(n):
            t = k * p.dt
            x, y, h = point_along(path, p.nominal_speed * t)
            traj.append((t, x, y, h))
    else:
        h = robot.yaw
        for k in range(n):
            t = k * p.dt
            traj.append((t, robot.x + robot.vx * t, robot.y + robot.vy * t, h))
    return traj


def line_of_sight(grid, a, b) -> bool:
    """True nếu đoạn a-b không cắt vật cản tĩnh (dùng để bỏ qua người ở hành lang bên kia tường)."""
    if grid is None:
        return True
    d = math.dist(a, b)
    n = max(2, int(d / (grid.res * 0.5)))
    for k in range(1, n):
        r = k / n
        if grid.is_obstacle(a[0] + r * (b[0] - a[0]), a[1] + r * (b[1] - a[1])):
            return False
    return True


def _seg_point_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    u = 0.0 if L2 < 1e-12 else min(max(((px - ax) * dx + (py - ay) * dy) / L2, 0.0), 1.0)
    return math.hypot(px - ax - u * dx, py - ay - u * dy)


def _human_clearance(x, y, humans, p: YieldParams, reach=0.0):
    """Khoảng cách nhỏ nhất từ (x,y) tới quỹ đạo dự đoán (vận tốc không đổi) của các người. Tia dự đoán dài
    ít nhất speed*horizon và ít nhất tới quá robot `reach` m (người còn đi tiếp sau khi qua chỗ robot)."""
    out = math.inf
    for h in humans:
        sp = h.speed
        L = max(sp * p.horizon, reach)
        if sp < 1e-6:
            out = min(out, math.hypot(x - h.x, y - h.y))
            continue
        # "ống" quanh trục dự đoán, nửa bề rộng tăng theo sai số hướng nhưng có trần (người đi theo lối đi)
        ux, uy = h.vx / sp, h.vy / sp
        sproj = min(max((x - h.x) * ux + (y - h.y) * uy, 0.0), L)
        d_axis = math.hypot(x - h.x - ux * sproj, y - h.y - uy * sproj)
        half = min(sproj * math.tan(p.wait_heading_unc), p.wait_lateral_unc_max)
        out = min(out, max(0.0, d_axis - half))
    return out


def _snap_heading_to_passage(h: Human, grid, p: YieldParams) -> Human:
    """Người đang trong lối hẹp (gần tường) thì sẽ đi theo trục lối đi: thay hướng vận tốc (nhiễu vài độ, dự
    đoán xa lệch cả mét) bằng hướng giữ xa tường nhất trong 2 m tới, tìm trong ±passage_snap_angle."""
    if grid.distance_to_obstacle(h.x, h.y) > p.passage_snap_clearance:
        return h
    th0 = math.atan2(h.vy, h.vx)
    best, best_r = th0, -1.0
    n = int(math.degrees(p.passage_snap_angle) / 2)
    for k in sorted(range(-n, n + 1), key=abs):          # hoà thì giữ hướng gần th0 nhất
        th = th0 + math.radians(2 * k)
        # khoảng cách tới tường nhỏ nhất dọc 2 m tới: trục lối đi giữ được lớn nhất, hướng chéo sẽ sát tường
        r = min(grid.distance_to_obstacle(h.x + math.cos(th) * d, h.y + math.sin(th) * d)
                for d in (0.25 * i for i in range(1, 9)))
        if r > best_r + 0.03:
            best, best_r = th, r
    sp = h.speed
    return Human(h.id, h.x, h.y, sp * math.cos(best), sp * math.sin(best))


def find_wait_spot(robot: RobotState, humans: Sequence[Human], grid, p: YieldParams):
    """Chỗ đứng chờ khi nhường đường: điểm trong vành [wait_radius_min, wait_radius_max] quanh robot, cách tường đủ,
    đi thẳng tới được, và xa quỹ đạo dự đoán của người hơn chỗ hiện tại ít nhất wait_min_gain. Trên đường đi tới
    robot không được lại gần quỹ đạo người hơn hiện tại (không "cắt mặt" người). Trả (x, y, clearance) hoặc None.
    Không có bản đồ / không có người đang đi -> None (đứng yên tại chỗ)."""
    movers = [h for h in humans if h.speed >= p.standing_speed]
    if grid is None or not movers:
        return None
    if any(math.hypot(h.x - robot.x, h.y - robot.y) < p.wait_min_human_dist for h in humans):
        return None
    movers = [_snap_heading_to_passage(h, grid, p) for h in movers]
    reach = max(math.hypot(h.x - robot.x, h.y - robot.y) for h in movers) + p.wait_radius_max + 2.0
    hc = lambda x, y: _human_clearance(x, y, movers, p, reach)   # noqa: E731
    c0 = hc(robot.x, robot.y)
    best, best_score = None, -math.inf
    nr = max(1, int(round((p.wait_radius_max - p.wait_radius_min) / 0.1)))
    for k in range(nr + 1):
        r = p.wait_radius_min + k * (p.wait_radius_max - p.wait_radius_min) / nr
        for a in range(0, 360, 15):
            th = math.radians(a)
            x, y = robot.x + r * math.cos(th), robot.y + r * math.sin(th)
            if grid.distance_to_obstacle(x, y) < p.wait_wall_clearance:
                continue
            if any(math.hypot(h.x - x, h.y - y) < p.wait_person_clearance for h in humans):
                continue
            c = hc(x, y)
            if c < c0 + p.wait_min_gain:
                continue
            ok = True
            n = max(2, int(r / 0.05))
            for j in range(1, n):
                u = j / n
                qx, qy = robot.x + u * (x - robot.x), robot.y + u * (y - robot.y)
                if grid.distance_to_obstacle(qx, qy) < p.wait_path_clearance or \
                        hc(qx, qy) < c0 - 0.05:
                    ok = False
                    break
            if not ok:
                continue
            score = min(c, p.wait_target_clearance) - 0.3 * r
            if score > best_score:
                best, best_score = (x, y, c), score
    return best


def find_avoid_path(robot: RobotState, c: Conflict, path, grid, p: YieldParams):
    """AVOID -> lệch làn. Tại chỗ gặp người (pass_point), chọn độ lệch ngang y so với path để khoảng cách ngang
    tới người đạt avoid_separation, bị giới hạn bởi tường (avoid_wall_clearance); chọn phía đạt khoảng cách lớn
    hơn, hoà thì bên phải. Trả [(x_vào, y_vào), (x_ra, y_ra)] – hai điểm trên path tại pass_s ∓ avoid_span, dịch
    ngang y – hoặc None (không có bản đồ / path, chỗ gặp quá gần, không cần lệch, hoặc không lệch đủ được).
    Áp dụng cả cho người đứng yên sát lối đi: costmap Nav2 chỉ né sát (~0.7 m), dễ chạm ngưỡng dừng an toàn."""
    if grid is None or not path or c.pass_point is None or c.pass_s < p.avoid_min_ahead:
        return None
    px, py, ph = c.pass_point
    hx, hy = c.conflict_point
    left, right = grid.free_width(px, py, ph)
    h = -math.sin(ph) * (hx - px) + math.cos(ph) * (hy - py)     # độ lệch ngang của người (dương = bên trái)
    wc = p.avoid_wall_clearance
    y_r = min(0.0, max(h - p.avoid_separation, -(right - wc)))
    y_l = max(0.0, min(h + p.avoid_separation, left - wc))
    sep_r, sep_l = h - y_r, y_l - h
    sides = [(y_r, sep_r), (y_l, sep_l)]
    if sep_r < sep_l - p.avoid_keep_right:
        sides.reverse()
    rp = remaining_path(path, robot, c.pass_s + p.avoid_span + 0.5)
    if len(rp) < 2:
        return None
    # quỹ đạo dự đoán của người trong horizon (người đứng yên: một điểm)
    hu = c.human
    seg = ((hu.x, hu.y), (hu.x + hu.vx * p.horizon, hu.y + hu.vy * p.horizon))
    need = p.passing_distance + p.robot_width / 2
    for y, sep in sides:                 # phía ưu tiên trước; không đạt thì thử phía kia
        if sep < need or abs(y) < p.avoid_min_shift:
            continue
        out = []
        for s_ in (max(c.pass_s - p.avoid_span, 0.5), c.pass_s + p.avoid_span):
            x0, y0, hd = point_along(rp, s_)
            x, yy = x0 - math.sin(hd) * y, y0 + math.cos(hd) * y
            # path cong (vd sau một lần lệch làn) có thể đưa điểm "lệch xa người" vào đúng làn của người -> loại
            if grid.distance_to_obstacle(x, yy) < wc - 0.05 or _dist_to_segment((x, yy), *seg) < need:
                out = None
                break
            out.append((x, yy))
        if out and _ahead_of(robot, out, p):
            return out
    return None


def _ahead_of(robot, pts, p):
    """Hai điểm lệch làn phải ở phía trước robot (trong nửa mặt phẳng theo hướng robot) và điểm ra xa hơn điểm vào.
    /plan cũ (chưa kịp cập nhật sau khi preempt) từng sinh điểm ở phía sau -> robot quay đầu."""
    c, s_ = math.cos(robot.yaw), math.sin(robot.yaw)
    ahead = [(x - robot.x) * c + (y - robot.y) * s_ for x, y in pts]
    return ahead[0] > 0.2 and ahead[1] > ahead[0] + p.avoid_span


def _dist_to_segment(q, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((q[0] - ax) * dx + (q[1] - ay) * dy) / L2))
    return math.hypot(q[0] - ax - t * dx, q[1] - ay - t * dy)


def bypass_gap(grid, px, py, heading, hx, hy, p: YieldParams):
    """P4.2c: khe trống lớn nhất bên cạnh người, đo trên đường vuông góc với hướng đi tại điểm (px,py) của path.
    left/right = khoảng cách từ path tới vật cản hai bên; h = độ lệch ngang của người (dương = bên trái).
    gap_left = left - h - passing; gap_right = right + h - passing.  Đi vòng được nếu gap >= robot_width + wall_margin."""
    left, right = grid.free_width(px, py, heading)
    h = -math.sin(heading) * (hx - px) + math.cos(heading) * (hy - py)
    gap = max(left - h - p.passing_distance, right + h - p.passing_distance)
    return gap, gap >= p.robot_width + p.wall_margin


def find_conflicts(robot: RobotState, humans: Sequence[Human], path, grid, p: YieldParams,
                   active_ids=()) -> List[Conflict]:
    lookahead = p.path_lookahead or p.horizon * p.nominal_speed + 1.0
    rp = remaining_path(path, robot, lookahead) if path else []
    traj = robot_trajectory(robot, rp, p)
    out = []
    for hm in humans:
        d_now = math.hypot(hm.x - robot.x, hm.y - robot.y)
        if not line_of_sight(grid, (robot.x, robot.y), (hm.x, hm.y)):
            continue
        bearing = math.atan2(hm.y - robot.y, hm.x - robot.x)
        rel = (bearing - robot.yaw + math.pi) % (2 * math.pi) - math.pi
        in_front = abs(rel) <= p.front_half_angle
        # người đang tiến lại gần robot? (thành phần vận tốc hướng về robot)
        approaching = d_now > 1e-6 and (-(hm.vx * (hm.x - robot.x) + hm.vy * (hm.y - robot.y)) / d_now) > 0.1
        if not in_front and not approaching:
            continue
        d_min, t_star, k_star = d_now, 0.0, 0
        for k, (t, rx, ry, _) in enumerate(traj):
            hx, hy = predict_cv(hm.x, hm.y, hm.vx, hm.vy, t)
            d = math.hypot(hx - rx, hy - ry)
            if d < d_min:
                d_min, t_star, k_star = d, t, k
        thr = p.conflict_distance + (p.conflict_hysteresis if hm.id in active_ids else 0.0)
        # người đang rời xa (khoảng cách nhỏ nhất ở hiện tại) chỉ là xung đột khi đã rất gần
        if d_min >= thr or (t_star < 0.2 and d_now >= p.stop_distance and hm.id not in active_ids):
            continue
        _, rx, ry, rh = traj[k_star]
        hx, hy = predict_cv(hm.x, hm.y, hm.vx, hm.vy, t_star)
        c = Conflict(hm, t_star, d_min, d_now, in_front, approaching, conflict_point=(hx, hy))
        c.ttca_linear, _ = analytic_ttca((robot.x, robot.y), (math.cos(robot.yaw) * p.nominal_speed,
                                                             math.sin(robot.yaw) * p.nominal_speed),
                                         (hm.x, hm.y), (hm.vx, hm.vy))
        if grid is not None:
            # điểm trên path gần người nhất tại t*: tìm trong cả quỹ đạo để đo đúng mặt cắt hành lang
            k_near = min(range(len(traj)), key=lambda k: (traj[k][1] - hx) ** 2 + (traj[k][2] - hy) ** 2)
            tk, px, py, ph = traj[k_near]
            c.gap, c.bypass_ok = bypass_gap(grid, px, py, ph, hx, hy, p)
            c.pass_point = (px, py, ph)
            if len(rp) >= 2:
                c.pass_s = p.nominal_speed * tk
        else:
            c.bypass_ok = p.assume_bypass_without_map
        out.append(c)
    return out


# ------------------------------------------------------------------ P4.3 chính sách + hysteresis

def _angdiff(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def _circmean(angles):
    return math.atan2(sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles))


def _consistent(angles, tol=math.radians(30)):
    m = _circmean(angles)
    return all(abs(_angdiff(a, m)) <= tol for a in angles)


@dataclass
class _HeadingHist:
    samples: list = field(default_factory=list)   # (t, heading)
    changed_at: float = -1e9


class YieldPolicy:
    def __init__(self, params: Optional[YieldParams] = None):
        self.p = params or YieldParams()
        self.state = CONTINUE
        self.t_state = None
        self.pending = None            # (decision, t_since) ý định giảm mức đang chờ đủ min_dwell
        self.clear_since = None
        self.resume_until = None
        self.yield_since = None
        self.active_ids = set()
        self.wait_spot = None
        self.avoid_path = None
        self.avoid_for = None          # id người mà avoid_path đang tránh
        self.yield_anchor = None       # (x, y, yaw) robot lúc bắt đầu nhường – lối robot sẽ quay lại đi tiếp
        self.yield_path = None         # lộ trình lúc bắt đầu nhường
        self.seen = {}                 # id -> (Human, t) người liên quan lần cuối thấy (khi đang nhường)
        self.ghosts = {}               # id -> [Human tại lúc mất, t_mất, t_bắt_đầu_lẽ_ra_thấy]
        self._heading: Dict[int, _HeadingHist] = {}

    # ---- phát hiện đổi hướng ----
    def _update_heading(self, t, humans):
        seen = set()
        for hm in humans:
            seen.add(hm.id)
            hh = self._heading.setdefault(hm.id, _HeadingHist())
            if hm.speed < self.p.min_heading_speed:
                # đứng lại/chậm: xoá lịch sử để "đứng yên rồi đi hướng khác" không bị coi là đổi hướng đột ngột,
                # và vận tốc nhiễu của người đứng yên không tạo ra cảnh báo giả
                hh.samples = []
                continue
            hd = math.atan2(hm.vy, hm.vx)
            hh.samples.append((t, hd))
            hh.samples = [(ts, h) for ts, h in hh.samples if t - ts <= self.p.direction_change_window]
            # Đổi hướng thật = có >= n mẫu cũ cùng một hướng A và >= n mẫu mới nhất cùng hướng B, |A - B| lớn.
            n = self.p.direction_change_samples
            if len(hh.samples) >= 2 * n:
                old = [h for _, h in hh.samples[:n]]
                new = [h for _, h in hh.samples[-n:]]
                if _consistent(old) and _consistent(new) and \
                        abs(_angdiff(_circmean(new), _circmean(old))) >= self.p.direction_change_angle:
                    hh.changed_at = t
        for k in list(self._heading):
            if k not in seen:
                del self._heading[k]

    def direction_changed(self, hid, t):
        hh = self._heading.get(hid)
        return hh is not None and t - hh.changed_at <= self.p.direction_change_memory

    # ---- quyết định tức thời ----
    def desired(self, t, robot, humans, path, grid) -> Tuple[int, str, Optional[Conflict]]:
        p = self.p
        conflicts = find_conflicts(robot, humans, path, grid, p, self.active_ids)
        self.active_ids = {c.human.id for c in conflicts}
        if not conflicts:
            # người đổi hướng ở gần, dù chưa xung đột -> vẫn đánh giá lại (giảm tốc)
            for hm in humans:
                d = math.hypot(hm.x - robot.x, hm.y - robot.y)
                if self.direction_changed(hm.id, t) and d < p.reassess_distance and \
                        line_of_sight(grid, (robot.x, robot.y), (hm.x, hm.y)):
                    fake = Conflict(hm, -1.0, -1.0, d, True, False)
                    return SLOW_DOWN, f'người #{hm.id} vừa đổi hướng ở {d:.1f} m -> đánh giá lại', fake
            return CONTINUE, 'không có xung đột', None
        # người nguy hiểm nhất: gần nhất về thời gian, rồi khoảng cách
        c = min(conflicts, key=lambda c: (c.t_star + 0.5 * c.d_min))
        hid = c.human.id
        standing = c.human.speed < p.standing_speed
        if self.direction_changed(hid, t) and c.d_now < p.reassess_distance:
            if c.d_now < p.stop_distance:
                return YIELD, f'người #{hid} đổi hướng đột ngột, quá gần ({c.d_now:.2f} m) -> dừng an toàn', c
            return SLOW_DOWN, f'người #{hid} đổi hướng đột ngột -> giảm tốc, đánh giá lại', c
        # quá gần: dừng nếu người đang tiến lại hoặc không có chỗ vòng; người đứng yên ở chỗ rộng thì để Nav2 vòng qua
        if c.in_front and c.d_now < p.stop_distance and (c.approaching or not c.bypass_ok):
            return YIELD, f'người #{hid} ở phía trước quá gần ({c.d_now:.2f} m)', c
        if c.bypass_ok:
            return AVOID, f'xung đột với #{hid} (d_min {c.d_min:.2f} m), khe trống {c.gap:.2f} m đủ đi vòng', c
        why = f'khe trống {c.gap:.2f} m không đủ' if c.gap >= -0.99 else 'không biết bản đồ'
        if standing:
            if c.d_now < p.yield_distance:
                return YIELD, f'người #{hid} đứng chắn lối đi ({why}) -> nhường, chờ', c
            return SLOW_DOWN, f'người #{hid} đứng chắn phía trước ({why}) -> giảm tốc', c
        if c.d_now < p.yield_distance or c.t_star < p.yield_ttca:
            return YIELD, f'người #{hid} đi tới, t*={c.t_star:.1f} s ({why}) -> dừng nhường đường', c
        return SLOW_DOWN, f'người #{hid} đi tới, còn xa ({why}) -> giảm tốc', c

    def _with_ghosts(self, t, robot, humans, grid):
        p = self.p
        if self.state not in (YIELD, BLOCKED):
            self.seen.clear()
            self.ghosts.clear()
            return humans
        ids = {h.id for h in humans}
        for hm in humans:
            if hm.speed >= p.standing_speed:
                self.seen[hm.id] = (hm, t)
                self.ghosts.pop(hm.id, None)
        for hid, (hm, ts) in list(self.seen.items()):
            if hid in ids:
                continue
            self.ghosts.setdefault(hid, [hm, ts, None])
            del self.seen[hid]
        out = list(humans)
        for hid, g in list(self.ghosts.items()):
            hm, ts, t_vis = g
            dt = t - ts
            gx, gy = hm.x + hm.vx * dt, hm.y + hm.vy * dt
            if dt > p.ghost_max or any(math.hypot(h.x - gx, h.y - gy) < p.ghost_match for h in humans):
                del self.ghosts[hid]
                continue
            visible = math.hypot(gx - robot.x, gy - robot.y) < p.ghost_visible_range and \
                grid is not None and line_of_sight(grid, (robot.x, robot.y), (gx, gy))
            if visible:
                if t_vis is None:
                    g[2] = t_vis = t
                if t - t_vis > p.ghost_visible_grace:
                    del self.ghosts[hid]
                    continue
            else:
                g[2] = None
            out.append(Human(hid, gx, gy, hm.vx, hm.vy))
        return out

    def approaching_robot(self, robot, humans) -> Optional[Tuple[Human, float]]:
        """Người đang đi tới vị trí hiện tại của robot và sẽ vào trong conflict_distance(+hyst) -> (người, d)."""
        p = self.p
        best = None
        for hm in humans:
            dx, dy = hm.x - robot.x, hm.y - robot.y
            d = math.hypot(dx, dy)
            v2 = hm.vx * hm.vx + hm.vy * hm.vy
            if d > p.hold_distance or hm.speed < p.standing_speed or d < 1e-6:
                continue
            if -(dx * hm.vx + dy * hm.vy) / d < p.hold_closing_speed:
                continue
            tc = min(max(-(dx * hm.vx + dy * hm.vy) / v2, 0.0), p.horizon)
            if math.hypot(dx + hm.vx * tc, dy + hm.vy * tc) < p.conflict_distance + p.conflict_hysteresis:
                if best is None or d < best[1]:
                    best = (hm, d)
        return best

    # ---- máy trạng thái ----
    def step(self, t, robot: RobotState, humans: Sequence[Human], path=None, grid=None) -> Decision:
        p = self.p
        if self.t_state is None:
            self.t_state = t
        self._robot_xy = (robot.x, robot.y, robot.yaw)
        self._path_now = path
        self._update_heading(t, humans)
        humans = self._with_ghosts(t, robot, list(humans), grid)
        if self.state in (YIELD, BLOCKED) and self.yield_anchor is not None and self.yield_path is not None:
            # Đang nhường: robot có thể đã tránh sang bên và /plan lúc này chỉ là đường tới chỗ chờ. Đánh giá
            # "đã thông chưa" như thể robot đứng ở điểm nhường và đi tiếp lộ trình cũ.
            ax, ay, ayaw = self.yield_anchor
            want, reason, c = self.desired(t, RobotState(ax, ay, ayaw), humans, self.yield_path, grid)
        else:
            want, reason, c = self.desired(t, robot, humans, path, grid)
        prev = self.state

        if self.state in (YIELD, BLOCKED):
            hold = None
            if SEVERITY[want] <= SEVERITY[AVOID]:
                # người còn đang tiến về robot, HOẶC về điểm robot bắt đầu nhường (robot đã tránh sang bên nhưng
                # sẽ quay lại lối đó) -> chưa thông
                hold = self.approaching_robot(robot, humans)
                if hold is None and self.yield_anchor is not None:
                    hold = self.approaching_robot(RobotState(*self.yield_anchor), humans)
            if hold is not None:
                hm, dh = hold
                self.clear_since = None
                reason = f'đang chờ người #{hm.id} đi qua (còn {dh:.1f} m, vẫn đang tiến lại)'
                c = c or Conflict(hm, -1.0, -1.0, dh, True, True)
                if self.state == YIELD and t - self.yield_since >= p.blocked_timeout:
                    self._set(BLOCKED, t)
                    reason = f'bị chặn quá {p.blocked_timeout:.0f} s -> báo cáo / xin trợ giúp'
            elif SEVERITY[want] <= SEVERITY[AVOID]:
                if self.clear_since is None:
                    self.clear_since = t
                if t - self.clear_since >= p.clear_time:
                    self._set(CLEAR_TO_RESUME, t)
                    self.resume_until = t + p.resume_hold
                    reason = f'lối đi thông thoáng {p.clear_time:.1f} s -> tiếp tục nhiệm vụ'
                else:
                    reason = f'đang chờ: đã thông {t - self.clear_since:.1f}/{p.clear_time:.1f} s'
            else:
                self.clear_since = None
                if self.state == YIELD and t - self.yield_since >= p.blocked_timeout:
                    self._set(BLOCKED, t)
                    reason = f'bị chặn quá {p.blocked_timeout:.0f} s -> báo cáo / xin trợ giúp'
        elif self.state == CLEAR_TO_RESUME:
            if SEVERITY[want] > SEVERITY[AVOID]:
                self._escalate(want, t)
            elif t >= self.resume_until:
                self._set(want, t)
        else:
            if SEVERITY[want] > SEVERITY[self.state]:
                self._escalate(want, t)
            elif want != self.state:
                if self.pending is None or self.pending[0] != want:
                    self.pending = (want, t)
                if t - self.pending[1] >= p.min_dwell:
                    self._set(want, t)
            else:
                self.pending = None

        # chỗ đứng chờ: tìm khi vào YIELD (thử thêm trong wait_search_time), giữ cố định cho tới khi hết YIELD
        if self.state in (YIELD, BLOCKED):
            if p.wait_aside and self.wait_spot is None and self.state == YIELD and \
                    t - self.yield_since <= p.wait_search_time:
                ws = find_wait_spot(robot, humans, grid, p)
                if ws is not None:
                    self.wait_spot = ws
                    reason += f' | tránh sang bên: chờ ở ({ws[0]:.2f}, {ws[1]:.2f}), cách lối người {ws[2]:.2f} m'
        else:
            self.wait_spot = None

        # lệch làn: tìm trong AVOID khi chưa có, hoặc khi người gây xung đột đổi (vd đang tránh người đứng yên thì
        # người đi ngược chiều tới); giữ cố định cho tới khi rời AVOID. Path đã lệch đủ thì find_avoid_path trả None
        # (không lệch chồng thêm khi tracker đổi ID người)
        if self.state == AVOID:
            if p.avoid and c is not None and (self.avoid_path is None or c.human.id != self.avoid_for):
                ap = find_avoid_path(robot, c, path, grid, p)
                if ap is not None:
                    self.avoid_path, self.avoid_for = ap, c.human.id
                    reason += f' | lệch làn qua ({ap[0][0]:.2f}, {ap[0][1]:.2f}) -> ({ap[1][0]:.2f}, {ap[1][1]:.2f})'
        else:
            self.avoid_path = self.avoid_for = None

        if self.state == CLEAR_TO_RESUME and prev == CLEAR_TO_RESUME:
            reason = 'lối đi thông thoáng -> tiếp tục nhiệm vụ'
        d = Decision(self.state, reason, state_duration=t - self.t_state)
        if c is not None:
            d.human_id = c.human.id
            d.ttca = c.t_star
            d.min_distance = c.d_min
            d.current_distance = c.d_now
            d.free_width = c.gap
        if self.state == SLOW_DOWN:
            d.speed_limit = p.slow_speed
        elif self.state == AVOID:
            d.avoid_path = self.avoid_path
        elif self.state in (YIELD, BLOCKED):
            d.speed_limit = 0.0
            if self.wait_spot is not None:
                d.wait_pose = (self.wait_spot[0], self.wait_spot[1])
        return d

    def _escalate(self, want, t):
        self._set(want, t)

    def _set(self, s, t):
        if s != self.state:
            self.state = s
            self.t_state = t
        self.pending = None
        if s in (YIELD, BLOCKED):
            if self.yield_since is None:
                self.yield_since = t
                self.yield_anchor = getattr(self, '_robot_xy', None)
                self.yield_path = getattr(self, '_path_now', None)
            self.clear_since = None
        else:
            self.yield_since = None
            self.clear_since = None
            self.yield_anchor = None
            self.yield_path = None

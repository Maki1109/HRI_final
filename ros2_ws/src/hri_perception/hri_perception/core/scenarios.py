"""Kịch bản người di chuyển cho mô phỏng (PER.01 Mock Human Publisher, PER.02 người trong Gazebo).

Không phụ thuộc ROS. Mỗi người đi theo chuỗi waypoint (x, y, dừng_s) với tốc độ không đổi giữa các waypoint.
Toạ độ theo frame map của world `hri_lab` (xem sim/make_hri_lab.py):

    y
    ^   +--------------------- tường bắc y=4 ----------------------+
    |   |  WORKSPACE (dock 0,0)  |  hành lang RỘNG  y 1.5..4.0     |  STORAGE
    |   |  bàn user (1.5, 2.6)    |==== khối giữa x 3..7 ==========|  kiện hàng (9.2, 0)
    |   |                         |  hành lang HẸP  y -4..-3.0      |
    +---+--------------------- tường nam y=-4 ----------------------+--> x

Một kịch bản có `t0` = thời điểm bắt đầu (s, tính từ lúc node khởi động) để robot kịp tới gần.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

Waypoint = Tuple[float, float, float]   # x, y, thời gian dừng tại điểm (s)


@dataclass
class HumanPath:
    name: str
    waypoints: List[Waypoint]
    speed: float = 1.0          # m/s
    loop: bool = False          # quay lại waypoint đầu sau khi hết
    t0: float = 0.0             # bắt đầu di chuyển sau t0 giây (trước đó đứng ở waypoint đầu)
    _segments: list = field(default_factory=list, init=False, repr=False)
    _period: float = field(default=0.0, init=False, repr=False)

    def __post_init__(self):
        if not self.waypoints:
            raise ValueError(f'{self.name}: cần ít nhất 1 waypoint')
        if self.speed <= 0:
            raise ValueError(f'{self.name}: speed phải > 0')
        pts = list(self.waypoints)
        if self.loop and len(pts) > 1:
            pts = pts + [pts[0]]
        # mỗi segment: (t_start, t_end, x0, y0, x1, y1) – đoạn đứng yên có x0==x1
        t = 0.0
        segs = []
        for i, (x, y, pause) in enumerate(pts):
            if pause > 0:
                segs.append((t, t + pause, x, y, x, y))
                t += pause
            if i + 1 < len(pts):
                nx, ny, _ = pts[i + 1]
                d = math.hypot(nx - x, ny - y)
                if d > 1e-9:
                    dt = d / self.speed
                    segs.append((t, t + dt, x, y, nx, ny))
                    t += dt
        self._segments = segs
        self._period = t

    @property
    def duration(self) -> float:
        """Thời gian đi hết một vòng (không tính t0)."""
        return self._period

    def state(self, t: float):
        """Trạng thái tại thời điểm t (s): (x, y, vx, vy, heading, moving)."""
        tau = t - self.t0
        x0, y0, _ = self.waypoints[0]
        first_heading = self._first_heading()
        if tau <= 0 or not self._segments:
            return x0, y0, 0.0, 0.0, first_heading, False
        if self.loop and self._period > 0:
            tau = tau % self._period
        elif tau >= self._period:
            xl, yl, _ = self.waypoints[-1]
            return xl, yl, 0.0, 0.0, self._last_heading(), False
        heading = first_heading
        for (ts, te, ax, ay, bx, by) in self._segments:
            moving = (ax, ay) != (bx, by)
            if moving:
                heading = math.atan2(by - ay, bx - ax)
            if ts <= tau < te:
                if not moving:
                    return ax, ay, 0.0, 0.0, heading, False
                r = (tau - ts) / (te - ts)
                vx = (bx - ax) / (te - ts)
                vy = (by - ay) / (te - ts)
                return ax + r * (bx - ax), ay + r * (by - ay), vx, vy, heading, True
        xl, yl, _ = self.waypoints[-1]
        return xl, yl, 0.0, 0.0, heading, False

    def _first_heading(self) -> float:
        for (_, _, ax, ay, bx, by) in self._segments:
            if (ax, ay) != (bx, by):
                return math.atan2(by - ay, bx - ax)
        return 0.0

    def _last_heading(self) -> float:
        for (_, _, ax, ay, bx, by) in reversed(self._segments):
            if (ax, ay) != (bx, by):
                return math.atan2(by - ay, bx - ax)
        return 0.0


# Người dùng (caller) đứng cạnh bàn làm việc, quay mặt về phía -y (về phía robot đi tới)
CALLER = (1.5, 2.2)
CALLER_YAW = -math.pi / 2


def _caller() -> HumanPath:
    x, y = CALLER
    return HumanPath('user', [(x, y, 0.0)], speed=1.0)


# Các kịch bản. Robot đi từ workspace (0,0) sang storage (~9, 0) qua một trong hai hành lang.
SCENARIOS: Dict[str, callable] = {}


def scenario(fn):
    SCENARIOS[fn.__name__] = fn
    return fn


@scenario
def caller_only() -> List[HumanPath]:
    """Chỉ có người dùng đứng ở bàn (giai đoạn 1 – Social Approaching)."""
    return [_caller()]


@scenario
def crossing() -> List[HumanPath]:
    """Một người đi cắt ngang hướng đi của robot trong workspace, qua lại liên tục."""
    return [_caller(),
            HumanPath('walker', [(1.8, -3.0, 1.0), (1.8, 1.0, 1.0)], speed=0.8, loop=True, t0=3.0)]


@scenario
def wide_corridor() -> List[HumanPath]:
    """Người đi ngược chiều robot trong hành lang RỘNG (2.5 m), lệch về bên phải của người -> robot nên đi vòng."""
    return [_caller(),
            HumanPath('walker', [(7.5, 3.2, 0.0), (3.0, 3.2, 0.0), (2.6, 1.6, 2.0)], speed=0.7)]


@scenario
def wide_headon() -> List[HumanPath]:
    """Người đi ngược chiều SUỐT hành lang RỘNG, gặp robot ở giữa hành lang (kích hoạt khi robot tới cửa hành lang)
    -> robot nên lệch làn vòng qua, không dừng (trường hợp 1 của thử nghiệm A -> B)."""
    return [_caller(), HumanPath('walker', [(7.5, 3.2, 0.0), (2.6, 3.2, 0.0)], speed=0.7)]


@scenario
def narrow_corridor() -> List[HumanPath]:
    """Người đi ngược chiều robot trong hành lang HẸP (1.0 m) -> robot nên dừng nhường đường."""
    return [_caller(),
            HumanPath('walker', [(8.5, -3.43, 0.0), (2.2, -3.43, 0.0), (0.4, -3.35, 0.0)], speed=0.5, t0=4.0)]


@scenario
def blocker() -> List[HumanPath]:
    """Người đứng chắn cửa hành lang hẹp 25 s rồi rời đi -> YIELD, chờ, rồi CLEAR_TO_RESUME."""
    return [_caller(),
            HumanPath('blocker', [(3.4, -3.43, 25.0), (2.5, -3.43, 0.0), (2.0, -1.5, 0.0)], speed=0.6, t0=0.0)]


@scenario
def long_blocker() -> List[HumanPath]:
    """Người đứng chắn hành lang hẹp rất lâu -> YIELD rồi BLOCKED."""
    return [_caller(), HumanPath('blocker', [(3.4, -3.43, 0.0)], speed=0.6)]


@scenario
def direction_change() -> List[HumanPath]:
    """Người đi dọc hành lang rộng rồi đột ngột rẽ ngang về phía robot."""
    return [_caller(),
            HumanPath('walker', [(7.5, 3.4, 0.0), (5.5, 3.4, 0.0), (5.5, 1.8, 0.0), (5.0, 1.8, 3.0),
                                 (2.5, 2.8, 0.0)],
                      speed=0.8)]


@scenario
def near_package() -> List[HumanPath]:
    """Một người đứng ngay cạnh kiện hàng (giai đoạn 5 – Safe Goal Selection)."""
    return [_caller(), HumanPath('worker', [(8.6, 0.6, 0.0)], speed=0.5)]


@scenario
def full_demo() -> List[HumanPath]:
    """Kịch bản tổng hợp: người cắt ngang ở workspace, sau đó một người đi ngược chiều trong hành lang hẹp
    và một người đứng gần kiện hàng."""
    return [_caller(),
            HumanPath('walker', [(1.8, -3.0, 0.0), (1.8, 1.0, 0.0)], speed=0.8, t0=6.0),
            HumanPath('corridor', [(8.5, -3.43, 0.0), (2.2, -3.43, 0.0), (1.0, -2.0, 0.0)], speed=0.6, t0=20.0),
            HumanPath('worker', [(8.6, 0.6, 0.0)], speed=0.5)]


# Vùng kích hoạt (x, y, bán kính): trên sim, gz_human_mover chỉ bắt đầu tính giờ kịch bản khi robot vào vùng này,
# để người và robot gặp nhau đúng chỗ dù robot mất bao lâu để undock / lập kế hoạch. t0 của mỗi người tính từ lúc đó.
# Robot đi xuống hành lang HẸP đi qua (1.2, -1.6); đi lên hành lang RỘNG đi qua (1.2, 1.6).
TRIGGERS: Dict[str, Tuple[float, float, float]] = {
    'narrow_corridor': (1.2, -1.6, 1.0),
    'blocker': (1.2, -1.6, 1.0),
    'long_blocker': (1.2, -1.6, 1.0),
    'wide_corridor': (1.2, 1.6, 1.0),
    'wide_headon': (2.4, 2.675, 0.6),
    'direction_change': (1.2, 1.6, 1.0),
}


def get_scenario(name: str) -> List[HumanPath]:
    if name not in SCENARIOS:
        raise KeyError(f'Không có kịch bản "{name}". Có: {", ".join(sorted(SCENARIOS))}')
    return SCENARIOS[name]()

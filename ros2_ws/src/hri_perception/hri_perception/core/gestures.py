"""Phân loại cử chỉ tay từ 21 landmark của MediaPipe Hands (PER.09). Không phụ thuộc ROS/MediaPipe.

Landmark (chuẩn MediaPipe): 0 cổ tay; ngón cái 1-4; trỏ 5-8; giữa 9-12; áp út 13-16; út 17-20.
Toạ độ ảnh chuẩn hoá (x sang phải, y xuống dưới), z bỏ qua.

Cử chỉ -> ý định:
  OPEN_PALM  (xoè 5 ngón, giơ lên)  -> come_here  ("gọi robot")
  FIST       (nắm tay)              -> stop
  THUMBS_UP  (giơ ngón cái)         -> confirm / resume
  POINTING   (chỉ ngón trỏ)         -> (dự phòng, chưa gán)
  WAVE       (lòng bàn tay xoè đưa qua lại) -> come_here, phát hiện bởi GestureFilter theo thời gian
"""
from __future__ import annotations

import math
from collections import deque
from typing import Deque, List, Optional, Sequence, Tuple

Point = Tuple[float, float]

FINGERS = {  # (mcp, pip, tip)
    'index': (5, 6, 8), 'middle': (9, 10, 12), 'ring': (13, 14, 16), 'pinky': (17, 18, 20)}

GESTURE_TO_INTENT = {
    'OPEN_PALM': 'come_here',
    'WAVE': 'come_here',
    'FIST': 'stop',
    'THUMBS_UP': 'confirm',
}


def _d(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def finger_states(lm: Sequence[Point]):
    """Ngón nào đang duỗi. Duỗi = đầu ngón xa cổ tay hơn khớp PIP rõ rệt (không phụ thuộc hướng tay)."""
    wrist = lm[0]
    scale = _d(lm[0], lm[9]) or 1e-6           # cổ tay -> gốc ngón giữa: chuẩn hoá theo kích thước tay
    ext = {}
    for name, (mcp, pip, tip) in FINGERS.items():
        ext[name] = _d(lm[tip], wrist) > _d(lm[pip], wrist) + 0.15 * scale
    # ngón cái: đầu ngón xa gốc ngón út hơn khớp IP (3) và đủ xa gốc ngón trỏ
    thumb_out = _d(lm[4], lm[17]) > _d(lm[3], lm[17]) + 0.1 * scale and _d(lm[4], lm[5]) > 0.5 * scale
    ext['thumb'] = thumb_out
    return ext


def classify(lm: Sequence[Point]) -> Optional[str]:
    """Trả về tên cử chỉ tĩnh hoặc None."""
    if lm is None or len(lm) != 21:
        return None
    e = finger_states(lm)
    n4 = sum(e[f] for f in ('index', 'middle', 'ring', 'pinky'))
    scale = _d(lm[0], lm[9]) or 1e-6
    if n4 == 4 and e['thumb']:
        return 'OPEN_PALM'
    if n4 == 0:
        # ngón cái chỉ lên trên (y nhỏ hơn hẳn các khớp khác) -> thumbs up, ngược lại là nắm tay
        if e['thumb'] and lm[4][1] < min(p[1] for p in lm[5:21]) - 0.3 * scale:
            return 'THUMBS_UP'
        return 'FIST'
    if e['index'] and not e['middle'] and not e['ring'] and not e['pinky']:
        return 'POINTING'
    return None


class GestureFilter:
    """Làm mượt theo thời gian: chỉ phát cử chỉ khi nó chiếm >= ratio trong cửa sổ `window` khung hình,
    rồi khoá `cooldown` giây để không phát lặp. Phát hiện WAVE: OPEN_PALM + cổ tay dao động ngang."""

    def __init__(self, window: int = 10, ratio: float = 0.7, cooldown: float = 3.0,
                 wave_amp: float = 0.06, wave_swings: int = 2):
        self.win: Deque[Tuple[float, Optional[str], float]] = deque(maxlen=window)
        self.ratio = ratio
        self.cooldown = cooldown
        self.t_last = -1e9
        self.wave_amp = wave_amp
        self.wave_swings = wave_swings

    def update(self, t: float, gesture: Optional[str], wrist_x: float = 0.0) -> Optional[str]:
        self.win.append((t, gesture, wrist_x))
        if t - self.t_last < self.cooldown or len(self.win) < self.win.maxlen:
            return None
        names = [g for _, g, _ in self.win]
        if self._is_wave():
            self.t_last = t
            self.win.clear()
            return 'WAVE'
        for g in set(names):
            if g is not None and names.count(g) >= self.ratio * len(names):
                self.t_last = t
                self.win.clear()
                return g
        return None

    def _is_wave(self) -> bool:
        xs = [x for _, g, x in self.win if g == 'OPEN_PALM']
        if len(xs) < 0.7 * self.win.maxlen:
            return False
        swings, direction, ref = 0, 0, xs[0]
        for x in xs[1:]:
            if direction >= 0 and x < ref - self.wave_amp:
                swings += direction > 0
                direction, ref = -1, x
            elif direction <= 0 and x > ref + self.wave_amp:
                swings += direction < 0
                direction, ref = 1, x
            elif (direction > 0 and x > ref) or (direction < 0 and x < ref):
                ref = x
        return swings >= self.wave_swings

"""Multi-human tracker 2D (PER.04 Tracking & ID, PER.07 ước lượng vận tốc). Không phụ thuộc ROS.

- Mỗi track là một Kalman filter vận tốc không đổi, trạng thái [x, y, vx, vy] trong frame map.
- Ghép phép đo với track bằng Hungarian (scipy) trên khoảng cách Mahalanobis, có cổng (gating).
- Quản lý vòng đời: TENTATIVE -> CONFIRMED sau `confirm_hits` lần khớp; xoá khi mất quá `max_missing_s`
  (track chưa xác nhận bị xoá nhanh hơn: `tentative_missing_s`).
- Hướng (orientation): lấy từ phép đo nếu có (OAK-D), ngược lại từ hướng vận tốc khi tốc độ > `min_speed_for_heading`.
  Người đứng yên giữ hướng cuối thêm `heading_hold_s` giây rồi orientation_valid = False.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

import numpy as np

try:
    from scipy.optimize import linear_sum_assignment
except ImportError:          # pragma: no cover – scipy có sẵn trên Ubuntu 22.04 (python3-scipy)
    linear_sum_assignment = None


@dataclass
class Detection:
    x: float
    y: float
    confidence: float = 1.0
    yaw: Optional[float] = None
    source: str = ''
    meas_std: Optional[float] = None    # độ lệch chuẩn đo vị trí (m); None = dùng mặc định của tracker


@dataclass
class TrackerParams:
    meas_std: float = 0.10              # sai số đo vị trí mặc định (m)
    accel_std: float = 1.5              # nhiễu gia tốc của người (m/s^2) – mô hình CV
    init_vel_std: float = 1.0           # bất định vận tốc ban đầu (m/s)
    gate_mahalanobis: float = 3.5       # cổng ghép (đơn vị sigma)
    gate_euclid: float = 1.0            # cổng tuyệt đối (m), phòng covariance quá lớn
    confirm_hits: int = 3
    tentative_missing_s: float = 0.5
    max_missing_s: float = 1.5
    min_speed_for_heading: float = 0.25
    heading_hold_s: float = 2.0
    max_speed: float = 2.5              # chặn vận tốc ước lượng (m/s)
    min_confidence: float = 0.3         # bỏ phép đo có confidence thấp hơn


TENTATIVE, CONFIRMED = 'tentative', 'confirmed'


@dataclass
class Track:
    id: int
    x: np.ndarray                       # [x, y, vx, vy]
    P: np.ndarray                       # 4x4
    t_last_update: float
    t_created: float
    hits: int = 1
    status: str = TENTATIVE
    yaw: float = 0.0
    yaw_valid: bool = False
    t_yaw: float = -1e9
    det_confidence: float = 1.0
    source: str = ''
    history: list = field(default_factory=list)   # (t, x, y) gần đây – dùng phát hiện đổi hướng

    @property
    def position(self):
        return float(self.x[0]), float(self.x[1])

    @property
    def velocity(self):
        return float(self.x[2]), float(self.x[3])

    @property
    def speed(self):
        return math.hypot(self.x[2], self.x[3])

    def confidence(self, now: float, p: TrackerParams) -> float:
        """0..1: tăng theo số lần khớp, giảm theo thời gian mất dấu và độ bất định vị trí."""
        c_hits = min(1.0, self.hits / (2.0 * p.confirm_hits))
        miss = max(0.0, now - self.t_last_update)
        c_miss = max(0.0, 1.0 - miss / p.max_missing_s)
        sigma = math.sqrt(max(1e-9, 0.5 * (self.P[0, 0] + self.P[1, 1])))
        c_cov = 1.0 / (1.0 + (sigma / 0.3) ** 2)
        return float(max(0.0, min(1.0, self.det_confidence * (0.4 + 0.6 * c_hits) * c_miss * (0.5 + 0.5 * c_cov))))


class HumanTracker:
    def __init__(self, params: Optional[TrackerParams] = None):
        self.p = params or TrackerParams()
        self.tracks: List[Track] = []
        self._next_id = 1
        self.t = None                    # thời điểm của trạng thái hiện tại

    # ---------- Kalman ----------
    def _F_Q(self, dt):
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.p.accel_std ** 2
        dt2, dt3, dt4 = dt * dt, dt ** 3, dt ** 4
        Q = q * np.array([[dt4 / 4, 0, dt3 / 2, 0],
                          [0, dt4 / 4, 0, dt3 / 2],
                          [dt3 / 2, 0, dt2, 0],
                          [0, dt3 / 2, 0, dt2]])
        return F, Q

    H = np.array([[1.0, 0, 0, 0], [0, 1.0, 0, 0]])

    def predict(self, t: float):
        """Đưa mọi track tới thời điểm t (bỏ qua nếu t <= thời điểm hiện tại)."""
        if self.t is None:
            self.t = t
            return
        dt = t - self.t
        if dt <= 0:
            return
        F, Q = self._F_Q(dt)
        for tr in self.tracks:
            tr.x = F @ tr.x
            tr.P = F @ tr.P @ F.T + Q
        self.t = t

    def _R(self, det: Detection):
        s = det.meas_std if det.meas_std else self.p.meas_std
        return np.eye(2) * s * s

    # ---------- Cập nhật ----------
    def update(self, t: float, detections: Sequence[Detection]) -> List[Track]:
        """Xử lý một mảng phép đo đo tại thời điểm t. Trả về danh sách track đã xác nhận."""
        dets = [d for d in detections if d.confidence >= self.p.min_confidence
                and math.isfinite(d.x) and math.isfinite(d.y)]
        if self.t is not None and t < self.t - 1e-6:
            # phép đo đến muộn (khác nguồn, trễ mạng): dự đoán ngược không hỗ trợ -> coi như đo tại self.t
            t = self.t
        self.predict(t)

        assigned_tracks, assigned_dets = set(), set()
        if self.tracks and dets:
            cost = np.full((len(self.tracks), len(dets)), 1e6)
            for i, tr in enumerate(self.tracks):
                S_base = self.H @ tr.P @ self.H.T
                for j, d in enumerate(dets):
                    r = np.array([d.x, d.y]) - tr.x[:2]
                    if np.linalg.norm(r) > self.p.gate_euclid:
                        continue
                    S = S_base + self._R(d)
                    m2 = float(r @ np.linalg.solve(S, r))
                    if m2 <= self.p.gate_mahalanobis ** 2:
                        cost[i, j] = m2
            rows, cols = self._assign(cost)
            for i, j in zip(rows, cols):
                if cost[i, j] >= 1e6:
                    continue
                self._kf_update(self.tracks[i], dets[j], t)
                assigned_tracks.add(i)
                assigned_dets.add(j)

        for j, d in enumerate(dets):
            if j not in assigned_dets:
                self._new_track(d, t)

        self._prune(t)
        return self.confirmed()

    def _assign(self, cost):
        if linear_sum_assignment is not None:
            return linear_sum_assignment(cost)
        # dự phòng: ghép tham lam theo chi phí tăng dần
        pairs = sorted(((cost[i, j], i, j) for i in range(cost.shape[0]) for j in range(cost.shape[1])))
        used_i, used_j, rows, cols = set(), set(), [], []
        for c, i, j in pairs:
            if i in used_i or j in used_j:
                continue
            used_i.add(i)
            used_j.add(j)
            rows.append(i)
            cols.append(j)
        return rows, cols

    def _kf_update(self, tr: Track, d: Detection, t: float):
        z = np.array([d.x, d.y])
        S = self.H @ tr.P @ self.H.T + self._R(d)
        K = tr.P @ self.H.T @ np.linalg.inv(S)
        tr.x = tr.x + K @ (z - self.H @ tr.x)
        I_KH = np.eye(4) - K @ self.H
        tr.P = I_KH @ tr.P @ I_KH.T + K @ self._R(d) @ K.T      # dạng Joseph – ổn định số
        sp = math.hypot(tr.x[2], tr.x[3])
        if sp > self.p.max_speed:
            tr.x[2:] *= self.p.max_speed / sp
        tr.hits += 1
        tr.t_last_update = t
        tr.det_confidence = 0.7 * tr.det_confidence + 0.3 * d.confidence
        tr.source = d.source or tr.source
        if tr.status == TENTATIVE and tr.hits >= self.p.confirm_hits:
            tr.status = CONFIRMED
        self._update_heading(tr, d, t)
        tr.history.append((t, float(tr.x[0]), float(tr.x[1])))
        if len(tr.history) > 40:
            del tr.history[:-40]

    def _update_heading(self, tr: Track, d: Detection, t: float):
        if d.yaw is not None and math.isfinite(d.yaw):
            tr.yaw, tr.yaw_valid, tr.t_yaw = float(d.yaw), True, t
        elif tr.speed >= self.p.min_speed_for_heading:
            tr.yaw, tr.yaw_valid, tr.t_yaw = math.atan2(tr.x[3], tr.x[2]), True, t
        elif t - tr.t_yaw > self.p.heading_hold_s:
            tr.yaw_valid = False

    def _new_track(self, d: Detection, t: float):
        P = np.diag([self._R(d)[0, 0], self._R(d)[1, 1], self.p.init_vel_std ** 2, self.p.init_vel_std ** 2])
        tr = Track(id=self._next_id, x=np.array([d.x, d.y, 0.0, 0.0]), P=P, t_last_update=t, t_created=t,
                   det_confidence=d.confidence, source=d.source)
        if self.p.confirm_hits <= 1:
            tr.status = CONFIRMED
        if d.yaw is not None and math.isfinite(d.yaw):
            tr.yaw, tr.yaw_valid, tr.t_yaw = float(d.yaw), True, t
        tr.history.append((t, d.x, d.y))
        self._next_id += 1
        self.tracks.append(tr)

    def _prune(self, t: float):
        keep = []
        for tr in self.tracks:
            miss = t - tr.t_last_update
            limit = self.p.max_missing_s if tr.status == CONFIRMED else self.p.tentative_missing_s
            if miss <= limit:
                keep.append(tr)
        self.tracks = keep

    def confirmed(self) -> List[Track]:
        return [tr for tr in self.tracks if tr.status == CONFIRMED]

    def tick(self, t: float) -> List[Track]:
        """Gọi định kỳ khi không có phép đo: dự đoán tới t và xoá track mất dấu quá lâu."""
        self.predict(t)
        self._prune(t)
        for tr in self.tracks:
            if tr.speed < self.p.min_speed_for_heading and t - tr.t_yaw > self.p.heading_hold_s:
                tr.yaw_valid = False
        return self.confirmed()

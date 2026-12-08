"""Phát hiện người từ LaserScan 2D (không phụ thuộc ROS).

Quy trình:
  1. Đổi scan sang điểm (x, y) trong frame laser, bỏ tia không hợp lệ.
  2. Phân đoạn: hai điểm liên tiếp cách nhau > `jump` (m, tăng theo khoảng cách) thì tách cụm.
  3. Đặc trưng cụm: số điểm, độ rộng (khoảng cách hai đầu), tâm.
  4. Ứng viên người: độ rộng trong [w_min, w_max] và đủ số điểm.
  5. (Ở node) chuyển sang map và loại cụm trùng vật cản tĩnh của bản đồ (`static_fraction`).

Trong sim, người là hình trụ r=0.2 m nên LiDAR thấy một cung ~0.3–0.4 m. Ngoài đời LiDAR ở độ cao ~0.2 m thấy
hai chân (mỗi chân 0.1–0.15 m, cách nhau < 0.4 m): `merge_dist` gộp hai cụm chân gần nhau thành một người.
LiDAR không phân biệt được chân người với chân bàn/thùng giấy chưa có trên bản đồ -> trên robot thật nên
kết hợp với OAK-D (xem docs).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple


@dataclass
class LidarParams:
    range_max: float = 6.0          # bỏ điểm xa hơn (m)
    jump_base: float = 0.12         # ngưỡng tách cụm cơ bản (m)
    jump_ratio: float = 0.03        # + tỉ lệ theo khoảng cách (tia xa thì thưa hơn)
    min_points: int = 3
    w_min: float = 0.08             # độ rộng cụm nhỏ nhất (m)
    w_max: float = 0.75             # lớn nhất (m) – lớn hơn là tường/bàn
    merge_dist: float = 0.45        # gộp 2 cụm nhỏ (2 chân) có tâm gần nhau hơn ngưỡng này
    center_offset: float = 0.10     # đẩy tâm ra xa cảm biến (tâm cung nhìn thấy nằm gần cảm biến hơn tâm thật)
    min_range: float = 0.25         # bỏ điểm quá gần (thân robot)


@dataclass
class Cluster:
    points: List[Tuple[float, float]]
    cx: float
    cy: float
    width: float

    @property
    def n(self):
        return len(self.points)


def scan_to_points(ranges: Sequence[float], angle_min: float, angle_inc: float,
                   range_min: float, range_max: float, p: LidarParams):
    """Trả về list (x, y) hoặc None cho tia không hợp lệ (giữ thứ tự để phân đoạn)."""
    out = []
    rmax = min(range_max, p.range_max)
    rmin = max(range_min, p.min_range)
    for k, r in enumerate(ranges):
        if not math.isfinite(r) or r < rmin or r > rmax:
            out.append(None)
            continue
        a = angle_min + k * angle_inc
        out.append((r * math.cos(a), r * math.sin(a)))
    return out


def segment(points, p: LidarParams, wrap: bool = True) -> List[List[Tuple[float, float]]]:
    clusters, cur = [], []
    prev = None
    for pt in points:
        if pt is None:
            if cur:
                clusters.append(cur)
            cur, prev = [], None
            continue
        if prev is not None:
            r = math.hypot(*pt)
            if math.dist(pt, prev) > p.jump_base + p.jump_ratio * r:
                clusters.append(cur)
                cur = []
        cur.append(pt)
        prev = pt
    if cur:
        clusters.append(cur)
    # scan 360°: cụm cuối và cụm đầu có thể là cùng một vật
    if wrap and len(clusters) >= 2 and points and points[0] is not None and points[-1] is not None:
        if math.dist(points[0], points[-1]) <= p.jump_base + p.jump_ratio * math.hypot(*points[0]):
            clusters[0] = clusters[-1] + clusters[0]
            clusters.pop()
    return clusters


def make_cluster(pts, p: LidarParams) -> Cluster:
    cx = sum(x for x, _ in pts) / len(pts)
    cy = sum(y for _, y in pts) / len(pts)
    width = math.dist(pts[0], pts[-1]) if len(pts) > 1 else 0.0
    r = math.hypot(cx, cy)
    if r > 1e-6 and p.center_offset > 0:
        cx += cx / r * p.center_offset
        cy += cy / r * p.center_offset
    return Cluster(pts, cx, cy, width)


def detect_humans(ranges, angle_min, angle_inc, range_min, range_max, p: LidarParams = None) -> List[Cluster]:
    """Trả về các cụm ứng viên người (toạ độ frame laser)."""
    p = p or LidarParams()
    pts = scan_to_points(ranges, angle_min, angle_inc, range_min, range_max, p)
    full_circle = abs(angle_inc * len(ranges)) > 2 * math.pi - 2 * abs(angle_inc)
    raw = [make_cluster(c, p) for c in segment(pts, p, wrap=full_circle) if len(c) >= 1]

    # gộp hai cụm chân: cả hai nhỏ (< w_max/2) và tâm gần nhau
    merged, used = [], set()
    for i, a in enumerate(raw):
        if i in used:
            continue
        for j in range(i + 1, min(i + 3, len(raw))):
            b = raw[j]
            if j in used:
                continue
            if a.width < p.w_max / 2 and b.width < p.w_max / 2 and math.hypot(a.cx - b.cx, a.cy - b.cy) < p.merge_dist:
                a = make_cluster(a.points + b.points, LidarParams(center_offset=0.0))
                a.width = max(a.width, math.dist(a.points[0], a.points[-1]))
                used.add(j)
                break
        merged.append(a)
    return [c for c in merged if c.n >= p.min_points and p.w_min <= c.width <= p.w_max]


def static_fraction(points_map: Sequence[Tuple[float, float]], dist_fn, tol: float = 0.12) -> float:
    """Tỉ lệ điểm của cụm nằm sát vật cản tĩnh của bản đồ (dist_fn(x,y) = khoảng cách tới vật cản)."""
    if not points_map:
        return 0.0
    near = sum(1 for (x, y) in points_map if dist_fn(x, y) <= tol)
    return near / len(points_map)

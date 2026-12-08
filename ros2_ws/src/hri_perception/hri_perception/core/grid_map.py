"""Tiện ích bản đồ chiếm chỗ (OccupancyGrid) không phụ thuộc ROS.

- `GridMap.from_ros_like(...)`: dựng từ dữ liệu của nav_msgs/OccupancyGrid (width, height, resolution, origin, data).
- `distance_to_obstacle(x, y)`: khoảng cách (m) tới ô vật cản gần nhất (distance transform, tính một lần).
- `free_width(...)`: ray-cast vuông góc với hướng đi để đo độ rộng lối đi (dùng cho Social Yielding).
- `astar(...)`: tìm đường trên lưới đã nới vật cản (Web App vẽ đường chỉ dẫn bàn làm việc -> kiện hàng).
"""
from __future__ import annotations

import heapq
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

try:
    from scipy.ndimage import distance_transform_edt
except ImportError:          # pragma: no cover
    distance_transform_edt = None


class GridMap:
    def __init__(self, occ: np.ndarray, resolution: float, origin_x: float, origin_y: float,
                 unknown_is_obstacle: bool = True):
        """occ: mảng (height, width) giá trị -1 (unknown), 0..100 như OccupancyGrid; hàng 0 = y nhỏ nhất."""
        self.res = float(resolution)
        self.ox, self.oy = float(origin_x), float(origin_y)
        self.h, self.w = occ.shape
        occ = occ.astype(np.int16)
        self.obstacle = occ >= 50
        if unknown_is_obstacle:
            self.obstacle |= occ < 0
        self._dist = None

    @classmethod
    def from_ros_like(cls, width, height, resolution, origin_x, origin_y, data: Sequence[int], **kw):
        occ = np.asarray(data, dtype=np.int16).reshape(height, width)
        return cls(occ, resolution, origin_x, origin_y, **kw)

    @classmethod
    def from_pgm(cls, pgm_path: str, resolution: float, origin_x: float, origin_y: float,
                 occupied_thresh=0.65, free_thresh=0.25):
        """Đọc map PGM (P5) như map_server (mode trinary, negate 0)."""
        with open(pgm_path, 'rb') as f:
            magic = f.readline().strip()
            if magic != b'P5':
                raise ValueError('Chỉ hỗ trợ PGM P5')
            vals = []
            while len(vals) < 3:
                line = f.readline()
                if line.startswith(b'#'):
                    continue
                vals += [int(v) for v in line.split()]
            w, h, maxv = vals
            img = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w)
        p = (maxv - img.astype(np.float64)) / maxv          # xác suất chiếm chỗ
        occ = np.full((h, w), -1, dtype=np.int16)
        occ[p > occupied_thresh] = 100
        occ[p < free_thresh] = 0
        return cls(np.flipud(occ), resolution, origin_x, origin_y)

    # ---------- toạ độ ----------
    def world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        return int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))

    def cell_to_world(self, i: int, j: int) -> Tuple[float, float]:
        return self.ox + (i + 0.5) * self.res, self.oy + (j + 0.5) * self.res

    def inside(self, i: int, j: int) -> bool:
        return 0 <= i < self.w and 0 <= j < self.h

    def is_obstacle(self, x: float, y: float) -> bool:
        i, j = self.world_to_cell(x, y)
        return (not self.inside(i, j)) or bool(self.obstacle[j, i])

    # ---------- distance transform ----------
    @property
    def dist(self) -> np.ndarray:
        if self._dist is None:
            if distance_transform_edt is None:
                raise RuntimeError('Cần scipy (python3-scipy)')
            self._dist = distance_transform_edt(~self.obstacle) * self.res
        return self._dist

    def distance_to_obstacle(self, x: float, y: float) -> float:
        i, j = self.world_to_cell(x, y)
        if not self.inside(i, j):
            return 0.0
        return float(self.dist[j, i])

    # ---------- ray cast ----------
    def raycast(self, x: float, y: float, theta: float, max_range: float = 5.0) -> float:
        """Khoảng cách từ (x,y) theo hướng theta tới vật cản đầu tiên (bước nửa ô)."""
        step = self.res * 0.5
        c, s = math.cos(theta), math.sin(theta)
        d = 0.0
        while d < max_range:
            if self.is_obstacle(x + c * d, y + s * d):
                return d
            d += step
        return max_range

    def free_width(self, x: float, y: float, path_heading: float, max_half: float = 3.0):
        """Độ rộng lối đi tại (x,y), đo vuông góc với hướng đi. Trả về (left, right): khoảng cách tới vật
        cản phía trái (+90°) và phải (-90°) so với hướng đi."""
        left = self.raycast(x, y, path_heading + math.pi / 2, max_half)
        right = self.raycast(x, y, path_heading - math.pi / 2, max_half)
        return left, right

    # ---------- A* ----------
    def astar(self, start: Tuple[float, float], goal: Tuple[float, float], clearance: float = 0.25,
              max_expansions: int = 400000) -> Optional[List[Tuple[float, float]]]:
        """Đường đi ngắn nhất 8-hướng tránh vật cản (giữ khoảng cách >= clearance), toạ độ world.
        Có thêm chi phí nhỏ ở gần tường để đường đi nằm giữa lối đi. Trả None nếu không có đường."""
        free = self.dist >= clearance
        si, sj = self.world_to_cell(*start)
        gi, gj = self.world_to_cell(*goal)
        if not (self.inside(si, sj) and self.inside(gi, gj)):
            return None
        si, sj = self._nearest_free(free, si, sj)
        gi, gj = self._nearest_free(free, gi, gj)
        if si is None or gi is None:
            return None
        wall_cost = np.clip(1.0 - self.dist / (clearance * 3.0), 0.0, 1.0) * 2.0
        moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
        g = {(si, sj): 0.0}
        parent = {}
        pq = [(0.0, si, sj)]
        n = 0
        while pq and n < max_expansions:
            f, i, j = heapq.heappop(pq)
            if (i, j) == (gi, gj):
                break
            n += 1
            gij = g[(i, j)]
            for di, dj, c in moves:
                a, b = i + di, j + dj
                if not self.inside(a, b) or not free[b, a]:
                    continue
                ng = gij + c * (1.0 + wall_cost[b, a])
                if ng < g.get((a, b), 1e18):
                    g[(a, b)] = ng
                    parent[(a, b)] = (i, j)
                    heapq.heappush(pq, (ng + math.hypot(gi - a, gj - b), a, b))
        if (gi, gj) not in g:
            return None
        cells = [(gi, gj)]
        while cells[-1] != (si, sj):
            cells.append(parent[cells[-1]])
        cells.reverse()
        pts = [self.cell_to_world(i, j) for i, j in cells]
        return simplify_path(pts, 0.04)

    def _nearest_free(self, free, i, j, max_r=20):
        if free[j, i]:
            return i, j
        for r in range(1, max_r):
            for a in range(i - r, i + r + 1):
                for b in (j - r, j + r):
                    if self.inside(a, b) and free[b, a]:
                        return a, b
            for b in range(j - r, j + r + 1):
                for a in (i - r, i + r):
                    if self.inside(a, b) and free[b, a]:
                        return a, b
        return None, None


def simplify_path(pts: List[Tuple[float, float]], tol: float) -> List[Tuple[float, float]]:
    """Ramer–Douglas–Peucker: bỏ bớt điểm thẳng hàng để gửi lên Web App gọn hơn."""
    if len(pts) < 3:
        return list(pts)
    (x0, y0), (x1, y1) = pts[0], pts[-1]
    dx, dy = x1 - x0, y1 - y0
    L = math.hypot(dx, dy) or 1e-9
    best, idx = -1.0, 0
    for k in range(1, len(pts) - 1):
        px, py = pts[k]
        d = abs(dy * (px - x0) - dx * (py - y0)) / L
        if d > best:
            best, idx = d, k
    if best <= tol:
        return [pts[0], pts[-1]]
    return simplify_path(pts[:idx + 1], tol)[:-1] + simplify_path(pts[idx:], tol)

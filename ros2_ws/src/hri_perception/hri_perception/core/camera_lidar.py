"""Ghép khung người 2D của OAK-D với LiDAR để ra vị trí người (không phụ thuộc ROS).

Dùng khi OAK-D chỉ chạy NN trên ảnh màu (i_nn_type: rgb, không stereo) – vì RGBD + spatial NN làm Pi
quá dòng USB. Camera cho HƯỚNG tới người (từ vị trí khung trong ảnh), LiDAR cho KHOẢNG CÁCH.

Quy trình:
  1. Mép trái / tâm / mép phải của khung (pixel) -> tia trong frame quang học của camera (pinhole, K).
  2. Xoay tia sang frame laser (R, t của camera trong frame laser) -> góc phương vị nhìn từ vị trí camera.
  3. Lấy các tia LiDAR có phương vị (cũng nhìn từ vị trí camera) nằm trong phần giữa của khung
     (`center_frac` của bề ngang khung, để bớt dính tường/vật hai bên).
  4. Trong số đó tìm cụm GẦN NHẤT có ít nhất `min_points` điểm trong độ sâu `cluster_depth`
     (người đứng trước nền; một điểm nhiễu đơn lẻ không đủ tạo cụm).
  5. Vị trí người = trung vị (x, y) của cụm, đẩy ra xa thêm `center_offset` (LiDAR thấy mặt trước chân).

Giới hạn: LiDAR quét ở độ cao ~0.2 m -> đo vào chân. Người bị vật thấp che chân (thùng, ghế) sẽ đo sai/không có.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np


@dataclass
class FusionParams:
    center_frac: float = 0.5       # dùng phần giữa bao nhiêu của bề ngang khung (0..1)
    min_half_span_deg: float = 1.5  # nửa cửa sổ góc tối thiểu (người ở xa -> khung hẹp)
    cluster_depth: float = 0.5     # độ sâu một cụm người (2 chân + lệch) (m)
    min_points: int = 2
    min_range: float = 0.25        # bỏ điểm quá gần (thân robot)
    max_range: float = 6.0
    center_offset: float = 0.08    # tâm chân nằm sau mặt LiDAR nhìn thấy (m)


def wrap(a):
    return (np.asarray(a) + math.pi) % (2.0 * math.pi) - math.pi


def intrinsics_from_k(k: Sequence[float]) -> Tuple[float, float, float, float]:
    """CameraInfo.k (9 số, hàng) -> (fx, fy, cx, cy)."""
    return float(k[0]), float(k[4]), float(k[2]), float(k[5])


def intrinsics_from_hfov(width: int, height: int, hfov_deg: float) -> Tuple[float, float, float, float]:
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return fx, fx, width / 2.0, height / 2.0


def pixel_ray(u: float, v: float, fx: float, fy: float, cx: float, cy: float) -> np.ndarray:
    """Tia (chưa chuẩn hoá) trong frame quang học: x phải, y xuống, z tới trước."""
    return np.array([(u - cx) / fx, (v - cy) / fy, 1.0])


def ray_azimuth(ray_cam: np.ndarray, R_lc: np.ndarray) -> float:
    """Góc phương vị (rad, quanh trục z của frame laser) của tia camera sau khi xoay sang frame laser."""
    d = R_lc @ ray_cam
    return math.atan2(d[1], d[0])


def bbox_azimuths(u_center: float, width_px: float, v_center: float, intr, R_lc: np.ndarray,
                  center_frac: float = 1.0) -> Tuple[float, float]:
    """(phương vị tâm, nửa bề rộng góc) của phần giữa khung, trong frame laser."""
    fx, fy, cx, cy = intr
    half = 0.5 * width_px * center_frac
    az_c = ray_azimuth(pixel_ray(u_center, v_center, fx, fy, cx, cy), R_lc)
    az_l = ray_azimuth(pixel_ray(u_center - half, v_center, fx, fy, cx, cy), R_lc)
    az_r = ray_azimuth(pixel_ray(u_center + half, v_center, fx, fy, cx, cy), R_lc)
    half_span = 0.5 * abs(float(wrap(az_l - az_r)))
    return az_c, half_span


def scan_points(ranges: Sequence[float], angle_min: float, angle_inc: float,
                range_min: float = 0.0, range_max: float = float('inf')) -> np.ndarray:
    """LaserScan -> mảng (N, 2) điểm hợp lệ trong frame laser."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(r.size)
    ok = np.isfinite(r) & (r > max(range_min, 1e-3)) & (r < range_max)
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1) if ok.any() else np.zeros((0, 2))


def locate_in_scan(points: np.ndarray, cam_xy: Sequence[float], az_c: float, half_span: float,
                   p: FusionParams) -> Optional[Tuple[float, float, int, float]]:
    """Tìm người trong cửa sổ góc. Trả (x, y, số điểm, khoảng cách từ camera) trong frame laser, hoặc None."""
    if points.shape[0] == 0:
        return None
    o = np.asarray(cam_xy, dtype=float)
    rel = points - o
    dist = np.hypot(rel[:, 0], rel[:, 1])
    az = np.arctan2(rel[:, 1], rel[:, 0])
    half = max(half_span, math.radians(p.min_half_span_deg))
    sel = (np.abs(wrap(az - az_c)) <= half) & (dist >= p.min_range) & (dist <= p.max_range)
    if sel.sum() < p.min_points:
        return None
    pts, d = points[sel], dist[sel]
    order = np.argsort(d)
    pts, d = pts[order], d[order]
    for i in range(len(d)):
        j = np.searchsorted(d, d[i] + p.cluster_depth, side='right')
        if j - i >= p.min_points:
            c = pts[i:j]
            x, y = float(np.median(c[:, 0])), float(np.median(c[:, 1]))
            rng = math.hypot(x - o[0], y - o[1])
            if rng > 1e-6 and p.center_offset:
                k = (rng + p.center_offset) / rng
                x, y = o[0] + (x - o[0]) * k, o[1] + (y - o[1]) * k
                rng += p.center_offset
            return x, y, int(j - i), rng
    return None

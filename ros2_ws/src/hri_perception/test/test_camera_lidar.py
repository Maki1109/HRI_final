"""Kiểm thử ghép khung OAK-D 2D + LiDAR (core/camera_lidar.py), không cần ROS.
    python3 -m pytest -q test/test_camera_lidar.py   (từ thư mục gói hri_perception)
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from hri_perception.core import camera_lidar as cl  # noqa: E402

# camera quang học (x phải, y xuống, z trước) nhìn thẳng theo trục x của robot
R_BASE_OPT = np.array([[0.0, 0.0, 1.0],
                       [-1.0, 0.0, 0.0],
                       [0.0, -1.0, 0.0]])
CAM_IN_BASE = np.array([0.06, 0.0, 0.25])
INTR = (200.0, 200.0, 125.0, 125.0)          # như camera_info preview 250x250 của OAK-D trên robot
W = H = 250
NN = 300.0
LEG_R = 0.06


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def raycast_scan(circles, wall_r=6.0, n=720, laser_yaw=0.0):
    """Scan 360° từ gốc laser (trùng gốc robot, xoay laser_yaw). circles: [(x, y, r)] trong frame robot."""
    angles = -math.pi + 2 * math.pi * np.arange(n) / n
    ranges = np.full(n, wall_r)
    for i, a in enumerate(angles):
        d = np.array([math.cos(a + laser_yaw), math.sin(a + laser_yaw)])   # tia trong frame robot
        for cx, cy, r in circles:
            c = np.array([cx, cy])
            b = d @ c
            disc = b * b - (c @ c - r * r)
            if disc >= 0 and b - math.sqrt(disc) > 0:
                ranges[i] = min(ranges[i], b - math.sqrt(disc))
    return ranges, -math.pi, 2 * math.pi / n


def person_bbox(px, py, width=0.5):
    """Khung NN (toạ độ 300x300) của người đứng ở (px, py) trong frame robot."""
    def u_of(y):
        p = R_BASE_OPT.T @ (np.array([px, y, 0.9]) - CAM_IN_BASE)
        return (INTR[0] * p[0] / p[2] + INTR[2]) * NN / W
    ul, ur = u_of(py + width / 2), u_of(py - width / 2)
    return 0.5 * (ul + ur), abs(ur - ul), 150.0


def run(px, py, circles, laser_yaw=0.0, p=None):
    p = p or cl.FusionParams()
    R_lb = rotz(-laser_yaw)                     # frame robot -> frame laser
    R_lc = R_lb @ R_BASE_OPT
    cam_xy = (R_lb @ CAM_IN_BASE)[:2]
    ranges, amin, ainc = raycast_scan(circles, laser_yaw=laser_yaw)
    pts = cl.scan_points(ranges, amin, ainc, 0.15, 12.0)
    uc, w, vc = person_bbox(px, py)
    k = W / NN
    az_c, half = cl.bbox_azimuths(uc * k, w * k, vc * k, INTR, R_lc, p.center_frac)
    hit = cl.locate_in_scan(pts, cam_xy, az_c, half, p)
    if hit is None:
        return None
    xy_base = rotz(laser_yaw)[:2, :2] @ np.array(hit[:2])
    return xy_base, hit


def legs(px, py):
    return [(px, py + 0.12, LEG_R), (px, py - 0.12, LEG_R)]


@pytest.mark.parametrize('px,py', [(1.0, 0.0), (2.0, 0.5), (3.0, -0.8), (4.5, 1.0)])
def test_person_position_from_legs(px, py):
    res = run(px, py, legs(px, py), p=cl.FusionParams(max_range=8.0))
    assert res is not None
    xy, hit = res
    assert math.hypot(xy[0] - px, xy[1] - py) < 0.15, (xy, px, py)


@pytest.mark.parametrize('yaw', [math.pi / 2, -math.pi / 2, math.pi])
def test_rotated_lidar_frame(yaw):
    """rplidar_link trên TurtleBot 4 xoay so với base_link – kết quả trong frame robot không đổi."""
    xy, _ = run(2.0, 0.5, legs(2.0, 0.5), laser_yaw=yaw)
    assert math.hypot(xy[0] - 2.0, xy[1] - 0.5) < 0.15


def test_wall_behind_is_not_chosen():
    """Chân người bị che, chỉ còn tường 6 m ngoài max_range -> không báo người."""
    res = run(2.0, 0.0, [], p=cl.FusionParams(max_range=3.5))
    assert res is None


def test_single_noise_point_ignored():
    """Một điểm nhiễu đơn lẻ trước người không được chọn (min_points=2)."""
    ranges, amin, ainc = raycast_scan(legs(2.5, 0.0))
    i = int(round((0.0 - amin) / ainc))
    ranges[i] = 1.0                                 # một tia đơn lẻ dội về 1 m
    pts = cl.scan_points(ranges, amin, ainc, 0.15, 12.0)
    uc, w, vc = person_bbox(2.5, 0.0)
    az_c, half = cl.bbox_azimuths(uc * W / NN, w * W / NN, vc * W / NN, INTR, R_BASE_OPT, 0.5)
    hit = cl.locate_in_scan(pts, CAM_IN_BASE[:2], az_c, half, cl.FusionParams())
    assert hit is not None and abs(hit[0] - 2.5) < 0.15


def test_azimuth_sign_left_is_positive():
    """Người bên trái robot (y > 0) -> khung lệch trái ảnh (u nhỏ) -> phương vị dương."""
    uc, w, vc = person_bbox(2.0, 0.6)
    assert uc * W / NN < INTR[2]
    az, _ = cl.bbox_azimuths(uc * W / NN, w * W / NN, vc * W / NN, INTR, R_BASE_OPT)
    assert az > 0


def test_intrinsics_helpers():
    fx, fy, cx, cy = cl.intrinsics_from_hfov(250, 250, 2 * math.degrees(math.atan(125 / 200)))
    assert abs(fx - 200) < 1e-6 and cx == 125
    assert cl.intrinsics_from_k([200.3, 0, 124.5, 0, 200.2, 127.5, 0, 0, 1]) == (200.3, 200.2, 124.5, 127.5)


def test_scan_points_drops_invalid():
    pts = cl.scan_points([1.0, float('inf'), float('nan'), 0.0, 2.0], 0.0, math.pi / 2, 0.1, 10.0)
    assert pts.shape == (2, 2)

"""Kiểm thử ArUco bằng ảnh tổng hợp: chiếu marker với pose biết trước rồi so pose ước lượng."""
import os
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from hri_perception.core.aruco import ArucoDetector, box_center_from_marker, make_marker_image  # noqa: E402

K = np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1]])


def render(marker_id, size, tvec, yaw_deg=0.0, noise=0.0):
    """Ảnh 640x480 chứa marker (cạnh `size` m) đặt tại tvec (frame quang học), xoay quanh trục y của camera."""
    px, border = 400, 50
    tex = make_marker_image('6X6_50', marker_id, px, border)
    full = size * (px + 2 * border) / px
    h = full / 2
    obj = np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]], dtype=np.float64)
    a = np.radians(yaw_deg)
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    cam = (R @ obj.T).T + np.asarray(tvec)
    img_pts = (K @ cam.T).T
    img_pts = (img_pts[:, :2] / img_pts[:, 2:]).astype(np.float32)
    s = tex.shape[0] - 1
    src = np.array([[0, 0], [s, 0], [s, s], [0, s]], dtype=np.float32)
    M = cv2.getPerspectiveTransform(src, img_pts)
    img = cv2.warpPerspective(tex, M, (640, 480), borderValue=170)
    if noise:
        img = np.clip(img + np.random.default_rng(0).normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    return img


@pytest.mark.parametrize('tvec,yaw', [((0.0, 0.0, 1.5), 0), ((0.3, -0.1, 2.5), 30), ((-0.4, 0.1, 3.5), -40)])
def test_aruco_pose(tvec, yaw):
    det = ArucoDetector('6X6_50', marker_size=0.3)
    ms = det.detect(render(7, 0.3, tvec, yaw, noise=4), K)
    assert len(ms) == 1 and ms[0].marker_id == 7
    err = np.linalg.norm(ms[0].tvec - np.array(tvec))
    assert err < 0.03 * tvec[2] + 0.02, (ms[0].tvec, tvec)


def test_aruco_wrong_dictionary_not_detected():
    det = ArucoDetector('4X4_50', marker_size=0.3)
    assert det.detect(render(7, 0.3, (0, 0, 1.5)), K) == []


def test_box_center_offset():
    """Marker nhìn thẳng (z marker hướng về camera) cách 2 m: tâm hộp 0.4 m nằm xa camera thêm 0.2 m."""
    import cv2
    rvec, _ = cv2.Rodrigues(np.diag([1.0, -1.0, -1.0]))   # z marker = -z camera
    c = box_center_from_marker([0.0, 0.0, 2.0], rvec.reshape(3), 0.4)
    assert np.allclose(c, [0.0, 0.0, 2.2], atol=1e-9)
    assert np.allclose(box_center_from_marker([0.1, 0.2, 2.0], rvec.reshape(3), 0.0), [0.1, 0.2, 2.0])

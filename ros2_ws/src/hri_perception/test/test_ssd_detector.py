"""Kiểm thử MobileNet-SSD trên laptop (core/ssd_detector.py), không cần ROS.
    python3 -m pytest -q test/test_ssd_detector.py   (từ thư mục gói hri_perception)
Bỏ qua nếu chưa có OpenCV hoặc chưa tải model vào hri_final/models/mobilenet_ssd/.
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

cv2 = pytest.importorskip('cv2')
from hri_perception.core import ssd_detector as sd  # noqa: E402

DATA = os.path.join(os.path.dirname(__file__), 'data')
HRI = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
ROBOT_IMG = os.path.join(HRI, 'results', 'real', 'oakd', 'oakd_preview_20261204_1757.jpg')


@pytest.fixture(scope='module')
def det():
    if sd.default_model_dir() is None:
        pytest.skip('chưa có models/mobilenet_ssd/MobileNetSSD_deploy.caffemodel')
    return sd.SsdDetector()


def test_two_players_detected(det):
    """Ảnh mẫu OpenCV basketball1.png (xám, 640x480): hai cầu thủ."""
    img = cv2.imread(os.path.join(DATA, 'basketball1.png'), cv2.IMREAD_GRAYSCALE)
    boxes = det.detect(img, 0.5)
    assert len(boxes) == 2 and all(b.label == sd.PERSON for b in boxes)
    left, right = sorted(boxes, key=lambda b: b.cx)
    assert left.cx < 200 and right.cx > 450            # một người bên trái, một bên phải
    assert all(b.h > 300 for b in boxes)               # khung trong toạ độ pixel ảnh gốc, không phải 300x300


def test_no_person_in_lab_snapshot(det):
    """Ảnh chụp OAK-D trên robot (ổ điện, ghế, thùng) – không có người."""
    if not os.path.exists(ROBOT_IMG):
        pytest.skip('không có ảnh chụp robot')
    assert det.detect(cv2.imread(ROBOT_IMG), 0.5) == []


def test_small_preview_size_keeps_pixel_coords(det):
    """Thu ảnh về 250x250 như preview OAK-D: khung vẫn nằm trong 0..250."""
    img = cv2.resize(cv2.imread(os.path.join(DATA, 'basketball1.png')), (250, 250))
    boxes = det.detect(img, 0.4)
    assert boxes and all(0 <= b.cx <= 250 and 0 < b.w <= 250 for b in boxes)

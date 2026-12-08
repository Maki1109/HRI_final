"""Phát hiện kiện hàng gắn ArUco (PER.10) – chỉ phụ thuộc OpenCV (cv2 4.5.x của Ubuntu 22.04, có cv2.aruco).

detect(image, K, D) -> list[MarkerPose]: id, tvec (m, frame quang học của camera: z hướng ra trước,
x sang phải, y xuống dưới), rvec, khoảng cách.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

import numpy as np

import cv2

DICTS = {
    '4X4_50': cv2.aruco.DICT_4X4_50,
    '5X5_50': cv2.aruco.DICT_5X5_50,
    '6X6_50': cv2.aruco.DICT_6X6_50,
    '6X6_250': cv2.aruco.DICT_6X6_250,
    'ARUCO_ORIGINAL': cv2.aruco.DICT_ARUCO_ORIGINAL,
}


@dataclass
class MarkerPose:
    marker_id: int
    tvec: np.ndarray          # (3,) m
    rvec: np.ndarray          # (3,) Rodrigues
    corners: np.ndarray       # (4, 2) pixel

    @property
    def distance(self) -> float:
        return float(np.linalg.norm(self.tvec))


class ArucoDetector:
    def __init__(self, dictionary: str = '6X6_50', marker_size: float = 0.3):
        if dictionary not in DICTS:
            raise ValueError(f'dictionary phải là một trong {list(DICTS)}')
        self.dict = cv2.aruco.getPredefinedDictionary(DICTS[dictionary])
        self.params = cv2.aruco.DetectorParameters_create()
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        # Marker in trên giấy trắng dán lên nền tối hơn (thùng carton): OpenCV 4.5 thấy 2 ứng viên lồng nhau
        # (mép giấy trắng và ô đen của marker), coi là "quá gần" rồi giữ nhầm mép giấy -> không giải mã được.
        # Hạ ngưỡng để giữ cả hai; ứng viên mép giấy sẽ tự bị loại khi giải mã bit.
        self.params.minMarkerDistanceRate = 0.005
        self.params.adaptiveThreshWinSizeMax = 53     # ô marker to (đứng gần) cần cửa sổ ngưỡng lớn hơn
        self.marker_size = marker_size

    def detect(self, image: np.ndarray, K: np.ndarray, D: Optional[np.ndarray] = None) -> List[MarkerPose]:
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=self.params)
        if ids is None or len(ids) == 0:
            return []
        D = np.zeros(5) if D is None else np.asarray(D, dtype=np.float64)
        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, self.marker_size,
                                                              np.asarray(K, dtype=np.float64), D)
        return [MarkerPose(int(i), tvecs[k].reshape(3), rvecs[k].reshape(3), corners[k].reshape(4, 2))
                for k, i in enumerate(ids.flatten())]

    @staticmethod
    def draw(image, markers: List[MarkerPose], K, D=None, axis_len=0.1):
        out = image.copy() if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        if not markers:
            return out
        cv2.aruco.drawDetectedMarkers(out, [m.corners.reshape(1, 4, 2).astype(np.float32) for m in markers],
                                      np.array([[m.marker_id] for m in markers]))
        D = np.zeros(5) if D is None else np.asarray(D, dtype=np.float64)
        for m in markers:
            cv2.drawFrameAxes(out, np.asarray(K, dtype=np.float64), D, m.rvec, m.tvec, axis_len)
        return out


def make_marker_image(dictionary: str, marker_id: int, px: int = 400, border: int = 50) -> np.ndarray:
    """Ảnh marker có viền trắng – để in (scripts/make_markers.py) hoặc dùng trong test."""
    d = cv2.aruco.getPredefinedDictionary(DICTS[dictionary])
    img = cv2.aruco.drawMarker(d, marker_id, px)
    return cv2.copyMakeBorder(img, border, border, border, border, cv2.BORDER_CONSTANT, value=255)


def box_center_from_marker(tvec, rvec, box_depth: float) -> np.ndarray:
    """Tâm hộp (frame camera) từ pose marker dán trên một mặt hộp.

    Trục z của marker (OpenCV) vuông góc mặt marker, hướng RA NGOÀI về phía camera -> tâm hộp nằm ở
    tvec − z_marker · box_depth/2. box_depth <= 0: trả về chính tâm marker.
    """
    t = np.asarray(tvec, dtype=np.float64).reshape(3)
    if box_depth <= 0:
        return t
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3))
    return t - R[:, 2] * (box_depth / 2.0)


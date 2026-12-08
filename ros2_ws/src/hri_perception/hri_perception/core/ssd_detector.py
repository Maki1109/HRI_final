"""Phát hiện người bằng MobileNet-SSD (Caffe, PASCAL VOC) qua OpenCV DNN – chạy trên laptop.

Cùng họ mạng với `depthai_ros_driver/mobilenet` chạy trên chip OAK-D (VOC: lớp 15 = person), nhưng ở đây
camera chỉ phát ảnh màu thường và laptop tự chạy mạng. Lý do: bật NN trên chip làm Pi báo USB over-current
(camera crash, LiDAR rớt) – xem docs/Huong_dan.md C.1.

Model: models/mobilenet_ssd/MobileNetSSD_deploy.{prototxt,caffemodel} (tải từ github djmv/MobilNet_SSD_opencv).
"""
from __future__ import annotations

import os
from dataclasses import dataclass
from typing import List, Optional

import numpy as np

VOC_LABELS = ['background', 'aeroplane', 'bicycle', 'bird', 'boat', 'bottle', 'bus', 'car', 'cat', 'chair', 'cow',
              'diningtable', 'dog', 'horse', 'motorbike', 'person', 'pottedplant', 'sheep', 'sofa', 'train',
              'tvmonitor']
PERSON = 15
INPUT = 300
SCALE = 0.007843      # 1/127.5
MEAN = 127.5


@dataclass
class Box:
    """Khung trong toạ độ pixel của ảnh đầu vào."""
    cx: float
    cy: float
    w: float
    h: float
    score: float
    label: int


def default_model_dir() -> Optional[str]:
    """Tìm thư mục model: $HRI_DIR/models/mobilenet_ssd, hoặc đi ngược từ file này lên gốc hri_final."""
    cands = []
    if os.environ.get('HRI_DIR'):
        cands.append(os.path.join(os.environ['HRI_DIR'], 'models', 'mobilenet_ssd'))
    d = os.path.dirname(os.path.realpath(__file__))
    for _ in range(7):
        cands.append(os.path.join(d, 'models', 'mobilenet_ssd'))
        d = os.path.dirname(d)
    for c in cands:
        if os.path.isfile(os.path.join(c, 'MobileNetSSD_deploy.caffemodel')):
            return c
    return None


class SsdDetector:
    def __init__(self, model_dir: Optional[str] = None, threads: int = 0):
        import cv2
        self.cv2 = cv2
        model_dir = model_dir or default_model_dir()
        if not model_dir:
            raise FileNotFoundError('không thấy models/mobilenet_ssd/MobileNetSSD_deploy.caffemodel (đặt HRI_DIR hoặc model_dir)')
        self.net = cv2.dnn.readNetFromCaffe(os.path.join(model_dir, 'MobileNetSSD_deploy.prototxt'),
                                            os.path.join(model_dir, 'MobileNetSSD_deploy.caffemodel'))
        if threads > 0:
            cv2.setNumThreads(threads)

    def detect(self, bgr: np.ndarray, min_score: float = 0.5, labels=(PERSON,)) -> List[Box]:
        cv2 = self.cv2
        if bgr.ndim == 2:
            bgr = cv2.cvtColor(bgr, cv2.COLOR_GRAY2BGR)
        h, w = bgr.shape[:2]
        blob = cv2.dnn.blobFromImage(cv2.resize(bgr, (INPUT, INPUT)), SCALE, (INPUT, INPUT), MEAN)
        self.net.setInput(blob)
        out = self.net.forward()          # (1, 1, N, 7): [_, label, score, x1, y1, x2, y2] chuẩn hoá 0..1
        boxes = []
        for d in out[0, 0]:
            label, score = int(d[1]), float(d[2])
            if score < min_score or (labels and label not in labels):
                continue
            x1, y1, x2, y2 = np.clip(d[3:7], 0.0, 1.0) * [w, h, w, h]
            if x2 - x1 < 2 or y2 - y1 < 2:
                continue
            boxes.append(Box((x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1, score, label))
        return boxes

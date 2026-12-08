#!/usr/bin/env python3
"""Sinh ảnh ArUco để IN với đúng kích thước thật (PER.10).

  /usr/bin/python3 scripts/make_markers.py                       # id 7 (jetson), cạnh ô đen 15 cm
  /usr/bin/python3 scripts/make_markers.py --ids 7 8 9 --size-cm 15
  -> markers/aruco_6X6_50_id7_15cm.png (300 DPI) + markers/README.txt

Khi in: chọn "Actual size / 100%" (KHÔNG "Fit to page"), rồi ĐO LẠI cạnh ô đen bằng thước và ghi số đo
vào aruco_detector.marker_size (mét) trong config/robot.yaml. Sai 1 cm trên 15 cm -> khoảng cách sai ~7%.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'ros2_ws', 'src', 'hri_perception'))
import cv2  # noqa: E402

from hri_perception.core.aruco import make_marker_image  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ids', type=int, nargs='+', default=[7])
    ap.add_argument('--size-cm', type=float, default=15.0, help='cạnh ô đen (không tính viền trắng)')
    ap.add_argument('--dict', default='6X6_50')
    ap.add_argument('--dpi', type=int, default=300)
    ap.add_argument('--out', default=os.path.join(HERE, '..', 'markers'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    px = int(round(a.size_cm / 2.54 * a.dpi))
    border = int(round(px * 0.25))          # viền trắng 1/4 cạnh – bắt buộc để detect được
    lines = []
    for i in a.ids:
        img = make_marker_image(a.dict, i, px=px, border=border)
        cv2.putText(img, f'id {i}  {a.dict}  {a.size_cm:g} cm', (border, img.shape[0] - border // 3),
                    cv2.FONT_HERSHEY_SIMPLEX, px / 900, 0, max(1, px // 400))
        path = os.path.join(a.out, f'aruco_{a.dict}_id{i}_{a.size_cm:g}cm.png')
        ok, buf = cv2.imencode('.png', img)
        # ghi DPI vào chunk pHYs để phần mềm in hiểu đúng kích thước
        data = bytearray(buf.tobytes())
        import struct
        import zlib
        ppm = int(round(a.dpi / 0.0254))
        body = b'pHYs' + struct.pack('>IIB', ppm, ppm, 1)
        chunk = struct.pack('>I', 9) + body + struct.pack('>I', zlib.crc32(body) & 0xffffffff)
        data[33:33] = chunk                   # ngay sau IHDR
        open(path, 'wb').write(data)
        lines.append(f'{os.path.basename(path)}: cạnh ô đen {a.size_cm:g} cm = {px} px @ {a.dpi} DPI')
        print('->', path)
    open(os.path.join(a.out, 'README.txt'), 'w').write(
        'In 100% (Actual size), đo lại cạnh ô đen, ghi vào aruco_detector.marker_size (m).\n' + '\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()

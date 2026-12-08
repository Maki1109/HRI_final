#!/usr/bin/env python3
"""Sinh world 'hri_lab' (Ignition Gazebo) + bản đồ ground-truth tương ứng (maps/hri_lab.pgm/.yaml).

Bố cục 12.5 x 8 m (xem docs/HUONG_DAN_SANG.md):
  - WORKSPACE (x -2..3): dock + robot spawn tại (0,0) hướng +x, bàn người dùng ở (1.5, 3.2)
  - Khối giữa (x 3..7) chia 2 hành lang: RỘNG 2.5 m phía bắc, HẸP 1.0 m phía nam
  - STORAGE (x 7..10.5): kiện hàng gắn ArUco (id 7, "jetson") tại (9.2, 0), 2 kệ hàng
Robot spawn tại gốc world, nên frame map (AMCL initial pose 0,0,0) trùng frame world.

Chạy:  python3 sim/make_hri_lab.py  (scripts/env.sh tự gọi nếu chưa có world)
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
HRI = os.path.dirname(HERE)
WS = os.path.dirname(HRI)
WORLD_OUT = os.path.join(WS, 'overlay', 'share', 'turtlebot4_ignition_bringup', 'worlds', 'hri_lab.sdf')
MAP_DIR = os.path.join(HRI, 'maps')
TEX_DIR = os.path.join(HERE, 'textures')

H = 1.0           # chiều cao tường (m)
T = 0.15          # độ dày tường
X0, X1, Y0, Y1 = -2.0, 10.5, -4.0, 4.0

# Khối giữa: mép nam y=-2.925 -> hành lang hẹp rộng 1.0 m; mép bắc y=1.425 -> hành lang rộng 2.5 m
BLOCK_X0, BLOCK_X1 = 3.0, 7.0
BLOCK_Y0, BLOCK_Y1 = Y0 + T / 2 + 1.0, Y1 - T / 2 - 2.5

# (tên, tâm x, tâm y, sx, sy, sz, màu)
WALL = '0.75 0.75 0.78 1'
BOXES = [
    ('wall_north', (X0 + X1) / 2, Y1, X1 - X0 + T, T, H, WALL),
    ('wall_south', (X0 + X1) / 2, Y0, X1 - X0 + T, T, H, WALL),
    ('wall_west', X0, 0.0, T, Y1 - Y0 + T, H, WALL),
    ('wall_east', X1, 0.0, T, Y1 - Y0 + T, H, WALL),
    ('center_block', (BLOCK_X0 + BLOCK_X1) / 2, (BLOCK_Y0 + BLOCK_Y1) / 2,
     BLOCK_X1 - BLOCK_X0, BLOCK_Y1 - BLOCK_Y0, H, '0.6 0.62 0.7 1'),
    ('user_desk', 1.5, 3.25, 1.4, 0.7, 0.75, '0.55 0.35 0.2 1'),
    ('desk_2', -1.2, -3.3, 1.0, 0.8, 0.75, '0.55 0.35 0.2 1'),
    ('shelf_north', 9.95, 2.6, 0.7, 1.8, 1.2, '0.3 0.3 0.35 1'),
    ('shelf_south', 9.95, -2.6, 0.7, 1.8, 1.2, '0.3 0.3 0.35 1'),
]
PACKAGE = {'name': 'package_jetson', 'x': 9.2, 'y': 0.0, 'size': 0.4, 'marker_id': 7, 'marker_size': 0.3}

MAP_RES = 0.05
MAP_X0, MAP_Y0, MAP_X1, MAP_Y1 = X0 - 0.5, Y0 - 0.5, X1 + 0.5, Y1 + 0.5


def box_model(name, x, y, sx, sy, sz, color):
    return f"""
    <model name='{name}'>
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {sz / 2:.3f} 0 0 0</pose>
      <link name='link'>
        <collision name='collision'><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name='visual'>
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>
      </link>
    </model>"""


def make_marker_texture(marker_id, path):
    """Ảnh marker ArUco DICT_6X6_50 có viền trắng (quiet zone) để dán lên kiện hàng."""
    try:
        import cv2
        import numpy as np
    except ImportError:
        print('Cảnh báo: không import được cv2 (cần PYTHONNOUSERSITE=1) -> kiện hàng không có marker', file=sys.stderr)
        return False
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_50)
    img = cv2.aruco.drawMarker(d, marker_id, 240)
    img = cv2.copyMakeBorder(img, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
    img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, img)
    return True


def package_model(p, tex):
    s = p['size']
    ms = p['marker_size'] * 320 / 240        # marker + viền trắng
    marker_vis = ''
    if tex:
        # 3 tấm marker mỏng: mặt -x (hướng robot đi vào storage), mặt +y và -y
        for i, (dx, dy, yaw) in enumerate([(-s / 2 - 0.002, 0, 0), (0, s / 2 + 0.002, math.pi / 2),
                                           (0, -s / 2 - 0.002, math.pi / 2)]):
            marker_vis += f"""
        <visual name='marker_{i}'>
          <pose>{dx:.4f} {dy:.4f} {s / 2:.3f} 0 0 {yaw:.4f}</pose>
          <geometry><box><size>0.002 {ms:.3f} {ms:.3f}</size></box></geometry>
          <material>
            <diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient>
            <pbr><metal><albedo_map>{tex}</albedo_map><metalness>0</metalness><roughness>1</roughness></metal></pbr>
          </material>
        </visual>"""
    return f"""
    <model name='{p['name']}'>
      <static>true</static>
      <pose>{p['x']} {p['y']} 0 0 0 0</pose>
      <link name='link'>
        <collision name='collision'><pose>0 0 {s / 2} 0 0 0</pose>
          <geometry><box><size>{s} {s} {s}</size></box></geometry></collision>
        <visual name='visual'><pose>0 0 {s / 2} 0 0 0</pose>
          <geometry><box><size>{s} {s} {s}</size></box></geometry>
          <material><ambient>0.76 0.6 0.42 1</ambient><diffuse>0.76 0.6 0.42 1</diffuse></material>
        </visual>{marker_vis}
      </link>
    </model>"""


def world_sdf(models):
    return f"""<?xml version="1.0"?>
<sdf version='1.8'>
  <world name='hri_lab'>
    <physics name='3ms' type='ignored'>
      <max_step_size>0.003</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>333</real_time_update_rate>
    </physics>
    <plugin name='ignition::gazebo::systems::Physics' filename='ignition-gazebo-physics-system' />
    <plugin name='ignition::gazebo::systems::UserCommands' filename='ignition-gazebo-user-commands-system' />
    <plugin name='ignition::gazebo::systems::SceneBroadcaster' filename='ignition-gazebo-scene-broadcaster-system' />
    <plugin name='ignition::gazebo::systems::Contact' filename='ignition-gazebo-contact-system' />
    <light name='sun' type='directional'>
      <cast_shadows>0</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.1 -0.9</direction>
    </light>
    <gravity>0 0 -9.8</gravity>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>0</shadows>
    </scene>
    <model name='ground_plane'>
      <static>true</static>
      <link name='link'>
        <collision name='collision'><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
        <visual name='visual'>
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.4 0.42 0.4 1</ambient><diffuse>0.4 0.42 0.4 1</diffuse></material>
        </visual>
      </link>
    </model>{models}
  </world>
</sdf>
"""


def make_map():
    """Raster hoá tường/vật cản thành bản đồ PGM (0 = vật cản, 254 = trống, 205 = chưa biết)."""
    w = int(round((MAP_X1 - MAP_X0) / MAP_RES))
    h = int(round((MAP_Y1 - MAP_Y0) / MAP_RES))
    grid = [[205] * w for _ in range(h)]       # hàng 0 = y nhỏ nhất (sẽ lật khi ghi PGM)

    def fill(x0, y0, x1, y1, v):
        i0 = max(0, int(math.floor((x0 - MAP_X0) / MAP_RES)))
        i1 = min(w, int(math.ceil((x1 - MAP_X0) / MAP_RES)))
        j0 = max(0, int(math.floor((y0 - MAP_Y0) / MAP_RES)))
        j1 = min(h, int(math.ceil((y1 - MAP_Y0) / MAP_RES)))
        for j in range(j0, j1):
            row = grid[j]
            for i in range(i0, i1):
                row[i] = v

    fill(X0, Y0, X1, Y1, 254)                   # bên trong phòng: trống
    for _, x, y, sx, sy, _, _ in BOXES:
        fill(x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2, 0)
    s = PACKAGE['size']
    fill(PACKAGE['x'] - s / 2, PACKAGE['y'] - s / 2, PACKAGE['x'] + s / 2, PACKAGE['y'] + s / 2, 0)

    os.makedirs(MAP_DIR, exist_ok=True)
    with open(os.path.join(MAP_DIR, 'hri_lab.pgm'), 'wb') as f:
        f.write(f'P5\n# hri_lab ground truth\n{w} {h}\n255\n'.encode())
        for j in range(h - 1, -1, -1):
            f.write(bytes(grid[j]))
    with open(os.path.join(MAP_DIR, 'hri_lab.yaml'), 'w') as f:
        f.write(f"""image: hri_lab.pgm
mode: trinary
resolution: {MAP_RES}
origin: [{MAP_X0}, {MAP_Y0}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
""")
    return w, h


def main():
    tex_path = os.path.join(TEX_DIR, f"aruco_6x6_{PACKAGE['marker_id']}.png")
    tex = tex_path if make_marker_texture(PACKAGE['marker_id'], tex_path) else None
    models = ''.join(box_model(*b) for b in BOXES) + package_model(PACKAGE, tex)
    os.makedirs(os.path.dirname(WORLD_OUT), exist_ok=True)
    with open(WORLD_OUT, 'w') as f:
        f.write(world_sdf(models))
    w, h = make_map()
    print('Đã ghi', os.path.normpath(WORLD_OUT))
    print(f'Đã ghi {MAP_DIR}/hri_lab.pgm ({w}x{h}, {MAP_RES} m/pixel) + hri_lab.yaml')


if __name__ == '__main__':
    main()

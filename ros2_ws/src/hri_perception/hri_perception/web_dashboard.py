"""PER.11 – Web App cơ bản (Reporting & Human Guidance).

Máy chủ HTTP nhỏ (chỉ dùng thư viện chuẩn, không cần rosbridge) chạy trong node ROS:
  GET  /             trang web (web/index.html)
  GET  /api/map      bản đồ (base64: 0 trống, 1 vật cản, 2 chưa biết)
  GET  /api/state    robot, người, kiện hàng, quyết định yielding, trạng thái nhiệm vụ, plan, đường chỉ dẫn
  POST /api/command  {"intent": "come_here", "target": ""} -> /hri/command (modality "button")
Đường chỉ dẫn: A* trên bản đồ từ vị trí người dùng (user_xy) tới kiện hàng đã phát hiện.
Trạng thái nhiệm vụ: đọc /hri/task_status (std_msgs/String) do FSM (TL.06) phát; chưa có thì để trống.
Mở: http://localhost:8080 (hoặc http://<IP máy>:8080 từ máy khác cùng mạng).
"""
import base64
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from hri_msgs.msg import HriCommand, PackageDetection, TrackedHumanArray, YieldDecision
from hri_perception.core.grid_map import GridMap
from hri_perception.ros_utils import tf_yaw

ALLOWED_INTENTS = {'come_here', 'find_package', 'stop', 'resume', 'go_home', 'cancel', 'confirm'}


class WebDashboard(Node):
    def __init__(self):
        super().__init__('web_dashboard')
        self.declare_parameter('port', 8080)
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('user_xy', [1.5, 2.2])
        self.declare_parameter('zones', ['Workspace:-2:-4:3:4', 'Hành lang:3:-4:7:4', 'Storage Room:7:-4:10.5:4'])
        self.declare_parameter('guide_clearance', 0.3)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        xy = list(g('user_xy'))
        self.user = (float(xy[0]), float(xy[1]))
        self.zones = []
        for z in g('zones'):
            name, *vals = str(z).split(':')
            self.zones.append((name, *map(float, vals)))
        self.clearance = float(g('guide_clearance'))
        self.lock = threading.Lock()
        self.map_json, self.map_version, self.grid = None, 0, None
        self.state = {'robot': None, 'humans': [], 'packages': {}, 'decision': None, 'task_status': '',
                      'plan': [], 'guide_path': [], 'user': self.user, 'events': []}
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        qos_map = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos_map)
        self.create_subscription(TrackedHumanArray, '/hri/humans', self._on_humans, 10)
        self.create_subscription(PackageDetection, '/hri/package', self._on_package, 10)
        self.create_subscription(YieldDecision, '/hri/yield_decision', self._on_decision, 10)
        self.create_subscription(String, '/hri/task_status', self._on_task, 10)
        self.create_subscription(Path, '/plan', self._on_plan, 10)
        self.create_subscription(HriCommand, '/hri/command', self._on_command_echo, 10)
        self.pub_cmd = self.create_publisher(HriCommand, '/hri/command', 10)
        self.create_timer(0.2, self._update_robot)

        share = get_package_share_directory('hri_perception')
        self.web_dir = os.path.join(share, 'web')
        self.httpd = ThreadingHTTPServer((g('host'), int(g('port'))), self._handler())
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.get_logger().info(f'Web App: http://localhost:{g("port")}')

    # ---------- ROS ----------
    def _event(self, text):
        self.state['events'].insert(0, {'t': time.strftime('%H:%M:%S'), 'text': text})
        del self.state['events'][30:]

    def _on_map(self, m):
        occ = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        cls = np.where(occ < 0, 2, np.where(occ >= 50, 1, 0)).astype(np.uint8)
        grid = GridMap(occ, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y)
        with self.lock:
            self.grid = grid
            self.map_version += 1
            self.map_json = json.dumps({'version': self.map_version, 'width': m.info.width, 'height': m.info.height,
                                        'resolution': m.info.resolution, 'origin_x': m.info.origin.position.x,
                                        'origin_y': m.info.origin.position.y,
                                        'data': base64.b64encode(cls.tobytes()).decode()})
            self.state['map_version'] = self.map_version
            self._recompute_guides()

    def _on_humans(self, m):
        with self.lock:
            self.state['humans'] = [{'id': h.id, 'x': round(h.position.x, 3), 'y': round(h.position.y, 3),
                                     'vx': round(h.velocity.x, 3), 'vy': round(h.velocity.y, 3),
                                     'yaw': round(h.orientation, 3), 'yaw_valid': h.orientation_valid,
                                     'conf': round(h.confidence, 2)} for h in m.humans]

    def _zone(self, x, y):
        for name, x0, y0, x1, y1 in self.zones:
            if x0 <= x <= x1 and y0 <= y <= y1:
                return name
        return 'khu vực không tên'

    def _on_package(self, m: PackageDetection):
        if m.header.frame_id != 'map':
            return
        x, y = m.pose.position.x, m.pose.position.y
        with self.lock:
            old = self.state['packages'].get(m.label)
            if old is not None:   # làm mượt vị trí
                x, y = 0.8 * old['x'] + 0.2 * x, 0.8 * old['y'] + 0.2 * y
            room = self._zone(x, y)
            self.state['packages'][m.label] = {'label': m.label, 'id': m.marker_id, 'x': round(x, 3), 'y': round(y, 3),
                                               'room': room, 't': time.strftime('%H:%M:%S')}
            if old is None:
                self._event(f'Package found in {room}: "{m.label}" tại ({x:.2f}, {y:.2f})')
                self._recompute_guides()
            elif math.dist((old['x'], old['y']), (x, y)) > 0.3:
                self._recompute_guides()

    def _recompute_guides(self):
        """A* từ vị trí người dùng tới kiện hàng (gọi khi đang giữ lock)."""
        if self.grid is None or not self.state['packages']:
            return
        pk = list(self.state['packages'].values())[-1]
        path = self.grid.astar(self.user, (pk['x'], pk['y']), clearance=self.clearance)
        self.state['guide_path'] = [[round(x, 2), round(y, 2)] for x, y in (path or [])]
        if path:
            L = sum(math.dist(a, b) for a, b in zip(path[:-1], path[1:]))
            self.state['guide_length'] = round(L, 1)

    def _on_decision(self, m: YieldDecision):
        with self.lock:
            prev = self.state['decision']
            self.state['decision'] = {'name': m.decision_name, 'reason': m.reason, 'human_id': m.human_id,
                                      'ttca': round(m.ttca, 2), 'dist': round(m.current_distance, 2)}
            if prev is None or prev['name'] != m.decision_name:
                self._event(f'Yielding: {m.decision_name} – {m.reason}')

    def _on_task(self, m):
        with self.lock:
            if m.data != self.state['task_status']:
                self._event(f'Nhiệm vụ: {m.data}')
            self.state['task_status'] = m.data

    def _on_plan(self, m: Path):
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        with self.lock:
            self.state['plan'] = [[round(x, 2), round(y, 2)] for x, y in pts[::5] + pts[-1:]]

    def _on_command_echo(self, m: HriCommand):
        with self.lock:
            self._event(f'Lệnh ({m.modality}): {m.intent}{" " + m.target if m.target else ""}'
                        f'{" – “" + m.raw_text + "”" if m.raw_text and m.modality != "button" else ""}')

    def _update_robot(self):
        try:
            tf = self.tf_buf.lookup_transform('map', 'base_link', Time(), timeout=Duration(seconds=0.0))
        except TransformException:
            return
        with self.lock:
            self.state['robot'] = {'x': round(tf.transform.translation.x, 3), 'y': round(tf.transform.translation.y, 3),
                                   'yaw': round(tf_yaw(tf), 3)}

    def send_command(self, intent, target=''):
        m = HriCommand()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.intent, m.target, m.modality, m.confidence = intent, target, 'button', 1.0
        m.caller_position.x, m.caller_position.y = self.user
        m.caller_position_valid = True
        self.pub_cmd.publish(m)

    # ---------- HTTP ----------
    def _handler(node):  # noqa: N805
        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, body, ctype='application/json'):
                data = body.encode() if isinstance(body, str) else body
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(data)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                if self.path in ('/', '/index.html'):
                    with open(os.path.join(node.web_dir, 'index.html'), 'rb') as f:
                        return self._send(200, f.read(), 'text/html; charset=utf-8')
                if self.path == '/api/map':
                    with node.lock:
                        mj = node.map_json
                    return self._send(200 if mj else 404, mj or '{"error": "chưa có /map"}')
                if self.path == '/api/state':
                    with node.lock:
                        s = json.dumps(node.state)
                    return self._send(200, s)
                self._send(404, '{"error": "not found"}')

            def do_POST(self):
                if self.path != '/api/command':
                    return self._send(404, '{"error": "not found"}')
                try:
                    n = int(self.headers.get('Content-Length', 0))
                    body = json.loads(self.rfile.read(min(n, 4096)) or b'{}')
                    intent = str(body.get('intent', ''))
                    target = str(body.get('target', ''))[:40]
                except (ValueError, json.JSONDecodeError):
                    return self._send(400, '{"error": "JSON không hợp lệ"}')
                if intent not in ALLOWED_INTENTS:
                    return self._send(400, '{"error": "intent không hợp lệ"}')
                node.send_command(intent, target)
                self._send(200, '{"ok": true}')
        return H

    def destroy_node(self):
        self.httpd.shutdown()
        super().destroy_node()


def main():
    rclpy.init()
    node = WebDashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

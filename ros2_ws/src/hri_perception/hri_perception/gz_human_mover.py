"""PER.02 – Người di chuyển trong Gazebo (Ignition Fortress).

Node này:
  1. Spawn một mô hình người cho mỗi nhân vật của kịch bản (core/scenarios.py) tại vị trí xuất phát
     (xoá mô hình cùng tên còn sót từ lần chạy trước);
  2. Tự chạy ros_gz_bridge cho /model/<tên>/cmd_vel và /model/<tên>/odometry;
  3. Điều khiển bám quỹ đạo: v = v_ref + kp·(p_ref − p) (bù va chạm, trễ), giới hạn max_speed;
  4. Phát ground truth /hri/humans_ground_truth (TrackedHumanArray) để đánh giá tracker;
     nếu publish_as_tracked:=true thì phát luôn lên /hri/humans (chế độ "perception hoàn hảo").

Toạ độ: world hri_lab trùng frame map (robot spawn tại gốc). Nếu dùng world khác, đặt map_offset_x/y.
Chạy với use_sim_time:=true để thời gian kịch bản khớp Gazebo.
"""
import math
import os
import shutil
import signal
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from hri_msgs.msg import TrackedHumanArray
from hri_perception.core import scenarios
from hri_perception.core.gz_models import human_sdf
from hri_perception.ros_utils import humans_markers, tracked_human_msg

PALETTE = [(0.85, 0.55, 0.4), (0.3, 0.45, 0.85), (0.35, 0.7, 0.35), (0.8, 0.3, 0.6), (0.9, 0.75, 0.2)]


def _ros_exe(pkg, exe):
    prefix = os.environ.get('AMENT_PREFIX_PATH', '/opt/ros/humble').split(':')
    for p in prefix + ['/opt/ros/humble']:
        path = os.path.join(p, 'lib', pkg, exe)
        if os.path.exists(path):
            return path
    raise FileNotFoundError(f'Không thấy {pkg}/{exe} – cài ros-humble-ros-gz')


class GzHumanMover(Node):
    def __init__(self):
        super().__init__('gz_human_mover')
        self.declare_parameter('scenario', 'crossing')
        self.declare_parameter('world', 'hri_lab')
        self.declare_parameter('kp', 1.5)
        self.declare_parameter('max_speed', 1.5)
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('publish_as_tracked', False)
        self.declare_parameter('map_offset_x', 0.0)
        self.declare_parameter('map_offset_y', 0.0)
        self.declare_parameter('model_prefix', 'human_')
        # [x, y, r]: chỉ bắt đầu kịch bản khi robot (TF map->base_link) vào vùng này. [0, 0, -1] = theo kịch bản
        # (scenarios.TRIGGERS), [0.0] = bắt đầu ngay.
        self.declare_parameter('trigger', [0.0, 0.0, -1.0])
        self.scenario_name = self.get_parameter('scenario').value
        self.paths = scenarios.get_scenario(self.scenario_name)
        self.world = self.get_parameter('world').value
        self.kp = float(self.get_parameter('kp').value)
        self.vmax = float(self.get_parameter('max_speed').value)
        self.ox = float(self.get_parameter('map_offset_x').value)
        self.oy = float(self.get_parameter('map_offset_y').value)
        prefix = self.get_parameter('model_prefix').value
        trig = list(self.get_parameter('trigger').value)
        if len(trig) == 3 and trig[2] < 0:
            self.trigger = scenarios.TRIGGERS.get(self.scenario_name)
        else:
            self.trigger = tuple(trig) if len(trig) == 3 and trig[2] > 0 else None
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.names = [f'{prefix}{hp.name}' for hp in self.paths]

        self.odom = {}
        self.cmd_pubs = {}
        for n in self.names:
            self.cmd_pubs[n] = self.create_publisher(Twist, f'/model/{n}/cmd_vel', 10)
            self.create_subscription(Odometry, f'/model/{n}/odometry',
                                     lambda m, n=n: self.odom.__setitem__(n, m), 10)
        self.pub_gt = self.create_publisher(TrackedHumanArray, '/hri/humans_ground_truth', 10)
        self.pub_tracked = (self.create_publisher(TrackedHumanArray, '/hri/humans', 10)
                            if self.get_parameter('publish_as_tracked').value else None)
        self.pub_markers = self.create_publisher(MarkerArray, '/hri/humans/ground_truth_markers', 10)
        self.create_service(Trigger, '/hri/gz_humans/restart', self._restart)

        self.bridge = None
        self._spawn_all()
        self._start_bridge()
        self.t0 = None
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._tick)
        self.get_logger().info(f'Kịch bản "{self.scenario_name}": {", ".join(self.names)}'
                               + (f' – chờ robot vào vùng {self.trigger}' if self.trigger else ''))

    # ---------- spawn / bridge ----------
    def _ign(self, *args, timeout=5.0):
        ign = shutil.which('ign') or shutil.which('gz')
        return subprocess.run([ign, *args], capture_output=True, text=True, timeout=timeout)

    def _models(self):
        """Tên các model đang có trong world (None nếu không hỏi được)."""
        try:
            r = self._ign('model', '--list', timeout=10.0)
        except Exception:      # noqa: BLE001
            return None
        return {ln.strip()[2:] for ln in r.stdout.splitlines() if ln.strip().startswith('- ')}

    def _spawn_all(self):
        # Gazebo xử lý /remove bất đồng bộ (ở bước mô phỏng sau): nếu gửi remove rồi create ngay cùng tên thì
        # lệnh remove có thể chạy SAU create và xoá luôn model mới. Vì vậy chỉ remove model đang tồn tại,
        # chờ nó biến mất rồi mới create, và kiểm tra lại sau khi create.
        create = _ros_exe('ros_gz_sim', 'create')
        existing = self._models() or set()
        stale = [n for n in self.names if n in existing]
        for n in stale:
            try:
                self._ign('service', '-s', f'/world/{self.world}/remove', '--reqtype', 'ignition.msgs.Entity',
                          '--reptype', 'ignition.msgs.Boolean', '--timeout', '2000',
                          '--req', f'name: "{n}" type: MODEL')
            except Exception as e:     # noqa: BLE001
                self.get_logger().warn(f'không xoá được {n}: {e}')
        for _ in range(20 if stale else 0):
            m = self._models()
            if m is not None and not any(n in m for n in stale):
                break
            time.sleep(0.5)
        # create đôi khi trả "OK" nhưng model không xuất hiện (hoặc biến mất ngay) -> kiểm tra và spawn lại phần thiếu
        todo = list(range(len(self.names)))
        for attempt in range(3):
            for k in todo:
                self._spawn_one(create, k)
            time.sleep(1.0)
            m = self._models()
            if m is None:
                break
            todo = [k for k in todo if self.names[k] not in m]
            if not todo:
                break
            self.get_logger().warn(f'model chưa có trong world: {[self.names[k] for k in todo]} – spawn lại '
                                   f'(lần {attempt + 1})')
        if todo:
            self.get_logger().error(f'không spawn được: {[self.names[k] for k in todo]}')

    def _spawn_one(self, create, k):
        hp, n = self.paths[k], self.names[k]
        x, y = hp.waypoints[0][0] - self.ox, hp.waypoints[0][1] - self.oy
        with tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False) as f:
            f.write(human_sdf(n, PALETTE[k % len(PALETTE)]))
            path = f.name
        r = subprocess.run([create, '-world', self.world, '-file', path, '-name', n,
                            '-x', str(x), '-y', str(y), '-z', '0'], capture_output=True, text=True, timeout=30)
        os.unlink(path)
        ok = 'OK creation' in (r.stdout + r.stderr)
        (self.get_logger().info if ok else self.get_logger().error)(
            f'spawn {n} tại ({x:.2f}, {y:.2f}): {"OK" if ok else r.stderr.strip()[-200:]}')

    def _start_bridge(self):
        args = []
        for n in self.names:
            args += [f'/model/{n}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                     f'/model/{n}/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry']
        self.bridge = subprocess.Popen([_ros_exe('ros_gz_bridge', 'parameter_bridge'), *args,
                                        '--ros-args', '-r', '__node:=gz_human_bridge'],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                       start_new_session=True)

    def _restart(self, req, res):
        for n in self.names:
            self.cmd_pubs[n].publish(Twist())
        self._spawn_all()
        self.t0 = None
        res.success, res.message = True, 'đã spawn lại người, kịch bản chạy lại'
        return res

    # ---------- điều khiển ----------
    def _tick(self):
        if len(self.odom) < len(self.names):
            missing = [n for n in self.names if n not in self.odom]
            self.get_logger().warn(f'chưa nhận odometry của {missing} (model chưa spawn?)', throttle_duration_sec=5.0)
            return
        now = self.get_clock().now()
        if self.t0 is None and self._triggered():
            self.t0 = now
            self.get_logger().info('Bắt đầu kịch bản' + (' (robot đã vào vùng kích hoạt)' if self.trigger else ''))
        t = (now - self.t0).nanoseconds * 1e-9 if self.t0 is not None else 0.0
        stamp = now.to_msg()
        humans = []
        for k, (hp, n) in enumerate(zip(self.paths, self.names)):
            xr, yr, vxr, vyr, heading, moving = hp.state(t)
            o = self.odom[n].pose.pose.position
            x, y = o.x + self.ox, o.y + self.oy
            vx = vxr + self.kp * (xr - x)
            vy = vyr + self.kp * (yr - y)
            sp = math.hypot(vx, vy)
            if sp > self.vmax:
                vx, vy = vx * self.vmax / sp, vy * self.vmax / sp
            cmd = Twist()
            cmd.linear.x, cmd.linear.y = vx, vy
            self.cmd_pubs[n].publish(cmd)
            yaw = scenarios.CALLER_YAW if hp.name == 'user' else heading
            humans.append(tracked_human_msg(k + 1, stamp, x, y, vxr, vyr, yaw, True, 1.0,
                                            [[1e-4, 0], [0, 1e-4]], 'gz_truth'))
        msg = TrackedHumanArray()
        msg.header.frame_id, msg.header.stamp = 'map', stamp
        msg.humans = humans
        self.pub_gt.publish(msg)
        if self.pub_tracked:
            self.pub_tracked.publish(msg)
        self.pub_markers.publish(humans_markers(humans, 'map', stamp, ns='ground_truth'))

    def _triggered(self):
        if self.trigger is None:
            return True
        try:
            tf = self.tf_buf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return False
        x, y, r = self.trigger
        return math.hypot(tf.transform.translation.x - x, tf.transform.translation.y - y) <= r

    def destroy_node(self):
        for n in self.names:
            self.cmd_pubs[n].publish(Twist())
        if self.bridge and self.bridge.poll() is None:
            os.killpg(self.bridge.pid, signal.SIGINT)
            try:
                self.bridge.wait(3)
            except subprocess.TimeoutExpired:
                os.killpg(self.bridge.pid, signal.SIGKILL)
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = GzHumanMover()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

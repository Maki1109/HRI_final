"""PER.08 – Nhận lệnh bằng giọng nói -> /hri/command (hri_msgs/HriCommand).

backend:=text   gõ câu lệnh trong terminal (stdin:=true) hoặc publish lên /hri/voice_text (std_msgs/String).
                Dùng khi chưa có micro / để demo dự phòng.
backend:=vosk   nhận dạng tiếng Việt offline bằng Vosk + micro (cần scripts/setup_extras.sh --voice).
                model_path: thư mục model (mặc định .pydeps/models/vosk-model-small-vn-0.4)
Tham số khác: require_wake_word (mặc định false), caller_xy [x, y] vị trí cố định của người dùng (phiên bản 1),
              device (chỉ số micro của sounddevice, -1 = mặc định), sample_rate.
"""
import json
import os
import queue
import sys
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from hri_msgs.msg import HriCommand
from hri_perception.core.commands import parse_command


class VoiceCommandNode(Node):
    def __init__(self):
        super().__init__('voice_command')
        self.declare_parameter('backend', 'text')
        self.declare_parameter('stdin', True)
        self.declare_parameter('require_wake_word', False)
        self.declare_parameter('caller_xy', [1.5, 2.2])
        default_model = os.path.join(os.environ.get('HRI_DIR', ''), '.pydeps', 'models', 'vosk-model-small-vn-0.4')
        self.declare_parameter('model_path', default_model)
        self.declare_parameter('device', -1)
        self.declare_parameter('sample_rate', 16000)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.wake = bool(g('require_wake_word'))
        xy = list(g('caller_xy'))
        self.caller = (float(xy[0]), float(xy[1])) if len(xy) == 2 else None
        self.pub = self.create_publisher(HriCommand, '/hri/command', 10)
        self.pub_heard = self.create_publisher(String, '/hri/voice/heard', 10)
        self.create_subscription(String, '/hri/voice_text', lambda m: self.handle_text(m.data, 'text'), 10)
        backend = g('backend')
        if backend == 'vosk':
            threading.Thread(target=self._vosk_loop, args=(g('model_path'), int(g('device')), int(g('sample_rate'))),
                             daemon=True).start()
        elif backend != 'text':
            raise ValueError('backend phải là text hoặc vosk')
        if g('stdin') and sys.stdin and sys.stdin.isatty():
            threading.Thread(target=self._stdin_loop, daemon=True).start()
        self.get_logger().info(f'voice_command sẵn sàng (backend={backend}, wake word={"bật" if self.wake else "tắt"})')

    def handle_text(self, text: str, modality: str = 'voice'):
        self.pub_heard.publish(String(data=text))
        cmd = parse_command(text, require_wake_word=self.wake)
        if cmd is None:
            self.get_logger().info(f'không hiểu: "{text}"')
            return None
        m = HriCommand()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.intent, m.target, m.modality = cmd.intent, cmd.target, modality
        m.confidence, m.raw_text = float(cmd.confidence), text
        if self.caller:
            m.caller_position.x, m.caller_position.y = self.caller
            m.caller_position_valid = True
        self.pub.publish(m)
        self.get_logger().info(f'"{text}" -> {cmd.intent}{" (" + cmd.target + ")" if cmd.target else ""}')
        return m

    def _stdin_loop(self):
        print('Gõ lệnh (vd: "con sen đến đây", "tìm kiện hàng jetson", "dừng lại") rồi Enter:', flush=True)
        for line in sys.stdin:
            if line.strip():
                self.handle_text(line.strip(), 'text')

    def _vosk_loop(self, model_path, device, rate):
        try:
            import sounddevice as sd
            from vosk import KaldiRecognizer, Model, SetLogLevel
        except ImportError as e:
            self.get_logger().error(f'Thiếu thư viện ({e}). Chạy: ./scripts/setup_extras.sh --voice')
            return
        if not os.path.isdir(model_path):
            self.get_logger().error(f'Không thấy model Vosk ở {model_path}. Chạy: ./scripts/setup_extras.sh --voice')
            return
        SetLogLevel(-1)
        rec = KaldiRecognizer(Model(model_path), rate)
        q = queue.Queue()

        def cb(indata, frames, t, status):
            q.put(bytes(indata))
        dev = None if device < 0 else device
        with sd.RawInputStream(samplerate=rate, blocksize=8000, device=dev, dtype='int16', channels=1, callback=cb):
            self.get_logger().info('Đang nghe micro...')
            while rclpy.ok():
                data = q.get()
                if rec.AcceptWaveform(data):
                    text = json.loads(rec.Result()).get('text', '').strip()
                    if text:
                        self.handle_text(text, 'voice')


def main():
    rclpy.init()
    node = VoiceCommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

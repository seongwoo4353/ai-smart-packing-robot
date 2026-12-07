"""말하는 작은 노드: /alert · /looping/say 를 듣고 짧게 말함 (docs/2026-12-02-보이는물건주문-음성-설계.md).

  ros2 run packing_looping speaker --ros-args -p tts:=auto      # auto(edge → 로그) · edge · console
받음  /alert        {"code", "text", ...}  speech.SPEAK_CODES 에 있는 것만
      /looping/say  말할 문장 (보이는 물건 주문 · 사람 확인 필요 · 안전 정지)
"""
import json
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from ..speech import SpeechQueue, alert_to_speech, make_engine


class Speaker(Node):
    def __init__(self):
        super().__init__("looping_speaker")
        backend = self.declare_parameter("tts", "auto").value
        voice = self.declare_parameter("voice", "").value
        log = self.get_logger().info
        self.engine = make_engine(backend, log, voice)
        self.q = SpeechQueue(time.monotonic)
        self.cv = threading.Condition()
        self.create_subscription(String, "/alert", self.on_alert, 10)
        self.create_subscription(String, "/looping/say", self.on_say, 10)
        threading.Thread(target=self._worker, daemon=True).start()
        log(f"말하기 준비 (엔진 {self.engine.name})")

    def on_alert(self, msg: String):
        try:
            d = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        self._put(alert_to_speech(d))

    def on_say(self, msg: String):
        self._put(msg.data.strip())

    def _put(self, text):
        with self.cv:
            if self.q.put(text):
                self.cv.notify()

    def _worker(self):
        while rclpy.ok():
            with self.cv:
                text = self.q.get()
                if text is None:
                    self.cv.wait(0.5)
                    continue
            try:
                self.engine.speak(text)
            except Exception as e:                      # 소리가 안 나도 노드는 계속
                self.get_logger().warn(f"말하기 실패 ({type(e).__name__}: {e}) — {text}")


def main():
    rclpy.init()
    node = Speaker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

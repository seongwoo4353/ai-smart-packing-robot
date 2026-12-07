"""안내 방송 노드 (2026-11-29): 작업 상황에 맞는 문장을 스피커로 말한다. 문장 고르기는 announce.py, 소리는 speech.py.

  ros2 run ui announcer                                   # tts:=auto (edge-tts → openai → 로그)
  ros2 run ui announcer --ros-args -p tts:=console        # 소리 없이 로그만
  ros2 launch cobot2_bringup system.launch.py announce:=edge

Sub : /alert · /plan/preview (latched) · /pack/_action/feedback · /pack/_action/status
Pub : /announce  std_msgs/String  말한 문장 (화면 · 기록용)
/response (음성 주문 대답) 는 음성 노드가 말하므로 듣지 않는다.
"""
from __future__ import annotations

import json
import queue
import threading

import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from ui.announce import Announcer
from ui.speech import Speaker, make_engine

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class AnnouncerNode(Node):
    def __init__(self, speaker: Speaker | None = None):
        super().__init__("announcer")
        for name, value in (("tts", "auto"), ("voice", ""), ("cache_dir", "~/.cache/cobot2_tts"),
                            ("confirm_required", True), ("progress", True), ("repeat_s", 4.0), ("max_queue", 4),
                            ("say_done", False)):   # 적재 확인(CV) 음성과 겹치지 않게 제어 성공은 말하지 않음 (2026-11-30)
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value   # noqa: E731
        self.speaker = speaker or Speaker(make_engine(p("tts"), p("voice"), log=self.get_logger().warn),
                                          p("cache_dir"), log=self.get_logger().info)
        self.logic = Announcer(bool(p("confirm_required")), bool(p("progress")), float(p("repeat_s")),
                               say_done=bool(p("say_done")))
        self.max_queue = int(p("max_queue"))
        self.q: queue.Queue = queue.Queue()
        self.pub = self.create_publisher(String, "/announce", 10)
        self.create_subscription(String, "/alert", self.on_alert, 10)
        self.create_subscription(GoalStatusArray, "/pack/_action/status", self.on_status, 10)
        try:
            from packing_interfaces.action import Pack
            from packing_interfaces.msg import PackingPlan
            self.create_subscription(PackingPlan, "/plan/preview", lambda m: self.say(self.logic.on_plan(m)), LATCHED)
            self.create_subscription(Pack.Impl.FeedbackMessage, "/pack/_action/feedback",
                                     lambda m: self.say(self.logic.on_feedback(m.feedback, bytes(m.goal_id.uuid))), 10)
        except ImportError:
            self.get_logger().warn("packing_interfaces 없음 → 계획 · 진행 안내는 빠짐")
        self.create_timer(0.2, lambda: self.say(self.logic.tick()))
        threading.Thread(target=self._worker, daemon=True).start()
        self.get_logger().info(f"안내 방송 준비 (엔진 {self.speaker.name})")

    def on_alert(self, msg):
        try:
            d = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            d = {"text": msg.data}
        self.say(self.logic.on_alert(d if isinstance(d, dict) else {"text": str(d)}))

    def on_status(self, msg):
        self.say(self.logic.on_status([(bytes(s.goal_info.goal_id.uuid), int(s.status)) for s in msg.status_list]))

    def say(self, texts):
        for t in texts:
            # 밀리면 오래된 진행 안내는 버린다 (실패 · 완료 같은 최신 상황이 늦게 나오지 않게)
            while self.q.qsize() >= self.max_queue:
                try:
                    self.q.get_nowait()
                except queue.Empty:
                    break
            self.q.put(t)
            self.pub.publish(String(data=t))

    def _worker(self):
        while True:
            self.speaker.speak(self.q.get())


def main(args=None):
    rclpy.init(args=args)
    node = AnnouncerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

"""음성 주문 노드 (Phase 1 기초).

흐름: (선택) 호출어 "hello rokey" → VAD 녹음 → STT → LLM 주문 분석 → 주문 JSON

- Service  /voice/order   (std_srvs/Trigger) : 한 번 듣고 주문 JSON 문자열을 message 로 돌려줌
- Topic    /stt/text      (std_msgs/String)  : STT 결과 문장
- Topic    /order         (std_msgs/String)  : 주문 JSON (status == "ok" 일 때만)

토픽 · 서비스 이름과 형식은 docs/인터페이스.md 기준 "제안" 상태.
기존 /get_keyword 노드(제어 파트가 사용 중)는 건드리지 않는다.
"""
import datetime
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from openai import OpenAI

from voice_processing.config import (
    DEFAULT_ITEM_NAMES, DEFAULT_LLM_MODEL, DEFAULT_STT_MODEL, load_api_key,
)
from voice_processing.order_parser import OrderParser
from voice_processing.speech_to_text import SpeechToText
from voice_processing.vad_recorder import VadRecorder


class VoiceOrderNode(Node):
    def __init__(self):
        super().__init__("voice_order_node")
        self.declare_parameter("stt_model", DEFAULT_STT_MODEL)
        self.declare_parameter("llm_model", DEFAULT_LLM_MODEL)
        self.declare_parameter("item_names", DEFAULT_ITEM_NAMES)
        self.declare_parameter("use_wakeword", True)
        self.declare_parameter("wakeword_timeout", 30.0)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        client = OpenAI(api_key=load_api_key())
        items = list(p("item_names"))
        self.stt = SpeechToText(client, model=p("stt_model"), item_names=items)
        self.parser = OrderParser(client, item_names=items, model=p("llm_model"))
        self.recorder = VadRecorder(log=self.get_logger().info)
        self.use_wakeword = p("use_wakeword")
        self.wakeword_timeout = p("wakeword_timeout")
        self.wakeword = None
        if self.use_wakeword:
            from voice_processing.wakeup_word import WakeupWord
            self.wakeword = WakeupWord()

        self.run_seq = 0
        self.stt_pub = self.create_publisher(String, "/stt/text", 10)
        self.order_pub = self.create_publisher(String, "/order", 10)
        self.create_service(Trigger, "/voice/order", self.handle_order)
        self.get_logger().info(
            f"voice_order_node 준비 (STT={p('stt_model')}, LLM={p('llm_model')}, "
            f"호출어={'사용' if self.use_wakeword else '안 씀'}, 물건={items})"
        )

    def next_run_id(self):
        # 회차 ID 규칙(제안): YYYY-MM-DD_NNN. 최종 번호 부여는 DB 파트와 협의 필요.
        self.run_seq += 1
        return f"{datetime.date.today().isoformat()}_{self.run_seq:03d}"

    def wait_wakeword(self):
        self.wakeword.open()
        try:
            t0 = time.monotonic()
            while time.monotonic() - t0 < self.wakeword_timeout:
                if self.wakeword.is_wakeup():
                    return True
            return False
        finally:
            self.wakeword.close()

    def handle_order(self, request, response):
        response.success = False
        try:
            if self.use_wakeword and not self.wait_wakeword():
                response.message = "wakeword_timeout"
                return response
            audio = self.recorder.record()
            if audio is None:
                response.message = "no_speech"
                return response
            text = self.stt.transcribe(audio)
            self.get_logger().info(f"STT: {text}")
            self.stt_pub.publish(String(data=text))

            order = self.parser.parse(text, self.next_run_id())
        except Exception as e:  # API 오류로 노드가 죽지 않게 한다
            self.get_logger().error(f"음성 주문 처리 실패: {type(e).__name__}: {e}")
            response.message = "error"
            return response

        payload = json.dumps(order, ensure_ascii=False)
        self.get_logger().info(f"주문: {payload}")
        if order["status"] == "ok":
            self.order_pub.publish(String(data=payload))
        response.success = order["status"] == "ok"
        response.message = payload
        return response


def main():
    rclpy.init()
    node = VoiceOrderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

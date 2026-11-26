"""음성 주문 노드 (Phase 1). 대화 흐름: docs/대화흐름.md

호출어(hello_rokey 모델) → TTS·UI "네, 말씀하세요." → VAD 녹음 → STT → 해석
  - 정지 · 취소   → TTS·UI 안내 + /voice/command 발행 (실제 동작은 voice_commands.on_* 빈칸)
  - ok           → 수량 확인 → TTS·UI "시작하겠습니다." + /order 발행
  - 수량 부족     → TTS·UI 안내 → 다시 듣기 (N회까지)
  - 되묻기        → TTS·UI 질문 → 다시 듣기 (N회까지)
  - 주문 아님     → TTS·UI 안내 → 다시 듣기 (N회까지)
  - 말 없음 · 오류 → TTS·UI 안내 → 대기

ROS 인터페이스 (모두 제안, Phase 1 임시로 std 타입 사용)
- Service  /voice/order          std_srvs/Trigger  : 한 번의 대화를 실행, 마지막 해석 결과 JSON 을 message 로 돌려줌
- Topic    /stt/text             std_msgs/String   : STT 문장
- Topic    /order                std_msgs/String   : 주문 JSON (ok 일 때만)
- Topic    /db/order             std_msgs/String   : DB Order 기록 JSON (order_status 가 ok 일 때만, order_id 는 이 노드가 만든다)
- Topic    /response             std_msgs/String   : 응답 JSON {"kind", "text", "order"} → UI
           (인터페이스 초안은 Service 지만, 전용 srv 가 생기기 전까지 Topic 으로 임시 운영)
- Topic    /voice/command        std_msgs/String   : "stop" / "cancel"
- Topic    /perception/inventory std_msgs/String   : (구독) 선반 위 수량 JSON {"계란": 2}
- Topic    /ui/box_select        std_msgs/String   : (구독) 선택한 상자 "small"/"medium"/"large"
"""
import json
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from openai import OpenAI

from voice_processing import voice_commands
from voice_processing.config import (
    DEFAULT_ITEM_NAMES, DEFAULT_LLM_MODEL, DEFAULT_STT_MODEL, DEFAULT_TTS_BACKEND,
    MAX_CLARIFY, RESPONSES, load_api_key,
)
from voice_processing.count_check import check_counts, mismatch_message
from voice_processing.interpret import interpret
from voice_processing.order_parser import OrderParser
from voice_processing.order_record import new_order_id, should_save, to_db_record
from voice_processing.speech_to_text import SpeechToText, is_noise_text
from voice_processing.tts import SafeTTS, make_tts
from voice_processing.vad_recorder import VadRecorder

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class VoiceOrderNode(Node):
    def __init__(self):
        super().__init__("voice_order_node")
        self.declare_parameter("stt_model", DEFAULT_STT_MODEL)
        self.declare_parameter("llm_model", DEFAULT_LLM_MODEL)
        self.declare_parameter("item_names", DEFAULT_ITEM_NAMES)
        self.declare_parameter("use_wakeword", True)
        self.declare_parameter("wakeword_timeout", 30.0)
        self.declare_parameter("tts_backend", DEFAULT_TTS_BACKEND)
        self.declare_parameter("max_clarify", MAX_CLARIFY)
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        client = OpenAI(api_key=load_api_key())
        items = list(p("item_names"))
        self.stt = SpeechToText(client, model=p("stt_model"), item_names=items)
        self.parser = OrderParser(client, item_names=items, model=p("llm_model"))
        self.recorder = VadRecorder(log=self.get_logger().info)
        self.tts = SafeTTS(make_tts(p("tts_backend"), client=client, log=self.get_logger().info),
                           log=self.get_logger().warn)
        self.max_clarify = int(p("max_clarify"))
        self.use_wakeword = p("use_wakeword")
        self.wakeword_timeout = p("wakeword_timeout")
        self.wakeword = None
        if self.use_wakeword:
            from voice_processing.wakeup_word import WakeupWord  # hello_rokey 모델
            self.wakeword = WakeupWord()

        self.busy = threading.Lock()
        self.inventory = None   # 인지 정보가 오기 전에는 수량 확인을 건너뛴다
        self.box = None

        self.stt_pub = self.create_publisher(String, "/stt/text", 10)
        self.order_pub = self.create_publisher(String, "/order", 10)
        self.resp_pub = self.create_publisher(String, "/response", 10)
        self.cmd_pub = self.create_publisher(String, "/voice/command", 10)
        self.db_pub = self.create_publisher(String, "/db/order", 10)   # 제안: db_server 가 받아 MongoDB 에 저장
        sub_group = ReentrantCallbackGroup()
        self.create_subscription(String, "/perception/inventory", self.on_inventory, LATCHED,
                                 callback_group=sub_group)
        self.create_subscription(String, "/ui/box_select", self.on_box, LATCHED,
                                 callback_group=sub_group)
        self.create_service(Trigger, "/voice/order", self.handle_order,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(
            f"voice_order_node 준비 (STT={p('stt_model')}, LLM={p('llm_model')}, "
            f"TTS={self.tts.name}, 호출어={'hello_rokey' if self.use_wakeword else '안 씀'}, 물건={items})"
        )

    # ---------- 구독 ----------
    def on_inventory(self, msg):
        try:
            self.inventory = json.loads(msg.data)
            self.get_logger().info(f"선반 위 수량 갱신: {self.inventory}")
        except json.JSONDecodeError:
            self.get_logger().warn(f"/perception/inventory JSON 아님: {msg.data}")

    def on_box(self, msg):
        self.box = msg.data
        self.get_logger().info(f"상자 선택: {self.box}")

    # ---------- 응답 ----------
    def respond(self, kind, text, order=None):
        """TTS 와 UI(/response) 에 같은 문장을 보낸다."""
        self.resp_pub.publish(String(data=json.dumps(
            {"kind": kind, "text": text, "order": order}, ensure_ascii=False)))
        self.tts.speak(text)

    def save_to_db(self, order):
        """order_status 가 ok 인 주문만 DB 로 보낸다."""
        if not should_save(order):
            return False
        record = to_db_record(order)
        self.db_pub.publish(String(data=json.dumps(record, ensure_ascii=False)))
        self.get_logger().info(f"DB 로 보냄 (/db/order): {record}")
        return True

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

    # ---------- 대화 한 번 ----------
    def handle_order(self, request, response):
        response.success = False
        if not self.busy.acquire(blocking=False):
            response.message = "busy"
            return response
        try:
            result = self.converse()
        except Exception as e:  # API 오류로 노드가 죽지 않게 한다
            self.get_logger().error(f"음성 처리 실패: {type(e).__name__}: {e}")
            self.respond("error", RESPONSES["error"])
            result = {"order_status": "error"}
        finally:
            self.busy.release()
        response.success = result.get("order_status") == "ok"
        response.message = json.dumps(result, ensure_ascii=False)
        return response

    def converse(self):
        if self.use_wakeword:
            if not self.wait_wakeword():
                return {"order_status": "wakeword_timeout"}
        self.respond("wake", RESPONSES["wake"])

        order = {"order_status": "no_speech"}
        for attempt in range(self.max_clarify + 1):
            audio = self.recorder.record()
            if audio is None:
                self.respond("no_speech", RESPONSES["no_speech"])
                return {"order_status": "no_speech"}
            text = self.stt.transcribe(audio)
            self.get_logger().info(f"STT: {text}")
            if is_noise_text(text):
                # 소음 · 무음을 잘못 녹음한 경우: LLM 에 보내지 않고 다시 듣는다 (시도 횟수에는 포함)
                self.get_logger().info("소음으로 판단 → 다시 듣기")
                continue
            self.stt_pub.publish(String(data=text))

            order = interpret(text, self.parser)
            status = order["order_status"]
            self.get_logger().info(f"해석: {json.dumps(order, ensure_ascii=False)}")

            if status in (voice_commands.STOP, voice_commands.CANCEL):
                self.cmd_pub.publish(String(data=status))
                (voice_commands.on_stop if status == voice_commands.STOP
                 else voice_commands.on_cancel)(self)   # 실제 동작은 비워 둠
                self.respond(status, RESPONSES[status], order)
                return order

            if status == "ok":
                short = check_counts(order["items"], self.inventory)
                if short:
                    order["order_status"] = "count_mismatch"
                    order["count_mismatch"] = short
                    self.respond("count_mismatch", mismatch_message(short), order)
                    continue
                order["box"] = self.box             # UI 에서 고른 상자
                order["order_id"] = new_order_id()  # 확정된 주문에만 ID 를 붙인다
                payload = json.dumps(order, ensure_ascii=False)
                self.order_pub.publish(String(data=payload))
                self.save_to_db(order)
                self.respond("start", RESPONSES["start"], order)
                return order

            if status == "need_clarification":
                self.respond("clarify", order["question"], order)
            else:  # not_order
                self.respond("not_order", RESPONSES["not_order"], order)

        if order["order_status"] == "no_speech":   # 끝까지 소음만 들림
            self.respond("no_speech", RESPONSES["no_speech"])
            return order
        self.respond("clarify_over", RESPONSES["clarify_over"], order)
        return order


def main():
    rclpy.init()
    node = VoiceOrderNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

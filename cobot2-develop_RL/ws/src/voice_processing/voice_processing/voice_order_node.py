"""음성 주문 노드 (Phase 1). 대화 흐름: docs/대화흐름.md

호출어(hello_rokey 모델) → TTS·UI "네, 말씀하세요." → VAD 녹음 → STT → 해석
  - 정지 · 취소 · 홈으로 · 직접 교시 → TTS·UI 안내 + /voice/command 발행 (실제 동작은 manual_control 노드)
  - ok           → 수량 확인 → TTS·UI "시작하겠습니다." + /order 발행
  - 수량 부족     → TTS·UI 안내 → 다시 듣기 (N회까지)
  - 되묻기        → TTS·UI 질문 → 다시 듣기 (N회까지)
  - 주문 아님     → TTS·UI 안내 → 다시 듣기 (N회까지)
  - 말 없음 · 오류 → TTS·UI 안내 → 대기

ROS 인터페이스 (모두 제안, Phase 1 임시로 std 타입 사용)
- Service  /voice/order          std_srvs/Trigger  : 한 번의 대화를 실행, 마지막 해석 결과 JSON 을 message 로 돌려줌
                                                      (auto_listen 일 때는 이미 항상 듣고 있어서 "auto_listen" 만 돌려줌)

파라미터 auto_listen (기본 true): 노드가 켜지면 서비스 호출 없이 바로 호출어를 듣고,
대화가 끝나면 다시 호출어 대기로 돌아간다. false 면 예전처럼 /voice/order 를 불러야 듣는다.
- Topic    /stt/text             std_msgs/String   : STT 문장
- Topic    /order                std_msgs/String   : 주문 JSON (ok 일 때만)
- Topic    /db/order             std_msgs/String   : DB Order 기록 JSON (order_status 가 ok 일 때만, order_id 는 이 노드가 만든다)
- Topic    /response             std_msgs/String   : 응답 JSON {"kind", "text", "order"} → UI
           (인터페이스 초안은 Service 지만, 전용 srv 가 생기기 전까지 Topic 으로 임시 운영)
- Topic    /voice/command        std_msgs/String   : "stop" / "cancel" / "home" / "teach" (받는 쪽: manual_control)
- Topic    /perception/inventory std_msgs/String   : (구독) 선반 위 수량 JSON {"빼빼로": 2}
- Topic    /alert                std_msgs/String   : (구독, 2026-11-29) 계획 알림 JSON {"code", ...}
           ORDER_DONE → 작업 중 상태 풀기 + 선반 수량 비우기 (담은 물건이 아직 있다고 보지 않게)
           그 밖에 주문을 끝내는 알림(실패 · 취소) → 작업 중 상태 풀기
  작업 중(/order 를 보낸 뒤 끝 알림 전)에 새 주문 → "지금 포장 작업 중이에요" (정지 · 취소 · 홈 명령은 그대로 받음)
  상자는 계획이 자동으로 고른다 (결정 2026-11-27). 음성은 상자를 인식하지 않는다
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
# 계획 /alert code: 주문이 아직 진행 중인 알림 (나머지 code 는 모두 주문을 끝낸다: 실패 · 취소 · 완료)
ORDER_GOING_CODES = ("BOX_SELECTED", "ITEMS_LEFT", "BOX_FULL", "ORDER_BUSY", "HIDDEN_FOUND", "HIDDEN_NO_SPACE")
ORDER_END_CODES = ("ORDER_DONE", "ORDER_CANCELLED", "USER_CANCELLED")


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
        self.declare_parameter("auto_listen", True)       # 켜지면 바로 듣기 (서비스 호출 불필요)
        self.declare_parameter("listen_log_sec", 2.0)     # 호출어 대기 중 진행 로그 간격
        self.declare_parameter("tts_voice", "")           # edge: 비우면 ko-KR-SunHiNeural
        self.declare_parameter("tts_cache_dir", "~/.cache/cobot2_tts")
        self.declare_parameter("busy_timeout_s", 1800.0)  # 끝 알림이 안 와도 이 시간 뒤에는 새 주문을 받음
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        client = OpenAI(api_key=load_api_key())
        items = list(p("item_names"))
        self.stt = SpeechToText(client, model=p("stt_model"), item_names=items)
        self.parser = OrderParser(client, item_names=items, model=p("llm_model"))
        self.recorder = VadRecorder(log=self.get_logger().info)
        self.tts = SafeTTS(make_tts(p("tts_backend"), client=client, log=self.get_logger().info,
                                    voice=p("tts_voice"), cache_dir=p("tts_cache_dir")),
                           log=self.get_logger().warn)
        self.max_clarify = int(p("max_clarify"))
        self.use_wakeword = p("use_wakeword")
        self.wakeword_timeout = p("wakeword_timeout")
        self.auto_listen = bool(p("auto_listen"))
        self.listen_log_sec = float(p("listen_log_sec"))
        if self.auto_listen and not self.use_wakeword:
            self.get_logger().warn("auto_listen 은 호출어(use_wakeword)가 있어야 동작 → 끔")
            self.auto_listen = False
        self.wakeword = None
        if self.use_wakeword:
            from voice_processing.wakeup_word import THRESHOLD, WakeupWord  # hello_rokey 모델
            self.wakeword = WakeupWord()
            self.wake_threshold = THRESHOLD

        self.busy = threading.Lock()
        self.inventory = None   # 인지 정보가 오기 전에는 수량 확인을 건너뛴다
        self.working_since = None   # /order 를 보낸 시각. 계획의 끝 알림(ORDER_DONE · 실패 · 취소)이 오면 None
        self.busy_timeout_s = float(p("busy_timeout_s"))

        self.stt_pub = self.create_publisher(String, "/stt/text", 10)
        self.order_pub = self.create_publisher(String, "/order", 10)
        self.resp_pub = self.create_publisher(String, "/response", 10)
        self.cmd_pub = self.create_publisher(String, "/voice/command", 10)
        self.db_pub = self.create_publisher(String, "/db/order", 10)   # 제안: db_server 가 받아 MongoDB 에 저장
        sub_group = ReentrantCallbackGroup()
        self.create_subscription(String, "/perception/inventory", self.on_inventory, LATCHED,
                                 callback_group=sub_group)
        self.create_subscription(String, "/alert", self.on_alert, 10, callback_group=sub_group)
        self.create_service(Trigger, "/voice/order", self.handle_order,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(
            f"voice_order_node 준비 (STT={p('stt_model')}, LLM={p('llm_model')}, "
            f"TTS={self.tts.name}, 호출어={'hello_rokey' if self.use_wakeword else '안 씀'}, 물건={items})"
        )
        if self.auto_listen:
            self.get_logger().info("auto_listen: 바로 듣기 시작합니다. '헬로 로키'라고 불러 주세요")
            threading.Thread(target=self.auto_loop, daemon=True).start()
        else:
            self.get_logger().info(
                "듣기는 /voice/order 서비스를 부르면 시작됩니다 (UI 버튼 또는 "
                "ros2 service call /voice/order std_srvs/srv/Trigger)"
            )

    # ---------- 구독 ----------
    def on_inventory(self, msg):
        try:
            self.inventory = json.loads(msg.data)
            self.get_logger().info(f"선반 위 수량 갱신: {self.inventory}")
        except json.JSONDecodeError:
            self.get_logger().warn(f"/perception/inventory JSON 아님: {msg.data}")

    def on_alert(self, msg):
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        code = d.get("code", "") if isinstance(d, dict) else ""
        if code not in ORDER_END_CODES and (code in ORDER_GOING_CODES or d.get("kind") == "manual"):
            return
        if self.working_since is not None:
            self.get_logger().info(f"주문 끝 알림 ({code}) → 다음 주문을 받습니다")
        self.working_since = None
        if code == "ORDER_DONE":
            # 담은 물건이 선반에 아직 있다고 보지 않게 비운다 (다음 인식 때 다시 채워짐 → 그전엔 수량 확인 생략)
            self.inventory = None

    def is_working(self):
        if self.working_since is None:
            return False
        if time.monotonic() - self.working_since > self.busy_timeout_s:
            self.get_logger().warn(f"주문 끝 알림이 {self.busy_timeout_s:.0f}초 동안 없음 → 작업 중 상태 해제")
            self.working_since = None
            return False
        return True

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

    def wait_wakeword(self, quiet_timeout=False):
        """호출어를 기다린다. listen_log_sec 마다 마이크 소리 크기와 호출어 점수(최대)를 로그로 보여 준다."""
        log = self.get_logger()
        self.wakeword.open()
        if not quiet_timeout:
            log.info(f"'헬로 로키' 대기 중... (최대 {self.wakeword_timeout:.0f}초, 마이크={self.wakeword.stream.device})")
        try:
            t0 = last = time.monotonic()
            peak_conf, peak_rms = 0.0, 0.0
            while time.monotonic() - t0 < self.wakeword_timeout:
                hit = self.wakeword.is_wakeup()
                peak_conf = max(peak_conf, self.wakeword.last_confidence)
                peak_rms = max(peak_rms, self.wakeword.last_rms)
                if hit:
                    log.info(f"호출어 감지 (점수 {self.wakeword.last_confidence:.2f})")
                    return True
                now = time.monotonic()
                if now - last >= self.listen_log_sec:
                    # 소리 크기가 계속 0 근처면 마이크 입력이 안 들어오는 것 (VOICE_MIC_DEVICE 확인)
                    level = "소리 없음?" if peak_rms < 50 else ""
                    log.info(f"  듣는 중 {now - t0:4.1f}s | 소리 크기(RMS) {peak_rms:6.0f} {level}| "
                             f"호출어 점수 최대 {peak_conf:.2f} (기준 {self.wake_threshold})")
                    peak_conf, peak_rms, last = 0.0, 0.0, now
            if not quiet_timeout:
                log.info("호출어 대기 시간 초과")
            return False
        finally:
            self.wakeword.close()

    # ---------- 대화 한 번 ----------
    def auto_loop(self):
        """auto_listen: 호출어 대기 → 대화 → 다시 대기를 노드가 꺼질 때까지 반복."""
        log = self.get_logger()
        time.sleep(1.0)   # 구독 · 발행 준비
        log.info(f"'헬로 로키' 대기 중... ({self.listen_log_sec:.0f}초마다 소리 크기 · 호출어 점수 표시)")
        while rclpy.ok():
            with self.busy:
                try:
                    result = self.converse(quiet_timeout=True)
                except Exception as e:  # 오류가 나도 계속 듣는다
                    log.error(f"음성 처리 실패: {type(e).__name__}: {e}")
                    self.respond("error", RESPONSES["error"])
                    result = {"order_status": "error"}
            status = result.get("order_status")
            if status != "wakeword_timeout":
                log.info(f"대화 끝 ({status}) → 다시 '헬로 로키' 대기")
            if status == "error":
                time.sleep(2.0)   # API 오류가 계속될 때 너무 빨리 반복하지 않게

    def handle_order(self, request, response):
        response.success = False
        if self.auto_listen:
            response.message = "auto_listen: 이미 항상 듣고 있습니다. '헬로 로키'라고 불러 주세요"
            return response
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

    def converse(self, quiet_timeout=False):
        if self.use_wakeword:
            if not self.wait_wakeword(quiet_timeout=quiet_timeout):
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

            if status in voice_commands.COMMANDS:
                # 정지 · 취소 · 홈으로 · 직접 교시 → /voice/command. 실제 동작은 manual_control 노드
                self.cmd_pub.publish(String(data=status))
                voice_commands.on_command(self, status)
                self.respond(status, RESPONSES[status], order)
                return order

            if status == "ok" and self.is_working():
                order["order_status"] = "busy"
                self.respond("busy", RESPONSES["busy"], order)
                return order

            if status == "ok":
                short = check_counts(order["items"], self.inventory)
                if short:
                    order["order_status"] = "count_mismatch"
                    order["count_mismatch"] = short
                    self.respond("count_mismatch", mismatch_message(short), order)
                    continue
                order["order_id"] = new_order_id()  # 확정된 주문에만 ID 를 붙인다
                payload = json.dumps(order, ensure_ascii=False)
                self.working_since = time.monotonic()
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

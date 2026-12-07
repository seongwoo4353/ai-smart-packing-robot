"""Phase 1 간이 웹 UI (FastAPI + ROS 2): 사용자 모드 + 개발자 모드.

  ros2 run ui web_ui                          # http://localhost:8000
  ros2 run ui web_ui --port 8080
  ros2 run ui web_ui --no-gate                # 시스템 점검 없이도 주문 시작 허용 (예전 동작)
  UI_DEV_PIN=1234 ros2 run ui web_ui          # 개발자 모드 PIN (없으면 PIN 없이 열림, 화면에 경고)
  ros2 run ui web_ui --flow off               # 구조 화면(pack_ui) 끄기

구조 화면 (2026-11-30 통합: 예전 pack_ui :8090 화면을 이 서버 하나로 합침. 2026-12-01 흐름도 · LLM 지휘 → '구조' 하나)
- pack_ui 화면을 /flow 에 붙인다 (같은 프로세스 · 같은 포트 · 같은 rclpy 노드 · 같은 UI_DEV_PIN)
  구현 구조도 · 세부 흐름도 위 지금 동작 (mock · sim 에서는 새 지휘 가상 데모도). 조정 값 화면은 주석 처리 (API 는 남음)
- --robot --arm --vel --model-path --robot-yaml --repo-root 는 pack_ui 실물 시작값 판단에 그대로 넘긴다
  (cobot2_bringup system.launch.py 가 채움). pack_ui 가 없거나 fastapi 가 없으면 탭에 이유만 보인다

사용자 모드
- 상태 표시줄 (로봇 · 카메라 · DB · 음성 · 마이크), 준비 상태, 오늘 대시보드 (주문 · 완료 · 실패 · 상자)
- 음성 주문 시작                                    → Service /voice/order (std_srvs/Trigger)
  /system/health 가 ready 가 아니면 시작을 막는다 (--no-gate 또는 개발자 모드 "점검 무시"로 풀 수 있음)
- 정지 · 취소 버튼                                  → Topic /voice/command ("stop"/"cancel")
- 응답 · STT · 주문 · 알림 표시                     ← /response, /stt/text, /order, /alert
  (상자는 계획이 자동으로 고르고 /alert box_selected 로 알린다. 결정 2026-11-27, 화면 상자 선택 없음)
개발자 모드 (PIN)
- 자동 점검 상세 · 사람 확인 체크                   ← /system/health, → /system/confirm
- 그래프: 토픽 주기(Hz) · CPU · 메모리 (최근 5분)
- 노드 상태 (기대 노드 실행 여부 + 전체 노드), 노드 파라미터 보기 · 바꾸기 (= ros2 param list/get/set)
- 수동 조작: 멈춤 · 홈으로 · 직접 교시 · 취소 → /voice/command (음성 명령과 같은 토픽, 실행은 manual_control 노드)
  멈춤은 로봇 move_stop 도 직접 한 번 더 부른다. 조작 상태 ← /manual_control/state
- (테스트용) 선반 위 수량 입력                      → Topic /perception/inventory (인지 노드가 생기면 뺀다)

화면 개선 (2026-11-30, 디자인 시안 반영)
- --run (cobot2_bringup 이 넘기는 JSON: 모드 · 층별 스위치 · 경고) → 머리의 MOCK / SIM / REAL 표시,
  상태 칩 '이 모드에서 안 씀', 개발자 '실행 설정'. 없으면 --robot 으로 모드를 짐작한다
- 글로 주문 (음성이 꺼진 mock · sim 만)        → /order · /db/order (fake_order 와 같은 형식)
- 사람 확인 (실물 계획 확인 카드의 안전 확인)   → /system/confirm (개발자 PIN 없이 체크만, 해제 · 초기화는 개발자)
- 관절 값                                       ← /<ns>/joint_states (sensor_msgs 가 있을 때)

토픽 이름 · 형식은 docs/인터페이스.md 의 제안이며, Phase 1 은 std 타입 + JSON 문자열로 임시 운영한다.
"""
import argparse
import hmac
import json
import math
import os
import re
import subprocess
import threading
import time
from collections import deque

import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from fastapi import Depends, FastAPI, Header, HTTPException
from fastapi.responses import FileResponse, RedirectResponse, Response
from pydantic import BaseModel

from ui.dev_tools import ParamClient, robot_move_stop
from ui.plan_view import plan_summary, should_ask
from ui.scene_view import decode_scene

try:   # 계획 미리 보기 · 확인 (packing_interfaces 가 빌드돼 있어야 함)
    from packing_interfaces.action import Pack
    from packing_interfaces.msg import PackingPlan
    from packing_interfaces.srv import PlanConfirm
except ImportError:   # pragma: no cover
    Pack = None
    PackingPlan = PlanConfirm = None

try:   # 개발자 화면 관절 값 (없으면 칸만 비움)
    from sensor_msgs.msg import JointState
except ImportError:   # pragma: no cover
    JointState = None

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
HEALTH_STALE_SEC = 5.0       # 이 시간 넘게 /system/health 가 없으면 점검 노드가 꺼진 것으로 본다
METRIC_HISTORY = 300         # 그래프용 기록 개수 (1초마다 → 5분)
ROBOT_NS = os.environ.get("UI_ROBOT_NS", "dsr01")
MODE_OF_ROBOT = {"none": "mock", "virtual": "sim", "real": "real"}
TEXT_ORDER_MODES = ("mock", "sim")    # 글로 주문은 가짜 동작 · 가상 로봇에서만 (실물은 음성 주문)
ITEM_RE = re.compile(r"([^\s\d,·]+)\s*(\d+)\s*개?")
PARTICLE_RE = re.compile(r"(이랑|랑|하고|와|과)$")


def run_info(run_json: str = "", robot: str = "none", arm: str = "false") -> dict:
    """--run JSON (cobot2_bringup) → 화면용 실행 정보. 없으면 --robot 으로 모드를 짐작한다."""
    info = {}
    if run_json:
        try:
            info = json.loads(run_json)
        except json.JSONDecodeError:
            info = {"warnings": ["--run 값이 JSON 이 아님"]}
    sw = info.get("switches") or {}
    robot = sw.get("robot", robot)
    mode = info.get("mode") or MODE_OF_ROBOT.get(robot, "mock")
    arm_on = info["arm"] if "arm" in info else str(arm).lower() in ("1", "true", "yes", "on")
    moves = robot == "virtual" or (robot == "real" and arm_on)
    return {"mode": mode, "robot": robot, "arm": bool(arm_on), "moves_real_robot": robot == "real" and bool(arm_on),
            "moves": moves, "switches": sw, "warnings": list(info.get("warnings", [])),
            "host": info.get("host", ""), "model_path": info.get("model_path", ""), "vel": info.get("vel", ""),
            "text_order": mode in TEXT_ORDER_MODES and sw.get("voice", "off") != "on",
            # 2026-11-30: 집으러 내려가기 직전 손목 카메라 확인 (bringup vision:=auto|on|off) · 그리퍼 모드
            "vision": bool(info.get("vision", False)), "gripper": info.get("gripper", "")}


def parse_text_order(text: str) -> list:
    """'빼빼로 2, 오레오 1개' → [{"name": "빼빼로", "count": 2}, ...]. '이름 숫자' 짝만 읽고, 없으면 [] (선반 위 전부).

    가짜 동작 · 가상 로봇에서 마이크 · LLM 없이 주문을 넣는 용도라 문장 이해는 하지 않는다."""
    items = []
    for name, cnt in ITEM_RE.findall(text or ""):
        name = PARTICLE_RE.sub("", name)
        if name and int(cnt) > 0:
            items.append({"name": name, "count": int(cnt)})
    return items


def build_text_order(text: str, mode: str = "simple") -> dict:
    """음성 노드 converse() ok 분기 · fake_order 와 같은 주문 형식."""
    now = time.localtime()
    order_id = time.strftime("%Y-%m-%d_%H%M%S", now) + "_" + os.urandom(3).hex()
    return {"raw_text": text or "(화면 글 주문)", "order_status": "ok", "mode": mode,
            "items": parse_text_order(text), "exclude": [], "valuables": [], "conditions": [],
            "question": "", "order_id": order_id}


GPU_CMD = ["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,memory.total", "--format=csv,noheader,nounits"]


def read_gpu(run=subprocess.run) -> dict | None:
    """첫 GPU 사용률 · 메모리 (2026-12-01 개발자 화면). nvidia-smi 가 없거나 늦거나 이상하면 None."""
    try:
        r = run(GPU_CMD, capture_output=True, text=True, timeout=1.0)
    except (OSError, subprocess.SubprocessError):
        return None
    if getattr(r, "returncode", 1) != 0 or not r.stdout.strip():
        return None
    try:
        util, used, total = (float(x) for x in r.stdout.strip().splitlines()[0].split(","))
    except ValueError:
        return None
    return {"util": util, "mem_used_mb": used, "mem_total_mb": total,
            "mem_pct": round(100.0 * used / total, 1) if total > 0 else 0.0}


def flow_charts(bus) -> dict:
    """개발자 그래프 데이터 (pack_ui 소식에서): ① 이번 주문 놓기 잔차 · ② 최근 10건 단계별 걸린 시간 · ③ 최근 300 제어 주기.
    주문이 새로 시작되면 (struct stage == scan) 잔차를 비운다."""
    out = {"residual": [], "stages": [], "loop": []}
    if bus is None:
        return out
    for e in bus.since(0, limit=1_000_000):
        t = e.get("type")
        if t == "struct" and e.get("stage") == "scan":
            out["residual"] = []
        elif t == "residual":
            out["residual"].append(dict(e.get("data", {})))
        elif t == "order_done" and isinstance(e.get("data", {}).get("stage_s"), dict):
            out["stages"].append(dict(e["data"]["stage_s"]))
        elif t == "loop":
            out["loop"].append({**e.get("data", {}), "t": e.get("wall")})
    out["stages"], out["loop"] = out["stages"][-10:], out["loop"][-300:]
    return out


def _static_dir():
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
    if os.path.isdir(here):
        return here
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("ui"), "static")


class UiBridge(Node):
    """웹 요청 ↔ ROS 2 토픽 · 서비스 중계."""

    def __init__(self, gate=True, run=None):
        super().__init__("web_ui")
        self.run = run or run_info()
        self.lock = threading.Lock()
        self.events = deque(maxlen=50)     # 응답 · 알림 기록 (최근 50개)
        self.state = {"last_order": None, "last_stt": None,
                      "listening": False, "inventory": None}
        self.gate = gate                   # True: ready 가 아니면 주문 시작 막기
        self.gate_override = False         # 개발자 모드 "점검 무시"
        self.health = None
        self.health_at = 0.0
        self.manual = None
        self.metrics = deque(maxlen=METRIC_HISTORY)
        self.gpu = None                    # read_gpu() 1초마다 (없으면 None)
        self.flow_bus = None               # /flow 에 붙인 pack_ui 앱의 소식 (그래프 ①②③)
        self.day = time.strftime("%Y-%m-%d")
        self.stats = self._empty_stats()
        self.seen_goals = set()
        self.params = ParamClient(self)
        # GPU: 1초마다 nvidia-smi (ROS 콜백을 막지 않게 따로 스레드). 안 되면 5초마다 다시 (드라이버 첫 호출이 느릴 때가 있음)
        threading.Thread(target=self._gpu_loop, daemon=True, name="gpu").start()

        self.inv_pub = self.create_publisher(String, "/perception/inventory", LATCHED)
        self.cmd_pub = self.create_publisher(String, "/voice/command", 10)
        self.confirm_pub = self.create_publisher(String, "/system/confirm", 10)
        self.create_subscription(String, "/response", self.on_response, 10)
        self.create_subscription(String, "/order", self.on_order, 10)
        self.create_subscription(String, "/stt/text", self.on_stt, 10)
        self.create_subscription(String, "/alert", self.on_alert, 10)
        self.create_subscription(String, "/system/health", self.on_health, LATCHED)
        self.create_subscription(GoalStatusArray, "/pack/_action/status", self.on_pack_status, 10)
        self.create_subscription(String, "/manual_control/state", self.on_manual_state, LATCHED)
        self.voice_cli = self.create_client(Trigger, "/voice/order")
        self.order_pub = self.create_publisher(String, "/order", 10)
        self.db_order_pub = self.create_publisher(String, "/db/order", 10)
        self.joints = None
        if JointState is not None:
            self.create_subscription(JointState, f"/{ROBOT_NS}/joint_states", self.on_joints, 10)
        # 계획 미리 보기 → 화면 "네 / 아니오" → /plan/confirm (2026-11-29 통합, tkinter 팝업과 같은 규칙)
        self.plan = None                   # 마지막 계획 요약 (plan_view.plan_summary)
        self.plan_pending = False          # 사용자 답을 기다리는 중
        self.plan_asked = set()
        if PackingPlan is not None:
            self.create_subscription(PackingPlan, "/plan/preview", self.on_plan, LATCHED)
            self.plan_cli = self.create_client(PlanConfirm, "/plan/confirm")
        else:
            self.plan_cli = None
        # 3D 화면 (2026-11-29 통합): 인지 장면 (/perception/scene, latched) + 지금 담는 물건 (/pack feedback)
        self.scene_meta, self.scene_points, self.scene_image = None, b"", None
        self.progress = None
        self.create_subscription(String, "/perception/scene", self.on_scene, LATCHED)
        if Pack is not None:
            self.create_subscription(Pack.Impl.FeedbackMessage, "/pack/_action/feedback", self.on_pack_feedback, 10)

    @staticmethod
    def _empty_stats():
        # done · failed · canceled = /pack goal 수 (물건마다 goal). orders_done = 끝난 주문 수 (ORDER_DONE)
        return {"orders": 0, "done": 0, "failed": 0, "canceled": 0, "orders_done": 0, "last_box": None,
                "last_done_at": None}

    def _roll_day(self):
        today = time.strftime("%Y-%m-%d")
        if today != self.day:
            self.day, self.stats = today, self._empty_stats()

    # ---------- ROS → 화면 ----------
    def _add_event(self, kind, text, extra=None):
        with self.lock:
            self.events.append({"t": time.strftime("%H:%M:%S"), "kind": kind,
                                "text": text, "extra": extra})

    def on_response(self, msg):
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            d = {"kind": "response", "text": msg.data, "order": None}
        self._add_event(d.get("kind", "response"), d.get("text", ""), d.get("order"))

    def on_order(self, msg):
        with self.lock:
            self._roll_day()
            self.state["last_order"] = json.loads(msg.data)
            self.stats["orders"] += 1

    def on_stt(self, msg):
        with self.lock:
            self.state["last_stt"] = msg.data

    def on_alert(self, msg):
        # 계획 노드는 JSON {"kind", "text", "order_id", "code"} 를 보낸다 (2026-11-27 통합).
        # 예: kind = box_selected → "2호 상자를 사용합니다. 작업 위치에 놓아 주세요." / plan_failed → 실패 이유
        text, kind, d = msg.data, None, {}
        try:
            d = json.loads(msg.data)
            if isinstance(d, dict) and d.get("text"):
                text, kind = d["text"], d.get("kind")
        except json.JSONDecodeError:
            pass
        if kind == "box_selected":
            with self.lock:
                self._roll_day()
                # 계획 노드 알림엔 box_id 가 없어 문장("중(2호) 상자를 …")에서 "2호" 만 뽑는다
                label = re.search(r"\((\d+(?:-\d+)?호)\)", text)
                self.stats["last_box"] = d.get("box_id") or (label.group(1) if label else text)
        if kind == "cancelled":
            with self.lock:
                self.progress = None
        if kind == "order_done":
            # 2026-11-29 개선 1: 주문 끝 → 진행 표시 · 확인 대기를 지워 다음 주문 화면으로
            with self.lock:
                self.progress, self.plan_pending = None, False
                self.stats["orders_done"] = self.stats.get("orders_done", 0) + 1
            self._add_event("done", text)
            return
        self._add_event("alert", text)

    def _gpu_loop(self):
        while True:
            self.gpu = read_gpu()
            time.sleep(1.0 if self.gpu else 5.0)

    def on_health(self, msg):
        try:
            h = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        now = time.time()
        m = h.get("metrics", {})
        with self.lock:
            self.health, self.health_at = h, now
            g = self.gpu or {}
            self.metrics.append({"t": now, **m.get("hz", {}),
                                 "cpu": m.get("cpu_percent"), "mem": m.get("mem_percent"),
                                 "gpu": g.get("util"), "gpu_mem": g.get("mem_pct")})

    def on_plan(self, msg):
        ask = should_ask(msg, self.plan_asked)
        summary = plan_summary(msg)
        with self.lock:
            self.plan = summary
            if ask:
                self.plan_asked.add(msg.order_id)
                self.plan_pending = True
        if ask:
            names = ", ".join(f"{i['seq']}. {i['name']}" for i in summary["items"])
            self._add_event("plan", f"적재 계획: {summary['box_label']} 상자 · {names} → 화면에서 확인해 주세요")

    def on_scene(self, msg):
        try:
            meta, points, image = decode_scene(msg.data)
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warn(f"/perception/scene 형식 오류: {e}")
            return
        with self.lock:
            self.scene_meta, self.scene_points, self.scene_image = meta, points, image

    def on_pack_feedback(self, msg):
        fb = msg.feedback
        with self.lock:
            self.progress = {"instance_id": fb.current_instance_id, "completed": int(fb.completed_items),
                             "total": int(fb.total_items), "stage": fb.stage, "t": time.time()}

    def confirm_plan(self, ok):
        """화면 "네 / 아니오" → /plan/confirm. → (보냈는지, 문장)"""
        with self.lock:
            plan, pending = self.plan, self.plan_pending
        if not plan or not pending:
            return False, "확인을 기다리는 계획이 없습니다."
        if self.plan_cli is None or not self.plan_cli.service_is_ready():
            return False, "계획 노드(/plan/confirm)가 실행 중이 아닙니다."
        req = PlanConfirm.Request()
        req.order_id, req.confirm = plan["order_id"], bool(ok)
        fut = self.plan_cli.call_async(req)
        fut.add_done_callback(lambda f, o=ok: self._confirm_done(f, o))
        return True, "작업을 시작합니다." if ok else "작업을 취소합니다."

    def _confirm_done(self, future, ok):
        try:
            res = future.result()
        except Exception as e:
            self._add_event("alert", f"/plan/confirm 호출 실패: {e}")
            return
        if res.accepted:
            with self.lock:
                self.plan_pending = False
            self._add_event("ui", f"계획 확인: {'네' if ok else '아니오'}")
        else:
            self._add_event("alert", f"계획 확인 거절: {res.message}")

    def on_joints(self, msg):
        with self.lock:
            self.joints = {"names": list(msg.name), "deg": [round(math.degrees(v), 1) for v in msg.position],
                           "t": time.time()}

    def on_manual_state(self, msg):
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.manual = m

    def on_pack_status(self, msg):
        names = {4: "done", 5: "canceled", 6: "failed"}
        with self.lock:
            self._roll_day()
            for st in msg.status_list:
                gid = bytes(st.goal_info.goal_id.uuid).hex()
                if st.status in names and gid not in self.seen_goals:
                    self.seen_goals.add(gid)
                    self.stats[names[st.status]] += 1
                    if st.status == 4:
                        self.stats["last_done_at"] = time.strftime("%H:%M:%S")

    # ---------- 준비 상태 ----------
    def readiness(self):
        """(ready, 막는 이유 목록, 점검 노드 살아 있음)."""
        with self.lock:
            h, at = self.health, self.health_at
        alive = h is not None and time.time() - at < HEALTH_STALE_SEC
        if not alive:
            return False, ["시스템 점검 노드(system_check)가 실행 중이 아님"], False
        return bool(h.get("ready")), list(h.get("reasons", [])), True

    def can_start(self):
        ready, reasons, _ = self.readiness()
        if ready or not self.gate or self.gate_override:
            return True, ""
        return False, "준비가 안 됐습니다: " + "; ".join(reasons[:3])

    # ---------- 화면 → ROS ----------
    def set_inventory(self, inv):
        self.inv_pub.publish(String(data=json.dumps(inv, ensure_ascii=False)))
        with self.lock:
            self.state["inventory"] = inv
        self._add_event("ui", f"(테스트) 선반 위 수량: {inv}")

    def send_command(self, cmd):
        self.cmd_pub.publish(String(data=cmd))
        self._add_event("ui", f"버튼 명령: {cmd}")

    def send_confirm(self, payload):
        self.confirm_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def text_order(self, text, mode="simple"):
        """화면 글로 주문 → /order · /db/order. → (보냈는지, 문장, 주문)"""
        if not self.run.get("text_order"):
            return False, "이 모드에서는 글로 주문을 받지 않습니다 (음성 주문을 쓰세요).", None
        ok, why = self.can_start()
        if not ok:
            return False, why, None
        order = build_text_order(text, mode)
        self.order_pub.publish(String(data=json.dumps(order, ensure_ascii=False)))
        db = {k: order.get(k) for k in ("order_id", "raw_text", "order_status", "mode", "items", "exclude",
                                        "valuables", "conditions", "question")}
        self.db_order_pub.publish(String(data=json.dumps(db, ensure_ascii=False)))
        what = ", ".join(f"{i['name']} {i['count']}" for i in order["items"]) or "선반 위 전부"
        self._add_event("ui", f"글로 주문: {what}")
        if self.order_pub.get_subscription_count() == 0:
            return True, "주문을 보냈지만 /order 를 받는 계획 노드가 없습니다.", order
        return True, f"주문을 보냈습니다: {what}", order

    def emergency_stop(self):
        self.cmd_pub.publish(String(data="stop"))
        ok, why = robot_move_stop(self, ROBOT_NS)
        self._add_event("alert" if not ok else "ui", f"멈춤: /voice/command stop 보냄 · 로봇: {why}")
        return ok, why

    def start_listen(self):
        ok, why = self.can_start()
        if not ok:
            return False, why
        if not self.voice_cli.service_is_ready():
            return False, "음성 노드(/voice/order)가 실행 중이 아닙니다."
        with self.lock:
            if self.state["listening"]:
                return False, "이미 듣는 중입니다."
            self.state["listening"] = True
        future = self.voice_cli.call_async(Trigger.Request())
        future.add_done_callback(self._listen_done)
        return True, "호출어를 기다립니다. '헬로 로키'라고 불러 주세요."

    def _listen_done(self, future):
        with self.lock:
            self.state["listening"] = False
        try:
            res = future.result()
            self._add_event("voice_result", f"대화 종료 (success={res.success})", res.message)
        except Exception as e:
            self._add_event("alert", f"/voice/order 호출 실패: {e}")

    def snapshot(self):
        ready, reasons, alive = self.readiness()
        with self.lock:
            self._roll_day()
            h = self.health if alive else None
            return {**self.state, "events": list(self.events)[::-1],
                    "voice_ready": self.voice_cli.service_is_ready(),
                    "ready": ready, "reasons": reasons, "check_alive": alive,
                    "gate": self.gate, "gate_override": self.gate_override,
                    "can_start": ready or not self.gate or self.gate_override,
                    "checks": h.get("checks", []) if h else [],
                    "stats": dict(self.stats), "day": self.day, "manual": self.manual,
                    "plan": self.plan, "plan_pending": self.plan_pending,
                    "scene": self.scene_meta, "progress": self.progress,
                    "confirms": h.get("confirms", []) if h else [], "run": self.run,
                    "joints": self.joints if self.joints and time.time() - self.joints["t"] < 3 else None}

    def dev_snapshot(self):
        base = self.snapshot()
        with self.lock:
            h = self.health or {}
            base.update({"health": h, "metrics": list(self.metrics), "gpu": self.gpu,
                         "flow_charts": flow_charts(self.flow_bus),
                         "health_age_s": round(time.time() - self.health_at, 1) if self.health else None})
        return base


# ---------- FastAPI ----------
class CmdReq(BaseModel):
    cmd: str


class PlanReq(BaseModel):
    confirm: bool


class InvReq(BaseModel):
    inventory: dict


class ConfirmReq(BaseModel):
    key: str = ""
    checked: bool = False
    reset: bool = False


class TextOrderReq(BaseModel):
    text: str = ""
    mode: str = "simple"


class GateReq(BaseModel):
    override: bool


class ParamSetReq(BaseModel):
    node: str
    name: str
    value: str


def mount_flow(app: FastAPI, bridge: UiBridge, args) -> dict:
    """pack_ui 화면을 /flow 에 붙인다. → {"enabled", "reason", "profile", "store"} (화면 탭에 보임)."""
    if getattr(args, "flow", "on") == "off":
        return {"enabled": False, "reason": "--flow off 로 껐습니다"}
    try:
        from pack_core.profile import judge, load_robot_yaml
        from pack_core.store import JsonParamStore, open_store
        from pack_ui.server import create_app as flow_app
    except ImportError as e:   # pragma: no cover (pack_ui 미빌드)
        return {"enabled": False, "reason": f"pack_ui 를 못 불러옴 ({e}). colcon build --packages-select pack_core pack_sim pack_ui"}
    cfg = {}
    if args.robot_yaml:
        try:
            cfg = load_robot_yaml(args.robot_yaml)
        except OSError as e:
            print(f"주의: robot.yaml 을 못 읽음 ({e}) → 실물 판단 일부 빠짐")
    profile = judge({"robot": args.robot, "arm": args.arm, "vel": args.vel, "model_path": args.model_path}, cfg)
    store = JsonParamStore(args.flow_json, profile=profile) if args.flow_json else \
        open_store(start=args.repo_root or None, profile=profile)
    mode = bridge.run.get("mode", "mock")
    sub = flow_app(store=store, source="ros", profile=profile, ros_node=bridge, repo_root=args.repo_root or None,
                   allow_demo=mode in ("mock", "sim"))        # 실물 · 에뮬레이터에서는 가상 데모 금지
    app.mount("/flow", sub)
    app.state.flow_app = sub
    bridge.flow_bus = sub.state.bus
    for n in profile.notes:
        if n.changed:
            print(f"  [판단] {n.key}: {n.seed} → {n.value}  ({n.reason})")
    for w in profile.warnings:
        print(f"  [경고] {w}")
    return {"enabled": True, "reason": "", "profile": profile.name, "store": store.where}


def create_app(bridge: UiBridge, flow_args=None) -> FastAPI:
    app = FastAPI(title="cobot2 Phase 1 UI")
    static = _static_dir()
    pin = os.environ.get("UI_DEV_PIN", "")
    flow = {"enabled": False, "reason": "흐름 화면을 붙이지 않음"}
    app.state.flow = flow

    @app.get("/flow")
    def flow_root():
        return RedirectResponse("/flow/")

    @app.get("/api/flow_ui")
    def flow_ui_state():
        return flow

    def dev_auth(x_dev_pin: str = Header(default="")):
        if pin and not hmac.compare_digest(x_dev_pin, pin):
            raise HTTPException(401, "개발자 모드 PIN 이 틀렸습니다")

    @app.get("/")
    def index():
        return FileResponse(os.path.join(static, "index.html"))

    STATIC_FILES = {"scene3d.js": "text/javascript", "three.module.min.js": "text/javascript",
                    "OrbitControls.js": "text/javascript"}

    @app.get("/static/{name}")
    def static_file(name: str):
        if name not in STATIC_FILES:
            raise HTTPException(404, "없는 파일")
        return FileResponse(os.path.join(static, name), media_type=STATIC_FILES[name])

    @app.get("/api/scene/points")
    def scene_points():
        """xyz float32 (N×3, mm) 다음 rgb uint8 (N×3). N 은 /api/state scene.n_points"""
        with bridge.lock:
            data, meta = bridge.scene_points, bridge.scene_meta
        if meta is None:
            raise HTTPException(404, "인식 장면 없음")
        return Response(data, media_type="application/octet-stream", headers={"X-Scene-Seq": str(meta["seq"])})

    @app.get("/api/scene/image")
    def scene_image():
        with bridge.lock:
            img = bridge.scene_image
        if img is None:
            raise HTTPException(404, "인식 사진 없음")
        return Response(img, media_type="image/jpeg")

    @app.get("/api/state")
    def state():
        return bridge.snapshot()

    @app.post("/api/listen")
    def listen():
        ok, message = bridge.start_listen()
        return {"ok": ok, "message": message}

    @app.post("/api/command")
    def command(req: CmdReq):
        if req.cmd not in ("stop", "cancel"):
            raise HTTPException(400, "cmd 는 stop / cancel")
        bridge.send_command(req.cmd)
        return {"ok": True}

    @app.post("/api/order/text")
    def order_text(req: TextOrderReq):
        if req.mode not in ("simple", "group"):
            raise HTTPException(400, "mode 는 simple / group")
        ok, message, order = bridge.text_order(req.text.strip()[:200], req.mode)
        return {"ok": ok, "message": message, "order": order}

    @app.post("/api/confirm")
    def user_confirm(req: ConfirmReq):
        """계획 확인 카드의 안전 확인 (체크 · 해제 한 항목만. 모두 해제는 개발자)."""
        if req.reset or not req.key:
            raise HTTPException(400, "key 하나만 바꿀 수 있습니다")
        bridge.send_confirm({"key": req.key, "checked": req.checked})
        with bridge.lock:
            h = bridge.health or {}
        label = next((c.get("label") for c in h.get("confirms", []) if c.get("key") == req.key), req.key)
        bridge._add_event("ui", f"사람 확인: {label} {'확인' if req.checked else '해제'}")
        return {"ok": True}

    @app.post("/api/plan/confirm")
    def plan_confirm(req: PlanReq):
        ok, message = bridge.confirm_plan(req.confirm)
        return {"ok": ok, "message": message}

    # ----- 개발자 모드 -----
    @app.get("/api/dev/login")
    def dev_login(_=Depends(dev_auth)):
        return {"ok": True, "pin_set": bool(pin)}

    @app.get("/api/dev/state")
    def dev_state(_=Depends(dev_auth)):
        return {**bridge.dev_snapshot(), "pin_set": bool(pin)}

    @app.post("/api/dev/confirm")
    def dev_confirm(req: ConfirmReq, _=Depends(dev_auth)):
        bridge.send_confirm({"reset": True} if req.reset else {"key": req.key, "checked": req.checked})
        return {"ok": True}

    @app.post("/api/dev/gate")
    def dev_gate(req: GateReq, _=Depends(dev_auth)):
        bridge.gate_override = req.override
        bridge._add_event("alert" if req.override else "ui",
                          "개발자 모드: 점검 무시 켬 (준비 안 돼도 주문 시작 가능)" if req.override
                          else "개발자 모드: 점검 무시 끔")
        return {"ok": True}

    @app.post("/api/dev/command")
    def dev_command(req: CmdReq, _=Depends(dev_auth)):
        if req.cmd not in ("stop", "cancel", "home", "teach"):
            raise HTTPException(400, "cmd 는 stop / cancel / home / teach")
        if req.cmd == "stop":
            ok, why = bridge.emergency_stop()
            return {"ok": ok, "message": why}
        bridge.send_command(req.cmd)
        return {"ok": True, "message": f"{req.cmd} 보냄 → manual_control 결과는 기록 · 조작 상태에 표시"}

    @app.post("/api/dev/stop")
    def dev_stop(_=Depends(dev_auth)):
        ok, why = bridge.emergency_stop()
        return {"ok": ok, "message": why}

    @app.get("/api/dev/params")
    def dev_params(node: str, _=Depends(dev_auth)):
        try:
            return {"node": node, "params": bridge.params.list(node)}
        except Exception as e:  # noqa: BLE001
            raise HTTPException(400, str(e))

    @app.post("/api/dev/params")
    def dev_param_set(req: ParamSetReq, _=Depends(dev_auth)):
        try:
            value = bridge.params.set(req.node, req.name, req.value)
        except Exception as e:  # noqa: BLE001
            raise HTTPException(400, str(e))
        bridge._add_event("ui", f"파라미터 변경: {req.node} {req.name} = {value}")
        return {"ok": True, "value": value}

    if flow_args is not None:      # 맨 끝에 붙인다 (/flow/... 는 위 경로와 겹치지 않음)
        flow.update(mount_flow(app, bridge, flow_args))

    @app.post("/api/inventory")
    def inventory(req: InvReq, _=Depends(dev_auth)):
        try:
            inv = {str(k): int(v) for k, v in req.inventory.items()}
        except (TypeError, ValueError):
            raise HTTPException(400, '예: {"빼빼로": 2, "오레오": 1}')
        bridge.set_inventory(inv)
        return {"ok": True}

    return app


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--no-gate", action="store_true", help="시스템 점검(ready)과 상관없이 주문 시작 허용")
    # 구조 화면 (pack_ui). 실물 시작값 판단에 쓰는 launch 값 (cobot2_bringup 이 채움)
    ap.add_argument("--flow", choices=["on", "off"], default="on")
    ap.add_argument("--robot", default="none", help="none | virtual | real (launch robot 스위치)")
    ap.add_argument("--arm", default="false")
    ap.add_argument("--vel", default="30")
    ap.add_argument("--model-path", default="")
    ap.add_argument("--robot-yaml", default="", help="robot_control config/robot.yaml")
    ap.add_argument("--repo-root", default="", help="db/.env · plan-agents 기록을 찾을 저장소 위치")
    ap.add_argument("--run", default="", help="cobot2_bringup 실행 정보 JSON (모드 · 스위치 · 경고). 화면 표시용")
    ap.add_argument("--flow-json", default="", help="조정 값을 DB 대신 이 JSON 에 (비우면 DB → 안 되면 ~/.cache)")
    args, ros_args = ap.parse_known_args()

    import uvicorn

    rclpy.init(args=ros_args)
    bridge = UiBridge(gate=not args.no_gate, run=run_info(args.run, args.robot, args.arm))
    executor = MultiThreadedExecutor()
    executor.add_node(bridge)
    threading.Thread(target=executor.spin, daemon=True).start()
    if not os.environ.get("UI_DEV_PIN"):
        print("주의: UI_DEV_PIN 이 없어 개발자 모드가 PIN 없이 열립니다")
    try:
        app = create_app(bridge, flow_args=args)
        st = app.state.flow
        print(f"web_ui: http://{args.host}:{args.port}  · 구조 화면: "
              + (f"/flow/ (환경 {st.get('profile')} · 저장 {st.get('store')})" if st.get("enabled") else f"없음 ({st.get('reason')})"))
        uvicorn.run(app, host=args.host, port=args.port, log_level="warning")
    finally:
        executor.shutdown()
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

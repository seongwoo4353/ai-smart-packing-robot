"""Phase 1 간이 웹 UI (FastAPI + ROS 2): 사용자 모드 + 개발자 모드.

  ros2 run ui web_ui                          # http://localhost:8000
  ros2 run ui web_ui --port 8080
  ros2 run ui web_ui --no-gate                # 시스템 점검 없이도 주문 시작 허용 (예전 동작)
  UI_DEV_PIN=1234 ros2 run ui web_ui          # 개발자 모드 PIN (없으면 PIN 없이 열림, 화면에 경고)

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

토픽 이름 · 형식은 docs/인터페이스.md 의 제안이며, Phase 1 은 std 타입 + JSON 문자열로 임시 운영한다.
"""
import argparse
import hmac
import json
import os
import re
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
from fastapi.responses import FileResponse, Response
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

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
HEALTH_STALE_SEC = 5.0       # 이 시간 넘게 /system/health 가 없으면 점검 노드가 꺼진 것으로 본다
METRIC_HISTORY = 300         # 그래프용 기록 개수 (1초마다 → 5분)
ROBOT_NS = os.environ.get("UI_ROBOT_NS", "dsr01")


def _static_dir():
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
    if os.path.isdir(here):
        return here
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("ui"), "static")


class UiBridge(Node):
    """웹 요청 ↔ ROS 2 토픽 · 서비스 중계."""

    def __init__(self, gate=True):
        super().__init__("web_ui")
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
        self.day = time.strftime("%Y-%m-%d")
        self.stats = self._empty_stats()
        self.seen_goals = set()
        self.params = ParamClient(self)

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

    def on_health(self, msg):
        try:
            h = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        now = time.time()
        m = h.get("metrics", {})
        with self.lock:
            self.health, self.health_at = h, now
            self.metrics.append({"t": now, **m.get("hz", {}),
                                 "cpu": m.get("cpu_percent"), "mem": m.get("mem_percent")})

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
                    "scene": self.scene_meta, "progress": self.progress}

    def dev_snapshot(self):
        base = self.snapshot()
        with self.lock:
            h = self.health or {}
            base.update({"health": h, "metrics": list(self.metrics),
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


class GateReq(BaseModel):
    override: bool


class ParamSetReq(BaseModel):
    node: str
    name: str
    value: str


def create_app(bridge: UiBridge) -> FastAPI:
    app = FastAPI(title="cobot2 Phase 1 UI")
    static = _static_dir()
    pin = os.environ.get("UI_DEV_PIN", "")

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
    args, ros_args = ap.parse_known_args()

    import uvicorn

    rclpy.init(args=ros_args)
    bridge = UiBridge(gate=not args.no_gate)
    executor = MultiThreadedExecutor()
    executor.add_node(bridge)
    threading.Thread(target=executor.spin, daemon=True).start()
    if not os.environ.get("UI_DEV_PIN"):
        print("주의: UI_DEV_PIN 이 없어 개발자 모드가 PIN 없이 열립니다")
    try:
        uvicorn.run(create_app(bridge), host=args.host, port=args.port, log_level="warning")
    finally:
        executor.shutdown()
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

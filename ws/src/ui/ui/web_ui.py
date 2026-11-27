"""Phase 1 간이 웹 UI (FastAPI + ROS 2).

  ros2 run ui web_ui                 # http://localhost:8000
  ros2 run ui web_ui --port 8080

화면에서 하는 일
- 상자 크기 선택 (소 1호 · 중 2호 · 대 2-1호)      → Topic /ui/box_select (latched)
- 음성 주문 시작 (호출어 대기)                     → Service /voice/order (std_srvs/Trigger)
- 정지 · 취소 버튼                                 → Topic /voice/command ("stop"/"cancel"), 실제 동작은 비어 있음
- 응답 · STT · 주문 · 예외 알림 표시               ← /response, /stt/text, /order, /alert
- (테스트용) 선반 위 수량 입력                     → Topic /perception/inventory (인지 노드가 생기면 뺀다)

토픽 이름 · 형식은 docs/인터페이스.md 의 제안이며, Phase 1 은 std 타입 + JSON 문자열로 임시 운영한다.
"""
import argparse
import json
import os
import threading
import time
from collections import deque

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse
from pydantic import BaseModel

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

BOXES = {
    # post_no: 우체국 박스 호수 (문자열, "2-1" 때문), inner_mm: 실측 내부 크기 (data/box/실측_data, 두께 3mm)
    "small": {"label": "소", "post_no": "1", "outer_cm": [22, 19, 9], "inner_mm": [211, 180, 90]},
    "medium": {"label": "중", "post_no": "2", "outer_cm": [27, 18, 15], "inner_mm": [260, 170, 150]},
    "large": {"label": "대", "post_no": "2-1", "outer_cm": [35, 25, 10], "inner_mm": [340, 245, 100]},
}


def _static_dir():
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
    if os.path.isdir(here):
        return here
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("ui"), "static")


class UiBridge(Node):
    """웹 요청 ↔ ROS 2 토픽 · 서비스 중계."""

    def __init__(self):
        super().__init__("web_ui")
        self.lock = threading.Lock()
        self.events = deque(maxlen=50)     # 응답 · 알림 기록 (최근 50개)
        self.state = {"box": None, "last_order": None, "last_stt": None,
                      "listening": False, "inventory": None}

        self.box_pub = self.create_publisher(String, "/ui/box_select", LATCHED)
        self.inv_pub = self.create_publisher(String, "/perception/inventory", LATCHED)
        self.cmd_pub = self.create_publisher(String, "/voice/command", 10)
        self.create_subscription(String, "/response", self.on_response, 10)
        self.create_subscription(String, "/order", self.on_order, 10)
        self.create_subscription(String, "/stt/text", self.on_stt, 10)
        self.create_subscription(String, "/alert", self.on_alert, 10)
        self.voice_cli = self.create_client(Trigger, "/voice/order")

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
            self.state["last_order"] = json.loads(msg.data)

    def on_stt(self, msg):
        with self.lock:
            self.state["last_stt"] = msg.data

    def on_alert(self, msg):
        # 계획 노드는 JSON {"kind", "text", "order_id", "code"} 를 보낸다 (2026-11-27 통합).
        # 예: kind = box_too_small → "물건이 소(1호) 상자에 다 들어가지 않습니다. 더 큰 상자로 바꾸세요."
        text = msg.data
        try:
            d = json.loads(msg.data)
            if isinstance(d, dict) and d.get("text"):
                text = d["text"]
        except json.JSONDecodeError:
            pass
        self._add_event("alert", text)

    # ---------- 화면 → ROS ----------
    def select_box(self, size):
        self.box_pub.publish(String(data=size))
        with self.lock:
            self.state["box"] = size
        self._add_event("ui", f"상자 선택: {BOXES[size]['label']} ({BOXES[size]['post_no']}호)")

    def set_inventory(self, inv):
        self.inv_pub.publish(String(data=json.dumps(inv, ensure_ascii=False)))
        with self.lock:
            self.state["inventory"] = inv
        self._add_event("ui", f"(테스트) 선반 위 수량: {inv}")

    def send_command(self, cmd):
        self.cmd_pub.publish(String(data=cmd))
        self._add_event("ui", f"버튼 명령: {cmd} (동작 연결 전)")

    def start_listen(self):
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
        with self.lock:
            return {**self.state, "events": list(self.events)[::-1],
                    "voice_ready": self.voice_cli.service_is_ready(), "boxes": BOXES}


# ---------- FastAPI ----------
class BoxReq(BaseModel):
    size: str


class CmdReq(BaseModel):
    cmd: str


class InvReq(BaseModel):
    inventory: dict


def create_app(bridge: UiBridge) -> FastAPI:
    app = FastAPI(title="cobot2 Phase 1 UI")
    static = _static_dir()

    @app.get("/")
    def index():
        return FileResponse(os.path.join(static, "index.html"))

    @app.get("/api/state")
    def state():
        return bridge.snapshot()

    @app.post("/api/box")
    def box(req: BoxReq):
        if req.size not in BOXES:
            raise HTTPException(400, f"size 는 {list(BOXES)} 중 하나")
        bridge.select_box(req.size)
        return {"ok": True}

    @app.post("/api/listen")
    def listen():
        with bridge.lock:
            box_chosen = bridge.state["box"] is not None
        if not box_chosen:
            return {"ok": False, "message": "화면에서 상자 크기를 먼저 골라 주세요."}
        ok, message = bridge.start_listen()
        return {"ok": ok, "message": message}

    @app.post("/api/command")
    def command(req: CmdReq):
        if req.cmd not in ("stop", "cancel"):
            raise HTTPException(400, "cmd 는 stop / cancel")
        bridge.send_command(req.cmd)
        return {"ok": True}

    @app.post("/api/inventory")
    def inventory(req: InvReq):
        try:
            inv = {str(k): int(v) for k, v in req.inventory.items()}
        except (TypeError, ValueError):
            raise HTTPException(400, '예: {"계란": 2, "우유": 1}')
        bridge.set_inventory(inv)
        return {"ok": True}

    return app


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    args, ros_args = ap.parse_known_args()

    import uvicorn

    rclpy.init(args=ros_args)
    bridge = UiBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(bridge)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        uvicorn.run(create_app(bridge), host=args.host, port=args.port, log_level="warning")
    finally:
        executor.shutdown()
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

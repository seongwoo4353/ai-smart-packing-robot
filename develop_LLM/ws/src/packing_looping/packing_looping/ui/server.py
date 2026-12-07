"""packing_looping 화면 서버 (FastAPI) + ROS 다리 노드. 지휘 노드와는 토픽으로만 이야기한다.

  ros2 run packing_looping ui                       # http://localhost:8100
  ros2 run packing_looping ui --port 8080
  (먼저) ros2 run packing_looping node --ros-args -p world:=sim

화면이 하는 일 (docs/설계/새구조.html 'UI' 칸): 주문 제출 · 계획 확인/취소 · 진행 · 예외 표시 · 일반 정지 · 안전 정지 입력 표시
  보냄  <order_topic>      주문 JSON (/looping/info 의 order_topic, 없으면 --order-topic)
        /looping/confirm   "yes" · "no"
        /looping/pause     일시 정지 (speedl 0, 주문 유지 → 재개 승인 뒤 재관측부터)
        /voice/command     "cancel" (주문 취소 = speedl 0 + 주문 끝, 음성 명령과 같은 토픽)
        /looping/safety    "stop" · "release"  (소프트웨어 입력. 실제 비상 정지 장치를 대신하지 않음)
        /looping/resume    사람 재개 승인
  받음  /looping/info · /looping/preview (래치) · /looping/event · /looping/mode · /alert · /looping/safety

API (화면이 부름)
  GET  /api/state            지금 화면 상태 (view.LoopView.snapshot)
  GET  /api/events           SSE: 바뀔 때마다 상태 (log 는 앞에 보낸 뒤 것만)
  POST /api/order            {"items": [{"product_id", "quantity"}]}
  POST /api/order_scene      작업대에 보이는 물건 전부 (물건 목록이 빈 주문 → 노드가 관찰 자세에서 세어 주문)
  POST /api/confirm          {"ok": true|false}
  POST /api/pause            일시 정지
  POST /api/cancel           주문 취소
  POST /api/safety           {"cmd": "stop"|"release"}
  POST /api/resume
  GET  /api/camera.mjpg      손목 카메라 + 검출 그림 (MJPEG, 노드 /looping/vision/image/compressed)
  GET  /api/camera.jpg       최신 한 장
  GET  /api/cloud            최신 BASE 포인트클라우드 JSON (vision/cloud.py pack 모양, 노드 /looping/vision/cloud)
  GET  /api/vision           {image, image_age_s, cloud, cloud_age_s}
  GET  /api/flow             구조 탭 흐름도 (ui/flow.py)
  GET  /api/dev/auth         개발자 PIN 이 필요한지
  POST /api/dev/login        {"pin"} → PIN 확인 (UI_DEV_PIN 없으면 늘 통과)
  GET  /api/dev/diag?since=  최근 진단 (노드 /looping/diag, ui/diag_store.py)
  GET  /api/dev/incidents    멈춤 사건 (메모리 최근 20 + MongoDB 최근 50, 저장 상태)
  GET  /api/dev/incident/ID  사건 하나 (직전 진단 열 포함)
  GET  /api/dev/box_events   상자 찾기 기록 (화면 최근 줄 + MongoDB LoopingBoxEvent 최근 50, 저장 상태)
  GET  /api/dev/resources?since=  CPU · 메모리 · GPU · 노드 프로세스
  POST /api/dev/manual       {"cmd": "home"|"teach_on"|"teach_off"|"open"} → /looping/manual (헤더 X-Dev-Pin)
  보냄 (추가) /looping/manual · 받음 (추가) /looping/diag · /stt/text · /response
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import threading
import time
from pathlib import Path
from typing import Callable

from fastapi import Body, FastAPI, HTTPException, Request
from fastapi.responses import FileResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles

from .diag_store import DiagStore
from .incident_db import IncidentDB
from .resources import Resources
from .view import LoopView
from .vision import VisionFeed

WEB = Path(__file__).resolve().parent / "web"
DEFAULT_ORDER_TOPIC = "/looping/order"


def make_order(items: list, order_id: str = "") -> dict:
    """화면 주문 → 노드가 읽는 주문 JSON (seed.order_json.parse_order 형식: product_id · quantity)."""
    out = []
    for it in items or []:
        pid, n = str(it.get("product_id", "")).strip(), int(it.get("quantity", 0) or 0)
        if pid and n > 0:
            out.append({"product_id": pid, "quantity": n})
    if not out:
        raise ValueError("담을 물건이 없습니다")
    oid = order_id or time.strftime("UI-%Y%m%d-%H%M%S-") + os.urandom(2).hex()
    return {"order_id": oid, "order_status": "ok", "items": out}


def create_app(view: LoopView, send: Callable[[str, str], None], order_topic: Callable[[], str] | None = None,
               feed: VisionFeed | None = None, diag: DiagStore | None = None, db: IncidentDB | None = None,
               res: Resources | None = None, dev_pin: str | None = None, box_db: IncidentDB | None = None) -> FastAPI:
    """send(topic, text): ROS 토픽으로 문자열 보내기 (시험에서는 목록에 쌓기). feed: 카메라 · 클라우드 (없으면 빈 것).
    diag · db · res: 개발자 탭 (없으면 빈 것). dev_pin: None 이면 환경변수 UI_DEV_PIN."""
    feed = feed or VisionFeed()
    diag = diag or DiagStore()
    pin = os.environ.get("UI_DEV_PIN", "") if dev_pin is None else dev_pin
    order_topic = order_topic or (lambda: ((view.info or {}).get("order_topic") or DEFAULT_ORDER_TOPIC))
    app = FastAPI(title="packing_looping ui")

    @app.get("/")
    def index():
        return FileResponse(WEB / "index.html")

    app.mount("/static", StaticFiles(directory=str(WEB)), name="static")

    # ---------------------------------------------------------------- 카메라 · 포인트클라우드 (보기만)
    @app.get("/api/vision")
    def vision():
        return feed.status()

    @app.get("/api/camera.jpg")
    def camera_jpg():
        _, jpg = feed.latest()
        if jpg is None:
            raise HTTPException(404, "카메라 영상 없음 (노드 world:=real · vision:=true 인지 확인)")
        return Response(jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/api/camera.mjpg")
    async def camera_mjpg(request: Request):
        async def gen():
            last = -1
            while not await request.is_disconnected():
                seq, jpg = feed.latest()
                if jpg is not None and seq != last:
                    last = seq
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode()
                           + b"\r\n\r\n" + jpg + b"\r\n")
                await asyncio.sleep(0.05)
        return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store"})

    @app.get("/api/cloud")
    def cloud():
        if feed.cloud is None:
            raise HTTPException(404, "포인트클라우드 없음 (로봇 자세 · 깊이 영상이 들어와야 만듦)")
        return Response(feed.cloud, media_type="application/json", headers={"Cache-Control": "no-store"})

    @app.get("/api/state")
    def state():
        return view.snapshot()

    @app.get("/api/events")
    async def events(request: Request):
        async def gen():
            rev, last_log, last_sent = -1, 0, 0.0
            while not await request.is_disconnected():
                now = time.monotonic()
                if view.rev != rev or now - last_sent > 0.5:       # 모드 끊김(나이)도 보이게 0.5 s 마다는 보냄
                    snap = view.snapshot(log_since=last_log)
                    rev, last_sent = snap["rev"], now
                    if snap["log"]:
                        last_log = snap["log"][-1]["seq"]
                    yield f"data: {json.dumps(snap, ensure_ascii=False)}\n\n"
                await asyncio.sleep(0.1)
        return StreamingResponse(gen(), media_type="text/event-stream",
                                 headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})

    def need(flag: str, why: str) -> None:
        if not view.snapshot()["actions"].get(flag):
            raise HTTPException(409, why)

    @app.post("/api/order")
    def order(body: dict = Body(...)):
        need("order", "지금은 주문을 받을 수 없습니다 (노드 연결 전이거나 다른 주문 처리 중)")
        try:
            o = make_order(body.get("items", []))
        except (ValueError, TypeError) as e:
            raise HTTPException(400, str(e))
        send(order_topic(), json.dumps(o, ensure_ascii=False))
        view.note(f"화면: 주문 보냄 {o['order_id']} ({len(o['items'])}종)")
        return {"ok": True, "order_id": o["order_id"]}

    @app.post("/api/order_scene")
    def order_scene():
        need("order", "지금은 주문을 받을 수 없습니다 (노드 연결 전이거나 다른 주문 처리 중)")
        oid = time.strftime("UI-%Y%m%d-%H%M%S-") + os.urandom(2).hex()
        send(order_topic(), json.dumps({"order_id": oid, "order_status": "ok", "items": []}, ensure_ascii=False))
        view.note(f"화면: 보이는 물건 주문 보냄 {oid}")
        return {"ok": True, "order_id": oid}

    @app.post("/api/confirm")
    def confirm(body: dict = Body(...)):
        need("confirm", "확인을 기다리는 계획이 없습니다")
        ok = bool(body.get("ok"))
        send("/looping/confirm", "yes" if ok else "no")
        view.note("화면: 계획 확인 → 실행" if ok else "화면: 계획 취소")
        return {"ok": True}

    @app.post("/api/pause")
    def pause():
        send("/looping/pause", "pause")                # 언제든 보냄 (지휘가 멈출 단계가 아니면 무시)
        view.note("화면: 일시 정지", "warn")
        return {"ok": True}

    @app.post("/api/cancel")
    def cancel():
        send("/voice/command", "cancel")               # 언제든 (막지 않음)
        view.note("화면: 주문 취소", "warn")
        return {"ok": True}

    @app.post("/api/safety")
    def safety(body: dict = Body(...)):
        cmd = str(body.get("cmd", ""))
        if cmd not in ("stop", "release"):
            raise HTTPException(400, "cmd 는 stop | release")
        if cmd == "release":
            need("release", "해제할 안전 정지가 없습니다")
        send("/looping/safety", cmd)                   # 받은 기록은 /looping/safety 구독으로 남음
        return {"ok": True}

    @app.post("/api/resume")
    def resume():
        need("resume", "지금은 재개 승인이 필요하지 않습니다")
        send("/looping/resume", "yes")
        view.note("화면: 재개 승인")
        return {"ok": True}

    @app.post("/api/box_ok")
    def box_ok():
        need("box_ok", "지금은 '있음' 을 받을 확인이 없습니다")
        send("/looping/resume", "box_ok")
        view.note("화면: 상자 안 있음 (계획대로)")
        return {"ok": True}

    # ---------------------------------------------------------------- 구조 · 개발자
    @app.get("/api/flow")
    def flow():
        from .flow import FLOW
        return FLOW

    def dev_auth(request: Request) -> None:
        if pin and request.headers.get("X-Dev-Pin", "") != pin:
            raise HTTPException(401, "개발자 PIN 이 틀립니다")

    @app.get("/api/dev/auth")
    def dev_auth_info():
        return {"pin_required": bool(pin), "warn": "" if pin else "UI_DEV_PIN 없음 → PIN 없이 열림"}

    @app.post("/api/dev/login")
    def dev_login(body: dict = Body(...)):
        if pin and str(body.get("pin", "")) != pin:
            raise HTTPException(401, "개발자 PIN 이 틀립니다")
        return {"ok": True}

    @app.get("/api/dev/diag")
    def dev_diag(since: float = 0.0):
        return {"latest": diag.latest(), "series": diag.series(since)}

    @app.get("/api/dev/incidents")
    def dev_incidents():
        if db is None:
            return {"memory": diag.incidents(), "db": [], "db_status": {"ok": None, "why": "DB 저장 꺼짐"}}
        rows, why = db.recent(50)
        st = db.status()
        if why:
            st = {**st, "read_why": why}
        return {"memory": diag.incidents(), "db": rows, "db_status": st}

    @app.get("/api/dev/box_events")
    def dev_box_events():
        """상자 찾기 기록 (docs/2026-12-03-상자찾기-설계.md E): 화면 최근 줄 + MongoDB LoopingBoxEvent 최근 50."""
        memory = list(getattr(view, "box_log", {}).get("lines", [])) if isinstance(getattr(view, "box_log", None), dict) else []
        if box_db is None:
            return {"memory": memory, "db": [], "db_status": {"ok": None, "why": "DB 저장 꺼짐"}}
        rows, why = box_db.recent(50)
        st = box_db.status()
        if why:
            st = {**st, "read_why": why}
        return {"memory": memory, "db": rows, "db_status": st}

    @app.get("/api/dev/incident/{incident_id}")
    def dev_incident(incident_id: str):
        inc = diag.incident(incident_id) or (db.get(incident_id) if db is not None else None)
        if inc is None:
            raise HTTPException(404, "그 사건이 없습니다")
        return inc

    @app.get("/api/dev/resources")
    def dev_resources(since: float = 0.0):
        return {"series": res.series(since) if res is not None else []}

    @app.post("/api/dev/manual")
    def dev_manual(request: Request, body: dict = Body(...)):
        dev_auth(request)
        cmd = str(body.get("cmd", ""))
        if cmd not in ("home", "teach_on", "teach_off", "open"):
            raise HTTPException(400, "cmd 는 home | teach_on | teach_off | open")
        need(cmd, {"home": "지금은 홈으로 갈 수 없습니다 (주문 중 · 교시 중 · 다른 수동 조작 중)",
                   "teach_on": "지금은 직접교시를 켤 수 없습니다 (주문 중 · 이미 교시 중)",
                   "teach_off": "직접교시 중이 아닙니다",
                   "open": "지금은 그리퍼를 열 수 없습니다 (주문 중 · 교시 중 · 다른 수동 조작 중)"}[cmd])
        send("/looping/manual", json.dumps({"cmd": cmd}))
        view.note(f"화면: 수동 조작 {cmd}", "warn")
        return {"ok": True}

    return app


# ===================================================================== ROS 다리
def handle_event(text: str, view: LoopView, diag: DiagStore | None = None, box_db: IncidentDB | None = None) -> None:
    """/looping/event 한 줄: 화면 · 진단 · (상자 찾기 기록이면) MongoDB LoopingBoxEvent."""
    view.on_event(text)
    try:
        ev = json.loads(text)
    except (TypeError, ValueError):
        return
    if diag is not None:
        diag.on_event(ev)
    if box_db is not None and isinstance(ev, dict) and ev.get("kind") == "box_event" and isinstance(ev.get("data"), dict):
        box_db.put(ev["data"])


def make_bridge(view: LoopView, feed: VisionFeed | None = None, diag: DiagStore | None = None,
                box_db: IncidentDB | None = None):
    import rclpy  # noqa: F401
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class UiBridge(Node):
        def __init__(self):
            super().__init__("looping_ui")
            self._pubs, self._plock = {}, threading.Lock()
            sub = lambda topic, fn, qos=10: self.create_subscription(  # noqa: E731
                String, topic, lambda m: fn(m.data), qos)
            sub("/looping/info", view.on_info, latched)
            sub("/looping/preview", view.on_preview, latched)
            sub("/looping/event", lambda text: handle_event(text, view, diag, box_db), 50)
            sub("/stt/text", view.on_stt)
            sub("/response", view.on_response)
            from rcl_interfaces.msg import Log                # 음성 노드 로그 (호출어 대기 · 점수 · 해석 · 오류)
            self.create_subscription(Log, "/rosout", lambda m: view.on_voice_log(int(m.level), m.msg)
                                     if m.name.endswith("voice_order") else None, 100)
            if diag is not None:
                def on_diag(text):
                    try:
                        diag.add(json.loads(text))
                    except (TypeError, ValueError):
                        pass
                sub("/looping/diag", on_diag, 5)
            sub("/looping/mode", view.on_mode)
            sub("/alert", view.on_alert)
            sub("/looping/safety", view.on_safety)
            if feed is not None:
                from rclpy.qos import qos_profile_sensor_data
                from sensor_msgs.msg import CompressedImage
                self.create_subscription(CompressedImage, "/looping/vision/image/compressed",
                                         lambda m: feed.on_image(bytes(m.data)), qos_profile_sensor_data)
                sub("/looping/vision/cloud", feed.on_cloud, 2)

        def send(self, topic: str, text: str) -> None:
            with self._plock:
                pub = self._pubs.get(topic) or self._pubs.setdefault(topic, self.create_publisher(String, topic, 10))
            pub.publish(String(data=text))

    return UiBridge()


def _git_short() -> str:
    """사건 기록에 남길 소프트웨어 판 (저장소 커밋 짧은 해시). 못 읽으면 ""."""
    import subprocess
    try:
        out = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=str(Path(__file__).resolve().parent),
                             capture_output=True, text=True, timeout=2.0)
        return out.stdout.strip() if out.returncode == 0 else ""
    except Exception:
        return ""


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8100)
    ap.add_argument("--order-topic", default="", help="비우면 노드가 /looping/info 로 알려 준 주문 토픽")
    a, _ = ap.parse_known_args(argv)
    import rclpy
    import uvicorn
    from rclpy.executors import SingleThreadedExecutor

    rclpy.init()
    view = LoopView()
    feed = VisionFeed()
    db = IncidentDB()                                     # MONGO_URI · 패키지 resource/.env (주소는 남기지 않음)
    box_db = IncidentDB(coll="LoopingBoxEvent")           # 상자 찾기 기록 (docs/2026-12-03-상자찾기-설계.md E)
    diag = DiagStore(on_incident=db.put, software=_git_short())
    res = Resources()
    res.start()
    node = make_bridge(view, feed, diag, box_db)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    topic = (lambda: a.order_topic) if a.order_topic else None
    app = create_app(view, node.send, topic, feed, diag, db, res, box_db=box_db)
    print(f"packing_looping ui: http://localhost:{a.port}  (노드: ros2 run packing_looping node)", flush=True)
    try:
        uvicorn.run(app, host=a.host, port=a.port, log_level="warning")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

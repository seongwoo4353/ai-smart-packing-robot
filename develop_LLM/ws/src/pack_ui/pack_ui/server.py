"""새 구조 화면 (기존 ui 패키지와 따로): 흐름도 위에 '지금 하는 동작' 을 빛으로 보여 주고, 개발자 화면에서 조정 값을 DB 에 저장.

  python3 -m pack_ui.server --port 8090                 # 빌드 없이 (PYTHONPATH 에 pack_core · pack_sim · pack_ui)
  ros2 run pack_ui server --port 8090                   # colcon 빌드 뒤
  UI_DEV_PIN=1234 ros2 run pack_ui server               # 개발자 화면 PIN (기존 ui 와 같은 환경변수, 없으면 PIN 없이 + 경고)
  ros2 run pack_ui server --source ros                  # 실물 · 에뮬레이터: 지금 시스템 토픽 + /pack/flow 를 보여 줌
  ros2 run pack_ui server --source ros --robot real --arm true --robot-yaml …/robot.yaml --repo-root …
                                                        # 실물 시작값 판단 (pack_core.profile) · 저장소 real 따로
  보통은 cobot2_bringup system.launch.py 가 이 인자들을 채워 띄운다 (flow_ui:=on).

API
  GET  /api/flow                 흐름도 정의 (flow_spec)
  GET  /api/events?since=N       SSE: 노드 이동 · 기록 · 튜너 소식
  GET  /api/state                지금 노드 · 데모 · 튜너 상태
  POST /api/sim/start · stop     구조 화면 가상 데모 {case, speed} (새 지휘 Conductor). mock · sim 에서만
  GET  /api/demo_cases           데모 상황 목록 · 허용 여부
  GET  /api/params               조정 값 (저장 위치 · 바뀐 기록 포함)
  POST /api/params               개발자: 값 · 잠금 저장           (헤더 X-Dev-Pin)
  POST /api/params/reset         개발자: 제안값으로 되돌리기
  POST /api/tune/start · stop    개발자: 저장소 값에서 시작해 최적점 찾기 (가상 에피소드, profile sim 에서만)
  GET  /api/profile              실행 환경 판단 (제안값 → 판단값 · 이유 · 경고)
  GET  /api/orchestra            LLM 지휘 화면 정의: 하네스 사다리 · 허용 행동 · 코드 규칙 + plan-agents 에이전트 그림
  POST /api/orchestra/try        사건 하나를 하네스에 넣어 봄 (가짜 LLM 만, 실제 API 안 부름) → 'decision' 소식
  GET  /api/agent/runs[/{name}]  plan-agents 실행 기록 (runs/*/report.json) 목록 · 하나

web_ui 안에 붙기 (2026-11-30 통합): ui 패키지 web_ui 가 create_app(..., ros_node=UiBridge) 를 /flow 에 mount 한다.
  화면 주소는 모두 상대 경로라 / (혼자) 와 /flow/ (web_ui 안) 둘 다 된다. ?embed=1 이면 머리줄을 숨긴다.
"""
from __future__ import annotations

import argparse
import asyncio
import hmac
import json
import os
import sys
from pathlib import Path

from fastapi import Body, FastAPI, Header, HTTPException, Request
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles

from pack_core.profile import RunProfile, judge, load_robot_yaml
from pack_core.store import open_store

from . import orchestra
from .feeds import DEMO_CASES, ConductorFeed, FlowBus, RosFlowFeed, TunerRunner, clean
from .flow_spec import spec

WEB = Path(__file__).resolve().parent / "web"


def create_app(store=None, bus: FlowBus | None = None, pin: str | None = None, source: str = "sim",
               profile: RunProfile | None = None, ros_node=None, repo_root: str | None = None,
               allow_demo: bool | None = None) -> FastAPI:
    """ros_node: 이미 도는 rclpy 노드 (web_ui 안에 붙을 때). 없으면 source=ros 일 때 자기 노드를 만든다.
    repo_root: plan-agents 실행 기록(runs) 을 찾을 저장소 위치."""
    profile = profile or RunProfile("sim")
    allow_demo = (source == "sim") if allow_demo is None else bool(allow_demo)   # 실물 연결 중에는 가상 데모 금지
    store = store if store is not None else open_store(profile=profile)
    bus = bus or FlowBus()
    pin = os.environ.get("UI_DEV_PIN", "") if pin is None else pin
    app = FastAPI(title="pack_ui")
    app.state.store, app.state.bus = store, bus
    app.state.allow_demo = allow_demo            # web_ui 가 mock · sim 에서만 켬 (시험이 봄)
    app.state.sim, app.state.tuner = None, None
    app.state.ros = None
    if source == "ros":
        feed = RosFlowFeed(bus)
        if ros_node is not None:
            feed.attach(ros_node)
        else:
            app.state.ros = feed
            feed.start()
    if not repo_root:
        repo_root = orchestra.find_repo_root()

    def dev(x_dev_pin: str) -> None:
        if pin and not hmac.compare_digest(x_dev_pin or "", pin):
            raise HTTPException(401, "개발자 PIN 이 맞지 않습니다")

    @app.get("/")
    def index():
        return FileResponse(WEB / "index.html")

    app.mount("/static", StaticFiles(directory=str(WEB)), name="static")

    @app.get("/api/flow")
    def flow():
        return spec()

    @app.get("/api/state")
    def state():
        sim, tun = app.state.sim, app.state.tuner
        return clean({**bus.snapshot(), "source": source, "pin_set": bool(pin), "store": store.where,
                      "profile": profile.name, "moves": profile.moves,
                      "unavailable_nodes": sorted(profile.unavailable_nodes),
                      "allow_demo": allow_demo, "sim_running": bool(sim and sim.running), "tune_running": bool(tun and tun.running),
                      "tune_done": tun.done if tun else 0})

    @app.get("/api/events")
    async def events(request: Request, since: int = -1):
        start = bus.seq if since < 0 else since

        async def gen():
            last, idle = start, 0.0
            snap = bus.snapshot()
            yield f"event: snapshot\ndata: {json.dumps(clean(snap), ensure_ascii=False)}\n\n"
            while not await request.is_disconnected():
                evs = bus.since(last)
                for e in evs:
                    last = e["seq"]
                    yield f"data: {json.dumps(e, ensure_ascii=False)}\n\n"
                idle = 0.0 if evs else idle + 0.03
                if idle > 15:
                    idle = 0.0
                    yield ": ping\n\n"
                await asyncio.sleep(0.03)
        return StreamingResponse(gen(), media_type="text/event-stream",
                                 headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})

    @app.get("/api/demo_cases")
    def demo_cases():
        return {"cases": [{"key": k, "name": v["name"]} for k, v in DEMO_CASES.items()], "allowed": allow_demo}

    @app.post("/api/sim/start")
    def sim_start(body: dict = Body(default={})):
        """구조 화면 가상 데모: 새 지휘(Conductor) 가상 주문 1건. body {"case", "speed"}."""
        if not allow_demo:
            raise HTTPException(409, "실물 연결 중에는 가상 데모를 돌리지 않습니다")
        if app.state.sim and app.state.sim.running:
            raise HTTPException(409, "데모가 이미 돌고 있습니다. 멈춘 뒤 다시 시작하세요")
        case = str(body.get("case", "normal"))
        if case not in DEMO_CASES:
            raise HTTPException(400, f"case 는 {' | '.join(DEMO_CASES)}")
        feed = ConductorFeed(bus, case, speed=float(body.get("speed", 1.0)), seed=int(body.get("seed", 1)))
        app.state.sim = feed
        feed.start()
        return {"ok": True, "case": case, "name": DEMO_CASES[case]["name"]}

    @app.post("/api/sim/stop")
    def sim_stop():
        if app.state.sim:
            app.state.sim.stop()
        return {"ok": True}

    @app.post("/api/sim/speed")
    def sim_speed(body: dict = Body(...)):
        if app.state.sim:
            app.state.sim.speed = max(0.05, float(body.get("speed", 0.5)))
        return {"ok": True}

    @app.get("/api/profile")
    def profile_info():
        return clean(profile.to_dict())

    # ---------------- LLM 지휘
    @app.get("/api/orchestra")
    def orchestra_spec():
        return {"harness": orchestra.harness_spec(), "agent": orchestra.agent_spec(),
                "runs_found": orchestra.runs_dir(repo_root) is not None}

    @app.post("/api/orchestra/try")
    def orchestra_try(body: dict = Body(...)):
        try:
            rec = orchestra.try_event(str(body.get("kind", "")), str(body.get("case", "llm")),
                                      str(body.get("llm", "fake")), int(body.get("used_calls", 0)),
                                      bool(body.get("long_state", False)))
        except ValueError as e:
            raise HTTPException(400, str(e))
        bus.publish("decision", data={**rec, "src": "시험"})
        return clean(rec)

    @app.get("/api/agent/runs")
    def agent_runs():
        return {"runs": orchestra.list_agent_runs(repo_root)}

    @app.get("/api/agent/runs/{name}")
    def agent_run(name: str):
        try:
            return clean(orchestra.load_agent_run(repo_root, name))
        except (OSError, ValueError):
            raise HTTPException(404, "실행 기록 없음")

    @app.get("/api/params")
    def params():
        cur = store.load()
        return clean({"where": store.where, "pin_set": bool(pin), "params": [p.to_dict() for p in cur.values()],
                      "changes": store.changes(30)})

    @app.post("/api/params")
    def params_save(body: dict = Body(...), x_dev_pin: str = Header(default="")):
        dev(x_dev_pin)
        who = str(body.get("who") or "개발자 화면")
        errors = store.edit(body.get("updates", {}), who)
        return {"ok": not errors, "errors": errors}

    @app.post("/api/params/reset")
    def params_reset(body: dict = Body(...), x_dev_pin: str = Header(default="")):
        dev(x_dev_pin)
        store.reset(list(body.get("keys", [])), "개발자 화면")
        return {"ok": True}

    @app.post("/api/tune/start")
    def tune_start(body: dict = Body(default={}), x_dev_pin: str = Header(default="")):
        dev(x_dev_pin)
        if profile.name != "sim" or source != "sim":
            raise HTTPException(409, "실물 환경에서는 가상 에피소드로 최적점을 찾지 않습니다 (가상 값이 실물 값을 덮음). "
                                     "실물 기록으로 찾는 기능은 pack_ros 연결 뒤에 켭니다")
        if app.state.tuner and app.state.tuner.running:
            raise HTTPException(409, "최적점 찾기가 이미 돌고 있습니다")
        run = TunerRunner(bus, store, episodes=int(body.get("episodes", 200)), batch=int(body.get("batch", 8)),
                          proposer=str(body.get("proposer", "coordinate")), seed=int(body.get("seed", 0)))
        app.state.tuner = run
        run.start()
        return {"ok": True}

    @app.post("/api/tune/stop")
    def tune_stop(x_dev_pin: str = Header(default="")):
        dev(x_dev_pin)
        if app.state.tuner:
            app.state.tuner.stop()
        return {"ok": True}

    @app.on_event("shutdown")
    def _shutdown():
        for w in (app.state.sim, app.state.tuner, app.state.ros):
            if w:
                w.stop(0.5)

    return app


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--source", choices=["sim", "ros"], default="sim")
    ap.add_argument("--json", default="", help="DB 대신 이 JSON 파일에 저장 (비우면 DB → 안 되면 ~/.cache JSON)")
    ap.add_argument("--robot", default="none", help="none | virtual | real (launch robot 스위치)")
    ap.add_argument("--arm", default="false")
    ap.add_argument("--vel", default="30")
    ap.add_argument("--model-path", default="")
    ap.add_argument("--robot-yaml", default="", help="robot_control config/robot.yaml (실물 시작값 판단에 씀)")
    ap.add_argument("--repo-root", default="", help="db/.env 를 찾을 저장소 위치")
    a, _ = ap.parse_known_args(argv)
    sys.stdout.reconfigure(line_buffering=True)        # launch 화면에 판단 · 경고가 바로 보이게
    import uvicorn
    from pack_core.store import JsonParamStore
    cfg = {}
    if a.robot_yaml:
        try:
            cfg = load_robot_yaml(a.robot_yaml)
        except OSError as e:
            print(f"주의: robot.yaml 을 못 읽음 ({e}) → 실물 판단 일부 빠짐")
    profile = judge({"robot": a.robot, "arm": a.arm, "vel": a.vel, "model_path": a.model_path}, cfg)
    store = JsonParamStore(a.json, profile=profile) if a.json else open_store(start=a.repo_root or None,
                                                                               profile=profile)
    app = create_app(store=store, source=a.source, profile=profile, repo_root=a.repo_root or None)
    print(f"pack_ui: http://{a.host}:{a.port}  · 환경 {profile.name} · 저장 위치: {store.where}")
    for n in profile.notes:
        if n.changed:
            print(f"  [판단] {n.key}: {n.seed} → {n.value}  ({n.reason})")
    for w in profile.warnings:
        print(f"  [경고] {w}")
    if not os.environ.get("UI_DEV_PIN"):
        print("주의: UI_DEV_PIN 이 없어 개발자 화면이 PIN 없이 열립니다")
    uvicorn.run(app, host=a.host, port=a.port, log_level="warning")


if __name__ == "__main__":
    main()

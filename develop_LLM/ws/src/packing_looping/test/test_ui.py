"""화면: payload(노드가 보내는 것) · LoopView(화면 상태) · server(API). ROS 없이."""
import json
import socket
import threading
import time
import urllib.error
import urllib.request

import pytest

from packing_looping.adapters import assemble
from packing_looping.contracts import MODE_TOPIC, Ev, Stage
from packing_looping.fakes import KinSim
from packing_looping.ros.bus import to_json
from packing_looping.ros.node import UI_EVENTS
from packing_looping.ros.real import boxes_from_seed, catalog_from_seed
from packing_looping.seed.ontology import load_product_seed, seed_paths
from packing_looping.ui.payload import info_payload, preview_payload
from packing_looping.ui.view import LoopView


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def seed():
    products = load_product_seed(*seed_paths())
    with open(seed_paths()[0], encoding="utf-8") as f:
        boxes = boxes_from_seed(json.load(f))
    return products, catalog_from_seed(products), boxes


def sim_with_view(clock=None):
    """가상 주문 하나를 노드와 같은 방식(JSON 문자열)으로 화면 상태에 흘려 넣는다."""
    products, catalog, boxes = seed()
    names = list(catalog)[:2]
    sim = KinSim({f"o{i}": (n, catalog[n].dims, xy) for i, (n, xy) in enumerate(zip(names, [(-50.0, 0.0), (150.0, 0.0)]))})
    origin = (450.0, -100.0, 0.0)
    s, perc, planner, _ = assemble(sim, catalog, boxes, origin, (-150.0, 250.0, -150.0, 300.0))
    sim.perception = perc
    s.hooks.append(sim.tick)
    view = LoopView(clock=clock or (lambda: s.clock.t))
    view.on_info(json.dumps(info_payload("sim", False, "/looping/order", origin, boxes, products), ensure_ascii=False))
    for k in UI_EVENTS:
        s.bus.subscribe(k, lambda m, k=k: view.on_event(to_json(k, m)))
    s.bus.subscribe(MODE_TOPIC, lambda m: view.on_mode(to_json(MODE_TOPIC, m)))
    s.bus.subscribe(Ev.PREVIEW, lambda ev: view.on_preview(json.dumps(preview_payload(ev.data, planner.cur), ensure_ascii=False)))
    return s, view, names


# ------------------------------------------------------------------ payload
def test_info_payload_lists_products_and_boxes():
    products, _, boxes = seed()
    d = json.loads(json.dumps(info_payload("sim", False, "/looping/order", (1, 2, 3), boxes, products)))
    assert d["order_topic"] == "/looping/order" and len(d["products"]) == len(products)
    assert all(len(b["inner_mm"]) == 3 for b in d["boxes"])


def test_preview_payload_has_box_positions():
    s, view, names = sim_with_view()
    s.run(lambda x: x.clock.t >= 0.5)
    s.order({n: 1 for n in names})
    s.run(lambda x: x.conductor.stage not in (Stage.PERCEIVE, Stage.PLAN), 5)   # 새 관측 기다림 (settle)
    assert s.conductor.stage == Stage.WAIT_CONFIRM
    p = view.snapshot()["plan"]
    assert p["box_inner"] and len(p["items"]) == 2
    for it in p["items"]:
        assert len(it["pos_mm"]) == 3 and len(it["size_mm"]) == 3 and it["state"] == "wait"
        assert all(0 <= it["pos_mm"][i] and it["pos_mm"][i] + it["size_mm"][i] <= p["box_inner"][i] + 1e-6 for i in range(2))


# ------------------------------------------------------------------ 화면 상태 (가상 주문 전체)
def test_view_follows_whole_sim_order():
    s, view, names = sim_with_view()
    s.run(lambda x: x.clock.t >= 0.5)
    assert view.snapshot()["actions"]["order"]
    s.order({n: 1 for n in names})
    s.run(lambda x: x.conductor.stage not in (Stage.PERCEIVE, Stage.PLAN), 5)   # 새 관측 기다림 (settle)
    snap = view.snapshot()
    assert snap["stage"] == "WAIT_CONFIRM" and snap["actions"]["confirm"] and not snap["actions"]["order"]
    s.send(Ev.CONFIRM)
    s.run(lambda x: view.snapshot()["progress"]["current"] != "", t_max=30)
    t1 = s.clock.t
    s.run(lambda x: x.clock.t >= t1 + 0.3)                  # 다음 감시 주기의 모드 명령까지
    snap = view.snapshot()
    assert snap["stage"] == "EXECUTE" and snap["mode"]["alive"] and snap["moving_ok"]
    assert [i["state"] for i in snap["plan"]["items"]].count("now") == 1
    assert s.run(t_max=120) == Stage.DONE
    snap = view.snapshot()
    assert snap["stage"] == "DONE" and snap["progress"] == {"done": 2, "total": 2, "current": ""}
    assert all(i["state"] == "done" for i in snap["plan"]["items"])
    assert snap["actions"]["order"] and not snap["actions"]["cancel"]
    assert snap["effective_mode"] in ("IDLE", "CONTINUE") and snap["stopped"] == (snap["effective_mode"] == "IDLE")
    texts = [e["text"] for e in snap["log"]]
    assert any("놓임 확인" in t for t in texts) and any("WAIT_CONFIRM" in t for t in texts)


def test_view_safety_stop_release_resume_buttons():
    s, view, names = sim_with_view()
    s.run(lambda x: x.clock.t >= 0.5)
    s.order({n: 1 for n in names})
    s.run(lambda x: x.conductor.stage not in (Stage.PERCEIVE, Stage.PLAN), 5)   # 새 관측 기다림 (settle)
    s.send(Ev.CONFIRM)
    s.run(lambda x: x.clock.t >= 3.0)
    view.on_safety("stop")
    s.send(Ev.SAFETY_STOP, "화면")
    a = view.snapshot()["actions"]
    assert view.snapshot()["stage"] == "SAFETY_STOP" and a["release"] and not a["resume"]
    view.on_safety("release")
    s.send(Ev.SAFETY_RELEASE)
    a = view.snapshot()["actions"]
    assert not a["release"] and a["resume"]
    s.send(Ev.RESUME)
    snap = view.snapshot()
    assert snap["stage"] not in ("SAFETY_STOP", "DONE") and snap["safety"] == {"stage": False, "input": ""}
    assert s.run(t_max=150) == Stage.DONE


def test_mode_signal_lost_shows_stop():
    c = Clock()
    v = LoopView(clock=c, mode_stale_s=1.0)
    assert v.snapshot()["effective_mode"] == "NO_SIGNAL" and v.snapshot()["stopped"]
    v.on_mode(json.dumps({"mode": "SLOW", "max_speed": 0.3, "ttl": 0.3}))
    assert v.snapshot()["effective_mode"] == "SLOW"
    c.t += 1.5
    snap = v.snapshot()
    assert snap["effective_mode"] == "NO_SIGNAL" and not snap["mode"]["alive"] and not snap["moving_ok"]


def test_view_ignores_garbage():
    v = LoopView(clock=Clock())
    for f in (v.on_event, v.on_mode, v.on_preview, v.on_alert, v.on_info):
        f("not json")
        f("[1,2]")
    v.on_event(json.dumps({"kind": "who_knows", "data": {}}))
    assert v.snapshot()["stage"] == "READY"


def test_needs_human_enables_resume():
    v = LoopView(clock=Clock())
    v.on_event(json.dumps({"kind": "stage", "data": {"from": "EXECUTE", "to": "PAUSED", "why": "x"}}))
    assert not v.snapshot()["actions"]["resume"]
    v.on_event(json.dumps({"kind": "stage", "data": {"from": "PAUSED", "to": "PAUSED", "why": "사람 확인 필요: 모름"}}))
    assert v.snapshot()["needs_human"] and v.snapshot()["actions"]["resume"]


# ------------------------------------------------------------------ 서버 API
def _free_port():
    with socket.socket() as so:
        so.bind(("127.0.0.1", 0))
        return so.getsockname()[1]


class Api:
    """실제 uvicorn 서버 (apt 의 starlette TestClient 가 새 httpx 와 안 맞음 — pack_ui 시험과 같은 방식)."""

    def __init__(self, app):
        import uvicorn
        self.port = _free_port()
        self.server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=self.port, log_level="error"))
        threading.Thread(target=self.server.run, daemon=True).start()
        end = time.monotonic() + 5
        while not self.server.started and time.monotonic() < end:
            time.sleep(0.02)

    def req(self, method, path, body=None):
        data = json.dumps(body).encode() if body is not None else (b"{}" if method == "POST" else None)
        r = urllib.request.Request(f"http://127.0.0.1:{self.port}{path}", data=data, method=method,
                                   headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(r, timeout=5) as resp:
                return resp.status, resp.read().decode()
        except urllib.error.HTTPError as e:
            return e.code, e.read().decode()

    def post(self, path, body=None):
        return self.req("POST", path, body)[0]


@pytest.fixture
def api():
    pytest.importorskip("uvicorn")
    from packing_looping.ui.server import create_app
    products, _, boxes = seed()
    view, sent = LoopView(clock=Clock()), []
    a = Api(create_app(view, lambda topic, text: sent.append((topic, text)), dev_pin=""))
    yield a, view, sent, products, boxes
    a.server.should_exit = True


def test_api_order_needs_node_info_then_sends_order_json(api):
    client, view, sent, products, boxes = api
    pid = next(iter(products))
    assert client.post("/api/order", {"items": [{"product_id": pid, "quantity": 2}]}) == 409
    view.on_info(json.dumps(info_payload("sim", False, "/x/order", (0, 0, 0), boxes, products)))
    assert client.post("/api/order", {"items": []}) == 400
    assert client.post("/api/order", {"items": [{"product_id": pid, "quantity": 2}]}) == 200
    topic, text = sent[-1]
    o = json.loads(text)
    assert topic == "/x/order" and o["order_status"] == "ok" and o["items"] == [{"product_id": pid, "quantity": 2}]
    from packing_looping.ros.real import order_names            # 노드가 그대로 읽을 수 있는가
    assert order_names(text, products)[1] == {products[pid].product_name: 2}


def test_api_scene_order_sends_empty_items(api):
    client, view, sent, products, boxes = api
    assert client.post("/api/order_scene", {}) == 409                          # 노드 연결 전
    view.on_info(json.dumps(info_payload("sim", False, "/x/order", (0, 0, 0), boxes, products)))
    assert client.post("/api/order_scene", {}) == 200
    topic, text = sent[-1]
    assert topic == "/x/order" and json.loads(text)["items"] == []
    from packing_looping.ros.real import order_names            # 빈 물건 목록 = 보이는 물건 전부 (노드가 셈)
    assert order_names(text, products)[1] == {}


def test_voice_log_lines_in_talk():
    v = LoopView(clock=lambda: 100.0)
    v.on_voice_log(20, "  듣는 중  2.0s | 소리 크기(RMS)   1274 | 호출어 점수 최대 0.00 (기준 0.3)")
    v.on_voice_log(20, "호출어 감지 (점수 0.91)")
    v.on_voice_log(20, "STT: 포장 진행해 줘")                       # 말풍선(/stt/text)과 겹침 → 뺌
    v.on_voice_log(40, "음성 처리 실패: PortAudioError")
    t = v.snapshot()["talk"]
    assert t["listen"].startswith("듣는 중") and t["listen_at"] == 100.0
    assert [(l["who"], l["level"]) for l in t["lines"]] == [("log", "info"), ("log", "err")]


def test_home_off_while_safety_latched():
    v = LoopView(clock=lambda: 100.0)
    assert v.snapshot()["actions"]["home"]
    v.on_safety("stop")
    a = v.snapshot()["actions"]
    assert not a["home"] and a["release"]                          # 해제 먼저
    v.on_safety("release")
    assert v.snapshot()["actions"]["home"]


def test_api_buttons_follow_stage(api):
    client, view, sent, *_ = api
    assert client.post("/api/confirm", {"ok": True}) == 409
    assert client.post("/api/resume") == 409
    assert client.post("/api/safety", {"cmd": "release"}) == 409
    view.on_event(json.dumps({"kind": "stage", "data": {"from": "PLAN", "to": "WAIT_CONFIRM", "why": ""}}))
    assert client.post("/api/confirm", {"ok": True}) == 200
    assert client.post("/api/pause") == 200
    assert client.post("/api/cancel") == 200
    assert client.post("/api/safety", {"cmd": "stop"}) == 200
    assert client.post("/api/safety", {"cmd": "boom"}) == 400
    assert sent == [("/looping/confirm", "yes"), ("/looping/pause", "pause"), ("/voice/command", "cancel"),
                    ("/looping/safety", "stop")]


def test_api_state_and_page(api):
    client, *_ = api
    code, body = client.req("GET", "/api/state")
    assert code == 200 and json.loads(body)["stage"] == "READY"
    assert "포장 로봇" in client.req("GET", "/")[1]
    for f in ("app.js", "style.css"):
        assert client.req("GET", f"/static/{f}")[0] == 200


def test_view_grasp_events_and_human_flags():
    v = LoopView(clock=Clock())
    v.on_preview(json.dumps({"order_id": "o", "version": 1, "box_id": "B", "items": [{"item_id": "A#1", "target": [0, 0, 0]}]}))
    v.on_event(json.dumps({"kind": "stage", "data": {"from": "WAIT_CONFIRM", "to": "EXECUTE", "why": ""}}))
    v.on_event(json.dumps({"kind": "exec_step", "data": {"item_id": "A#1"}}))
    assert v.snapshot()["actions"]["pause"]
    v.on_event(json.dumps({"kind": "picked", "data": {"step": {"item_id": "A#1"}, "width": 50}}))
    assert v.snapshot()["plan"]["items"][0]["state"] == "held"
    v.on_event(json.dumps({"kind": "grasp_bad", "data": {"step": {"item_id": "A#1"}, "why": "폭"}}))
    v.on_event(json.dumps({"kind": "stage", "data": {"from": "EXECUTE", "to": "PAUSED", "why": "사람 확인 필요: x",
                                                     "needs_human": True, "release_on_resume": True}}))
    snap = v.snapshot()
    assert snap["needs_human"] and snap["release_on_resume"] and snap["actions"]["resume"] and not snap["actions"]["pause"]


# ------------------------------------------------------------------ 12-02 3탭: 음성 대화 · 수동 조작 · 개발자 API
def test_view_talk_from_voice_topics():
    v = LoopView(clock=Clock())
    v.on_stt("오레오 하나 담아줘")
    v.on_response(json.dumps({"kind": "order", "text": "오레오 1개 주문할게요", "order": {}}))
    v.on_response("")
    t = v.snapshot()["talk"]
    assert t["stt"] == "오레오 하나 담아줘" and t["say"] == "오레오 1개 주문할게요"
    assert [x["who"] for x in t["lines"]] == ["me", "bot"]


def test_view_manual_buttons_follow_stage_and_teach():
    v = LoopView(clock=Clock())
    a = v.snapshot()["actions"]
    assert a["home"] and a["teach_on"] and not a["teach_off"]
    v.on_event(json.dumps({"kind": "manual", "data": {"cmd": "teach_on", "ok": True, "why": "교시 모드", "teach": True}}))
    a = v.snapshot()["actions"]
    assert a["teach_off"] and not a["home"] and not a["teach_on"] and not a["order"]
    v.on_event(json.dumps({"kind": "manual", "data": {"cmd": "teach_off", "ok": True, "why": "", "teach": False}}))
    v.on_event(json.dumps({"kind": "stage", "data": {"from": "READY", "to": "PERCEIVE", "why": ""}}))
    a = v.snapshot()["actions"]
    assert not a["home"] and not a["teach_on"]                      # 주문 중에는 수동 조작 버튼 꺼짐


def test_api_dev_manual_pin_and_stage(api):
    client, view, sent, *_ = api
    assert client.post("/api/dev/manual", {"cmd": "jump"}) == 400
    assert client.post("/api/dev/manual", {"cmd": "teach_off"}) == 409
    assert client.post("/api/dev/manual", {"cmd": "home"}) == 200
    assert sent[-1] == ("/looping/manual", json.dumps({"cmd": "home"}))
    view.on_event(json.dumps({"kind": "stage", "data": {"from": "READY", "to": "PERCEIVE", "why": ""}}))
    assert client.post("/api/dev/manual", {"cmd": "teach_on"}) == 409


def test_api_dev_pin_required():
    pytest.importorskip("uvicorn")
    from packing_looping.ui.server import create_app
    a = Api(create_app(LoopView(clock=Clock()), lambda t, x: None, dev_pin="1234"))
    try:
        assert a.post("/api/dev/login", {"pin": "0000"}) == 401
        assert a.post("/api/dev/login", {"pin": "1234"}) == 200
        assert a.post("/api/dev/manual", {"cmd": "home"}) == 401             # 헤더 없음
        assert json.loads(a.req("GET", "/api/dev/auth")[1])["pin_required"] is True
    finally:
        a.server.should_exit = True


def test_api_dev_diag_incidents_flow(api):
    client, view, sent, *_ = api
    code, body = client.req("GET", "/api/dev/diag")
    assert code == 200 and json.loads(body) == {"latest": None, "series": []}
    code, body = client.req("GET", "/api/dev/incidents")
    assert code == 200 and json.loads(body)["memory"] == []
    assert client.req("GET", "/api/dev/incident/none")[0] == 404
    code, body = client.req("GET", "/api/flow")
    assert code == 200 and "nodes" in json.loads(body)


class _BoxDB:
    def __init__(self):
        self.put_docs = []

    def put(self, doc):
        self.put_docs.append(doc)

    def recent(self, n=50):
        return [{"event_id": "e1", "decision": "follow"}], ""

    def status(self):
        return {"ok": True, "why": "저장됨 (1건)"}


def test_api_dev_box_events():
    pytest.importorskip("uvicorn")
    from packing_looping.ui.server import create_app
    a = Api(create_app(LoopView(clock=Clock()), lambda t, x: None, dev_pin="", box_db=_BoxDB()))
    try:
        code, body = a.req("GET", "/api/dev/box_events")
        b = json.loads(body)
        assert code == 200 and b["db"][0]["event_id"] == "e1" and b["db_status"]["ok"] is True and "memory" in b
    finally:
        a.server.should_exit = True


def test_handle_event_puts_box_event_in_db():
    from packing_looping.ui.server import handle_event
    db, view = _BoxDB(), LoopView(clock=Clock())
    handle_event(json.dumps({"kind": "box_event", "data": {"event_id": "e2", "decision": "same"}}), view, None, db)
    handle_event(json.dumps({"kind": "stage", "data": {"from": "READY", "to": "PERCEIVE", "why": ""}}), view, None, db)
    assert [d["event_id"] for d in db.put_docs] == ["e2"]


def _box_ev(view, decision, move_count, when="box_check", step=1):
    doc = {"event_id": f"e{step}", "wall_time": 1764738131.0, "when": when, "step": step, "decision": decision,
           "from_pose": [333.6, 74.2, 0.0], "to_pose": [321.0, 66.0, -1.8], "delta": [-12.6, -8.2, 15.0, 1.8],
           "move_count": move_count, "why": "x"}
    view.on_event(json.dumps({"kind": "box_event", "data": doc}))


def test_view_box_event_lines_and_moves():
    v = LoopView(clock=Clock())
    _box_ev(v, "follow", 1, step=1)
    _box_ev(v, "same", 1, step=2)
    _box_ev(v, "follow", 2, step=3)
    b = v.snapshot()["box_log"]
    assert len(b["lines"]) == 3 and b["moves"] == 2 and b["lines"][0]["step"] == 3 and b["lines"][0]["decision"] == "follow"
    assert b["lines"][0]["from"] == [333.6, 74.2, 0.0] and b["lines"][0]["delta"] == [-12.6, -8.2, 15.0, 1.8]
    v.on_event(json.dumps({"kind": "box_event", "data": {"when": "summary", "moves": 2}}))
    assert len(v.snapshot()["box_log"]["lines"]) == 3


def test_view_new_order_clears_box_log():
    v = LoopView(clock=Clock())
    _box_ev(v, "follow", 1)
    v.on_event(json.dumps({"kind": "stage", "data": {"from": "READY", "to": "PERCEIVE", "why": ""}}))
    assert v.snapshot()["box_log"] == {"lines": [], "moves": 0}

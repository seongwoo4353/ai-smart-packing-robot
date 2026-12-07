"""전체 흐름 시험 (ROS 2): 음성(마이크) · CV(카메라) → DB 저장 → 동작 계획 → 협동로봇 동작 계획 · 제어.

  음성   VoiceOrderNode (진짜 노드. 마이크 녹음 · STT · LLM 만 가짜) ── /order ──────────────┐
                                                               └─ /db/order ─→ DB      │
  CV     FakePerception (진짜 물건 1개씩, 몽쉘은 세워 둠) ── /perception/objects ─→ 계획 ◀┘
                                  /perception/inventory (수량, UI 와 같은 형식) ─→ 음성
  DB     MockDb (integration_mock, JSON 파일)  ← /db/order · /db/save_instances · /db/save_run
  계획   PlannerNode: 물품 판단(DB 상품) → 온도 층(차가운 것 아래) → 가장 작은 상자 꽉 채우기(EMS + 분기 한정)
  제어   PackSimServer (pack_control_sim, RViz 모드): /pack → TCP 경유점 → 실행 → 결과
  UI     UiBridge + FastAPI 앱 (ui.web_ui, 진짜 코드. 화면 대신 HTTP 시험 클라이언트) ── /voice/order · /voice/command
         ← /response · /order · /stt/text · /alert · /pack/_action/status (2026-11-29 통합)

실행 (빌드 후):
  source /opt/ros/jazzy/setup.bash && source ~/cobot2/ws/install/setup.bash
  cd ~/cobot2/ws/src/test/e2e && python3 -m pytest test_full_flow.py -v
"""
import json
import os
import random
import threading
import time
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("packing_interfaces.srv")

DB_DIR = None   # 모듈 픽스처에서 정함

# 상품 온도 (DB 온톨로지 packing.ttl: P001 빼빼로 · P004 몽쉘 = 차가움)
COLD = {"P001", "P004"}


# ------------------------------------------------------------------------------------------- 가짜 장치
class FakeRecorder:
    def __init__(self, *a, **k):
        pass

    def record(self):
        return b"fake-audio"


class FakeSTT:
    text = ""

    def __init__(self, *a, **k):
        pass

    def transcribe(self, audio):
        return FakeSTT.text


class FakeLLMParser:
    """LLM 이 돌려줄 주문 JSON 을 시험에서 정해 둔다 (음성 파트 order_parser 스키마와 같은 모양)."""
    result = {}

    def __init__(self, *a, **k):
        pass

    def parse(self, text, order_id=None):
        return dict(FakeLLMParser.result, raw_text=text)


class FakeTTS:
    name = "fake"

    def speak(self, text):
        pass


@pytest.fixture(scope="module")
def flow(tmp_path_factory):
    import voice_processing.voice_order_node as von
    von.OpenAI = lambda *a, **k: SimpleNamespace()
    von.load_api_key = lambda *a, **k: "test"
    von.SpeechToText = FakeSTT
    von.OrderParser = FakeLLMParser
    von.VadRecorder = FakeRecorder
    von.make_tts = lambda *a, **k: FakeTTS()

    db_dir = str(tmp_path_factory.mktemp("mock_db"))
    os.environ["ROS_DOMAIN_ID"] = str(random.randint(150, 230))
    os.environ.pop("CYCLONEDDS_URI", None)
    os.environ["PACKING_PLANNER_CONFIG"] = os.path.join(SRC, "packing_planner", "config")
    rclpy.init(args=["--ros-args", "-p", f"out_dir:={db_dir}", "-p", "use_wakeword:=false",
                     "-p", "auto_listen:=false"])
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from integration_mock.mock_db import MockDb
    from integration_mock.store import JsonStore
    from pack_control_sim.pack_sim_server import PackSimServer
    from packing_interfaces.msg import PackingPlan
    from packing_planner.packing_planner_node import PlannerNode
    from packing_planner.sim_nodes import FakePerception
    from ui.announcer_node import AnnouncerNode
    from ui.web_ui import UiBridge, create_app

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    real_set = {"빼빼로": 1, "오레오": 1, "몽쉘": 1, "마이쮸": 1}
    voice = von.VoiceOrderNode()
    db = MockDb()
    perception = FakePerception(parameter_overrides=[
        Parameter("default_inventory", value=json.dumps(real_set, ensure_ascii=False))])
    planner = PlannerNode(parameter_overrides=[
        Parameter("service_timeout_s", value=1.0), Parameter("pack_timeout_s", value=60.0),
        Parameter("db.source", value="seed"),                    # MongoDB 내보내기 시드 (네트워크 무관)
        Parameter("box_pose.x", value=0.30), Parameter("box_pose.y", value=-0.25),   # 가정값보다 가까이 (실측 전)
        Parameter("confirm.required", value=False), Parameter("pack.per_item", value=False)])   # 확인 팝업 없이 · 한 goal
    control = PackSimServer(parameter_overrides=[Parameter("speed_mm_s", value=100000.0)])
    ui = UiBridge(gate=True)                                     # system_check 없음 → 시험에서 점검 무시를 켬
    spoken = []                                                  # 안내 방송: 진짜 문장 고르기, 소리만 가짜
    announcer = AnnouncerNode(speaker=SimpleNamespace(name="fake", speak=lambda t: (spoken.append(t), print(f"[안내 방송] {t}"))))   # -s 로 보면 문장 순서가 보임
    client = rclpy.create_node("e2e_client")
    got = {"orders": [], "alerts": [], "previews": [], "responses": [], "stt": []}
    client.create_subscription(String, "/stt/text", lambda m: got["stt"].append(m.data), 10)
    client.create_subscription(String, "/order", lambda m: got["orders"].append(json.loads(m.data)), 10)
    client.create_subscription(String, "/alert", lambda m: got["alerts"].append(json.loads(m.data)), 10)
    client.create_subscription(String, "/response", lambda m: got["responses"].append(json.loads(m.data)), 10)
    client.create_subscription(PackingPlan, "/plan/preview", got["previews"].append, latched)
    inv_pub = client.create_publisher(String, "/perception/inventory", latched)
    ex = MultiThreadedExecutor(num_threads=8)
    for n in (voice, db, perception, planner, control, ui, announcer, client):
        ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    inv_pub.publish(String(data=json.dumps(real_set, ensure_ascii=False)))   # 카메라 수량 (UI 와 같은 형식)
    _wait(lambda: voice.inventory, 5, "음성 노드가 선반 수량을 받음")
    http = _UiServer(create_app(ui))                             # 진짜 uvicorn 서버 (web_ui main 과 같은 방식)
    ns = SimpleNamespace(voice=voice, db=db, store=JsonStore(db_dir), planner=planner, control=control, got=got,
                         ui=ui, http=http, spoken=spoken)
    yield ns
    http.stop()
    ex.shutdown()
    rclpy.shutdown()


SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


class _UiServer:
    """web_ui FastAPI 앱을 빈 포트에서 uvicorn 으로 띄우고 HTTP 로 부른다 (브라우저 대신)."""

    def __init__(self, app):
        import socket
        import uvicorn
        with socket.socket() as sk:
            sk.bind(("127.0.0.1", 0))
            self.port = sk.getsockname()[1]
        self.server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=self.port, log_level="warning"))
        threading.Thread(target=self.server.run, daemon=True).start()
        _wait(lambda: self.server.started, 10, "UI 서버 시작")

    def _call(self, method, path, body=None):
        import urllib.error
        import urllib.request
        data = json.dumps(body).encode() if body is not None else (b"{}" if method == "POST" else None)
        req = urllib.request.Request(f"http://127.0.0.1:{self.port}{path}", data=data, method=method,
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return SimpleNamespace(status_code=r.status, json=(lambda d=r.read(): json.loads(d)))
        except urllib.error.HTTPError as e:
            return SimpleNamespace(status_code=e.code, json=(lambda d=e.read(): json.loads(d)))

    def get(self, path):
        return self._call("GET", path)

    def post(self, path, json=None):
        return self._call("POST", path, json)

    def stop(self):
        self.server.should_exit = True


def _wait(cond, timeout, what):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    raise AssertionError(f"시간 초과: {what}")


def _speak(flow, sentence, items):
    """사용자가 말함 → (가짜) STT → (가짜) LLM → 진짜 음성 노드 converse()."""
    FakeSTT.text = sentence
    FakeLLMParser.result = {"order_status": "ok", "mode": "simple", "question": "", "conditions": [],
                            "items": [{"name": n, "count": c} for n, c in items.items()]}
    n_before = len(flow.control.history)
    order = flow.voice.converse()
    assert order["order_status"] == "ok", order
    oid = order["order_id"]
    fail = lambda: [a for a in flow.got["alerts"] if a.get("order_id") == oid and a["kind"] != "box_selected"]
    _wait(lambda: len(flow.control.history) > n_before or fail(), 60, "제어 결과")
    assert not fail(), fail()
    _wait(lambda: not flow.planner._busy.locked(), 10, "계획 노드가 주문 처리를 끝냄")   # DB 저장까지
    return order


def _layers_ok(plan):
    """온도 층: 차가운 물건 위에는 놓아도 되지만, 상온 물건 위에 차가운 물건을 놓으면 안 된다."""
    items = [(it.product_id, it.placement_min_corner_mm, it.placed_size_mm) for it in plan.items]
    bad = []
    for pa, ca, sa in items:
        for pb, cb, sb in items:
            on_top = abs(cb.z - (ca.z + sa.z)) < 1.0 and \
                min(ca.x + sa.x, cb.x + sb.x) > max(ca.x, cb.x) and min(ca.y + sa.y, cb.y + sb.y) > max(ca.y, cb.y)
            if on_top and pa not in COLD and pb in COLD:
                bad.append(f"상온 {pa} 위에 차가운 {pb}")
    return bad


def _smaller_boxes_fail(plan, objects_ids):
    """고른 상자보다 작은 상자에는 같은 물건이 다 들어가지 않는지 (= 가장 작은 상자)."""
    from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
    from packing_planner.planner import PlannerConfig, create_plan
    from packing_planner.sim_scene import inventory_to_scene
    from packing_planner.grasp import SceneObj
    from packing_planner.transforms import BoxPose
    from dataclasses import replace
    P, B = load_product_seed(*seed_paths()), load_box_seed(seed_paths()[0])
    objs, _ = inventory_to_scene(objects_ids, P)
    shelf = [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, 0.0, quat=o.quat) for o in objs]
    cfg = replace(PlannerConfig(), box_pose=BoxPose(0.30, -0.25, 0.0, 0.0))
    order = {}
    for o in objs:
        order[o.product_id] = order.get(o.product_id, 0) + 1
    chosen = next(b for b in B if b.box_id == plan.box_id)
    vol = lambda b: b.width * b.length * b.height
    return all(not create_plan(order, shelf, P, B, cfg, "simple", b.box_id).success
               for b in B if vol(b) < vol(chosen))


# ------------------------------------------------------------------------------------------- 시험
def test_full_flow_real_four_items(flow):
    """'빼빼로 오레오 몽쉘 마이쮸 하나씩 넣어 줘' → DB → 계획(2-1호, 몽쉘 밀어 놓기) → 제어 성공 → DB 결과."""
    order = _speak(flow, "빼빼로 오레오 몽쉘 마이쮸 하나씩 넣어 줘", {"빼빼로": 1, "오레오": 1, "몽쉘": 1, "마이쮸": 1})
    oid = order["order_id"]
    # ① 음성 (흐름도 A1 STT → A2 요청 분석 → A3 주문 JSON, A7 응답) → /stt/text · /order · /response · DB(Order)
    assert flow.got["stt"][-1] == "빼빼로 오레오 몽쉘 마이쮸 하나씩 넣어 줘"
    assert flow.got["orders"][-1]["order_id"] == oid
    assert any(r["kind"] == "start" and (r.get("order") or {}).get("order_id") == oid for r in flow.got["responses"])
    assert any(d["order_id"] == oid for d in flow.store.all("Order"))
    # ② CV (흐름도 B1 ~ B4 → /perception/objects) → DB(ProductInstance): 인식된 물건 4개
    _wait(lambda: len(flow.store.all("ProductInstance")) >= 4, 5, "ProductInstance 저장")
    # ③ 계획 (흐름도 D1 매칭 → D2 온도 구역 → D3 층별 → D4 3D Bin Packing → D5 유효성 검사 → /pack)
    plan, result = flow.control.history[-1]
    assert sorted(it.product_id for it in plan.items) == ["P001", "P002", "P003", "P004"]
    assert plan.box_id == "B003"                                         # 몽쉘(눕혀 235×202)은 2-1호에만
    assert [it.product_id for it in plan.items if it.place_method == "push_down"] == ["P004"]
    assert next(it for it in plan.items if it.product_id == "P004").gripper_grip_width_mm == 58   # 58mm 로 잡기
    assert _layers_ok(plan) == []
    assert _smaller_boxes_fail(plan, {"빼빼로": 1, "오레오": 1, "몽쉘": 1, "마이쮸": 1})
    # ④ 제어 (흐름도 E1 Action Server → E2 파지 → E3 적재 → /pack result)
    assert result.success and result.completed_count == 4
    # ⑤ 포장 완료 → /db/save_run → DB 회차 기록 (흐름도 F → RUN: PackingResult · Order product_id)
    _wait(lambda: any(d.get("order_id") == oid for d in flow.store.all("PackingResult")), 5, "PackingResult 저장")
    pr = next(d for d in flow.store.all("PackingResult") if d["order_id"] == oid)
    assert pr["box_id"] == "B003" and pr["packing_status"] == "completed" and len(pr["placements"]) == 4
    saved_order = next(d for d in flow.store.all("Order") if d["order_id"] == oid)
    assert {i.get("product_id") for i in saved_order["items"]} == {"P001", "P002", "P003", "P004"}
    assert [a["kind"] for a in flow.got["alerts"] if a.get("order_id") == oid] == ["box_selected"]


def test_full_flow_cold_items_below_room_items(flow):
    """빼빼로(차가움) · 오레오 · 마이쮸(상온): 가장 작은 상자(2호)에, 차가운 빼빼로가 아래층."""
    order = _speak(flow, "빼빼로 오레오 마이쮸 넣어 줘", {"빼빼로": 1, "오레오": 1, "마이쮸": 1})
    plan, result = flow.control.history[-1]
    assert plan.order_id == order["order_id"] and result.success
    assert plan.box_id == "B002"                                         # 1호는 오레오 222 가 안 들어감
    assert _layers_ok(plan) == []
    assert _smaller_boxes_fail(plan, {"빼빼로": 1, "오레오": 1, "마이쮸": 1})
    pep = next(it for it in plan.items if it.product_id == "P001")
    room_tops_under_cold = [it for it in plan.items if it.product_id != "P001"
                            and it.placement_min_corner_mm.z + it.placed_size_mm.z <= pep.placement_min_corner_mm.z - 1]
    assert room_tops_under_cold == []                                    # 빼빼로 아래에 상온 물건 없음


def test_full_flow_smallest_box_for_small_items(flow):
    """빼빼로 + 마이쮸: 1호(가장 작은 상자)에 꽉 채움."""
    _speak(flow, "빼빼로랑 마이쮸 넣어 줘", {"빼빼로": 1, "마이쮸": 1})
    plan, result = flow.control.history[-1]
    assert result.success and plan.box_id == "B001"


def test_full_flow_unknown_item_stops_with_alert(flow):
    """선반에 없는 물건(계란)을 말하면: 음성 노드 수량 확인에서 걸려 계획 · 제어로 가지 않는다."""
    FakeSTT.text = "계란 두 개 넣어 줘"
    FakeLLMParser.result = {"order_status": "ok", "mode": "simple", "question": "", "conditions": [],
                            "items": [{"name": "계란", "count": 2}]}
    n = len(flow.control.history)
    order = flow.voice.converse()
    assert order["order_status"] != "ok"
    time.sleep(1.0)
    assert len(flow.control.history) == n


# ------------------------------------------------------------------------------------------- UI (web_ui) 에서 호출
def test_ui_blocks_start_until_ready_then_override(flow):
    """system_check 가 없으면 UI 는 주문 시작을 막고, 개발자 모드 '점검 무시'를 켜면 시작할 수 있다."""
    flow.ui.gate_override = False
    st = flow.http.get("/api/state").json()
    assert st["check_alive"] is False and st["can_start"] is False
    r = flow.http.post("/api/listen").json()
    assert r["ok"] is False and "system_check" in r["message"]
    assert flow.http.post("/api/dev/gate", json={"override": True}).json().get("ok", True)
    assert flow.http.get("/api/state").json()["can_start"] is True


def test_ui_listen_button_runs_order_to_robot_and_shows_result(flow):
    """화면 '음성 주문' 버튼 → /voice/order → 음성 노드 → /order → 계획 → /pack → 화면 상태 (응답 · 상자 · 완료 횟수)."""
    flow.ui.gate_override = True
    FakeSTT.text = "빼빼로랑 마이쮸 넣어 줘"
    FakeLLMParser.result = {"order_status": "ok", "mode": "simple", "question": "", "conditions": [],
                            "items": [{"name": "빼빼로", "count": 1}, {"name": "마이쮸", "count": 1}]}
    _wait(lambda: flow.http.get("/api/state").json()["voice_ready"], 5, "UI 가 /voice/order 를 봄")
    done_before = flow.http.get("/api/state").json()["stats"]["done"]
    n_before = len(flow.control.history)
    r = flow.http.post("/api/listen").json()
    assert r["ok"], r
    _wait(lambda: len(flow.control.history) > n_before, 60, "UI 버튼 → 제어 결과")
    _wait(lambda: not flow.planner._busy.locked(), 10, "계획 노드가 주문 처리를 끝냄")
    plan, result = flow.control.history[-1]
    assert result.success and plan.box_id == "B001"
    _wait(lambda: flow.http.get("/api/state").json()["stats"]["done"] > done_before, 5, "UI 가 /pack 완료를 셈")
    st = flow.http.get("/api/state").json()
    assert st["listening"] is False and st["last_stt"] == "빼빼로랑 마이쮸 넣어 줘"
    assert st["last_order"]["order_id"] == plan.order_id
    texts = [e["text"] for e in st["events"]]
    assert any("상자를 사용합니다" in t for t in texts)                     # 계획 /alert box_selected 가 화면에
    assert any(e["kind"] == "start" for e in st["events"])                  # 음성 응답 "시작하겠습니다"
    assert any(e["kind"] == "voice_result" for e in st["events"])           # /voice/order 응답


def test_ui_cancel_button_reaches_planner(flow):
    """화면 '취소' 버튼 → /voice/command cancel → 계획 노드가 받음 (진행 중이면 /pack 취소)."""
    flow.planner._abort.clear()
    assert flow.http.post("/api/command", json={"cmd": "cancel"}).json()["ok"]
    _wait(lambda: flow.planner._abort.is_set(), 5, "계획 노드가 취소를 받음")
    flow.planner._abort.clear()
    assert flow.http.post("/api/command", json={"cmd": "jump"}).status_code == 400


def test_ui_plan_confirm_buttons_start_and_cancel(flow):
    """계획이 확인을 기다리면 화면에 계획(상자 · 순서)과 네/아니오가 나오고, 네 → 적재, 아니오 → 취소."""
    from rclpy.parameter import Parameter
    flow.ui.gate_override = True
    flow.planner.set_parameters([Parameter("confirm.required", value=True), Parameter("confirm_timeout_s", value=20.0)])
    try:
        def ask(items, sentence):
            FakeSTT.text = sentence
            FakeLLMParser.result = {"order_status": "ok", "mode": "simple", "question": "", "conditions": [],
                                    "items": [{"name": n, "count": c} for n, c in items.items()]}
            _wait(lambda: not flow.planner._busy.locked(), 10, "이전 주문 끝")
            assert flow.http.post("/api/listen").json()["ok"]
            _wait(lambda: flow.http.get("/api/state").json()["plan_pending"], 20, "화면에 확인 요청")
            _wait(lambda: flow.planner._pending_order, 10, "계획 노드가 확인을 기다림")
            return flow.http.get("/api/state").json()["plan"]

        # 네 → 적재
        n_before = len(flow.control.history)
        plan = ask({"빼빼로": 1, "마이쮸": 1}, "빼빼로랑 마이쮸 넣어 줘")
        assert plan["box_id"] == "B001" and plan["box_label"] == "1호"
        assert [i["seq"] for i in plan["items"]] == sorted(i["seq"] for i in plan["items"])
        assert {i["name"] for i in plan["items"]} == {"빼빼로", "마이쮸"}
        assert len(flow.control.history) == n_before                          # 확인 전에는 로봇에 안 보냄
        r = flow.http.post("/api/plan/confirm", json={"confirm": True}).json()
        assert r["ok"], r
        _wait(lambda: len(flow.control.history) > n_before, 60, "네 → 제어")
        _wait(lambda: not flow.http.get("/api/state").json()["plan_pending"], 5, "확인 표시 내려감")
        # 안내 방송: 계획 확인 요청 → 작업 시작 · 물건 진행 → 완료 (상황 순서대로)
        _wait(lambda: "상자 포장을 마쳤습니다. 수고하셨습니다." in flow.spoken, 20, "완료 안내")
        said = flow.spoken
        ask_i = said.index("화면에서 계획을 확인하고 네 또는 아니오를 눌러 주세요.")
        start_i = said.index("로봇 작업을 시작합니다. 로봇 주변에서 떨어져 주세요.")
        assert ask_i < start_i < said.index("상자 포장을 마쳤습니다. 수고하셨습니다.")
        assert any("번째" in t and "담습니다" in t for t in said[start_i:]), said

        # 아니오 → 취소 (제어로 안 감)
        n_before = len(flow.control.history)
        ask({"오레오": 1}, "오레오 넣어 줘")
        assert flow.http.post("/api/plan/confirm", json={"confirm": False}).json()["ok"]
        _wait(lambda: any(a.get("code") == "USER_CANCELLED" for a in flow.got["alerts"]), 10, "아니오 → 취소 알림")
        _wait(lambda: "작업을 취소했습니다." in flow.spoken, 5, "취소 안내")
        assert len(flow.control.history) == n_before
        # 기다리는 계획이 없으면 버튼은 거절
        _wait(lambda: not flow.planner._busy.locked(), 10, "주문 끝")
        assert flow.http.post("/api/plan/confirm", json={"confirm": True}).json()["ok"] is False
    finally:
        flow.planner.set_parameters([Parameter("confirm.required", value=False)])

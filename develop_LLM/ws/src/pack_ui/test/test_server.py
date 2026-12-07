"""실제 uvicorn 서버를 띄워 HTTP 로 시험 (apt 의 starlette TestClient 가 새 httpx 와 안 맞아서)."""
import json
import socket
import threading
import time
import urllib.error
import urllib.request

import pytest

pytest.importorskip("fastapi")
uvicorn = pytest.importorskip("uvicorn")

from pack_core.store import JsonParamStore  # noqa: E402
from pack_ui.server import create_app  # noqa: E402


@pytest.fixture()
def base(tmp_path):
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    app = create_app(store=JsonParamStore(tmp_path / "p.json"), pin="1234")
    srv = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="error"))
    th = threading.Thread(target=srv.run, daemon=True)
    th.start()
    for _ in range(100):
        if srv.started:
            break
        time.sleep(0.05)
    yield f"http://127.0.0.1:{port}"
    srv.should_exit = True
    th.join(5)


def req(url, body=None, pin=None):
    data = None if body is None else json.dumps(body).encode()
    r = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json", **({"X-Dev-Pin": pin} if pin else {})},
                               method="POST" if body is not None else "GET")
    try:
        with urllib.request.urlopen(r, timeout=10) as f:
            return f.status, f.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def test_pages_and_params(base):
    st, html = req(base + "/")
    assert st == 200 and "지금 하는 일" in html.decode()
    assert req(base + "/static/app.js")[0] == 200
    assert len(json.loads(req(base + "/api/flow")[1])["nodes"]) > 20
    j = json.loads(req(base + "/api/params")[1])
    assert j["where"].startswith("JSON")
    assert req(base + "/api/params", {"updates": {"tune.kappa": {"value": 4}}})[0] == 401
    st, b = req(base + "/api/params", {"updates": {"tune.kappa": {"value": 4}}}, pin="1234")
    assert st == 200 and json.loads(b)["ok"]
    st, b = req(base + "/api/params", {"updates": {"safety.all.missed": {"value": 1}}}, pin="1234")
    assert not json.loads(b)["ok"]
    assert json.loads(req(base + "/api/params")[1])["changes"][0]["to"] == 4


def test_sim_events_stream(base):
    """구조 화면 데모: 새 지휘 가상 주문 → struct 소식 (SSE) → 마지막은 done 단계."""
    assert req(base + "/api/sim/start", {"case": "normal", "speed": 300})[0] == 200
    with urllib.request.urlopen(base + "/api/events?since=0", timeout=60) as f:
        stages, t0 = [], time.time()
        while time.time() - t0 < 50:
            line = f.readline().decode()
            if line.startswith("data:"):
                ev = json.loads(line[5:])
                if ev.get("type") == "struct":
                    stages.append(ev["stage"])
                    if ev["stage"] == "done":
                        break
    assert stages[0] == "scan" and "skill" in stages and stages[-1] == "done"


def test_demo_runs_and_state_has_struct(base):
    assert json.loads(req(base + "/api/state")[1])["struct"] is None
    assert req(base + "/api/sim/start", {"case": "normal", "speed": 2})[0] == 200
    assert req(base + "/api/sim/start", {"case": "normal", "speed": 2})[0] == 409       # 두 번 누름
    for _ in range(100):
        st = json.loads(req(base + "/api/state")[1])
        if st["struct"]:
            break
        time.sleep(0.05)
    assert st["struct"]["impl"] and st["allow_demo"] is True and st["sim_running"] is True
    t0 = time.time()
    assert req(base + "/api/sim/stop", {})[0] == 200 and time.time() - t0 < 3
    j = json.loads(req(base + "/api/demo_cases")[1])
    assert j["allowed"] and {c["key"] for c in j["cases"]} >= {"normal", "gone_llm", "hidden"}


def test_bad_case_400(base):
    assert req(base + "/api/sim/start", {"case": "nope"})[0] == 400


class FakeNode:
    def __init__(self):
        self.subs = {}

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb


def _serve(app):
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    srv = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="error"))
    th = threading.Thread(target=srv.run, daemon=True)
    th.start()
    for _ in range(100):
        if srv.started:
            break
        time.sleep(0.05)
    return srv, th, f"http://127.0.0.1:{port}"


@pytest.mark.parametrize("allow,code", [(False, 409), (True, 200)])
def test_demo_blocked_on_ros_unless_allowed(tmp_path, allow, code):
    pytest.importorskip("rclpy")
    app = create_app(store=JsonParamStore(tmp_path / "p.json"), pin="", source="ros", ros_node=FakeNode(),
                     allow_demo=allow)
    srv, th, url = _serve(app)
    try:
        assert req(url + "/api/sim/start", {"case": "normal", "speed": 300})[0] == code
        assert json.loads(req(url + "/api/demo_cases")[1])["allowed"] is allow
    finally:
        req(url + "/api/sim/stop", {})
        srv.should_exit = True
        th.join(5)


def test_orchestra_endpoints(base):
    """LLM 지휘 API 는 남김 (화면 탭은 2026-12-01 구조 화면으로 바뀜) · 화면 주소는 상대 경로 (web_ui /flow 에 붙여도 됨)."""
    st, html = req(base + "/")
    h = html.decode()
    assert 'href="static/style.css"' in h and 'src="static/orchestra.js"' not in h
    assert h.index("static/structure_data.js") < h.index("static/diagram.js") < h.index("static/app.js")
    for f in ("structure_data.js", "diagram.js"):
        assert req(base + "/static/" + f)[0] == 200
    assert req(base + "/static/orchestra.js")[0] == 404
    # plan-agents 에이전트 기록 다시 보기 (2026-12-01: 구조 화면 안 두 번째 보기)
    assert 'id="seg-agent"' in h and 'id="pane-agent"' in h and 'id="seg-struct"' in h
    assert h.index("static/app.js") < h.index("static/agent.js")
    assert req(base + "/static/agent.js")[0] == 200
    j = json.loads(req(base + "/api/orchestra")[1])
    assert "GRASP_FAILED" in j["harness"]["allowed"] and j["agent"]["tools"]
    st, b = req(base + "/api/orchestra/try", {"kind": "GRASP_FAILED", "case": "llm", "llm": "bad"})
    d = json.loads(b)
    assert st == 200 and d["step"] == "not_allowed" and d["action"] == "ask_human"
    assert req(base + "/api/orchestra/try", {"kind": "NOPE"})[0] == 400
    with urllib.request.urlopen(base + "/api/events?since=0", timeout=10) as f:
        for _ in range(20):
            line = f.readline().decode()
            if line.startswith("data:") and json.loads(line[5:]).get("type") == "decision":
                break
        else:
            pytest.fail("decision 소식 없음")
    assert req(base + "/api/agent/runs/..%2Fx")[0] == 404

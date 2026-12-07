import json
import shutil
import time

from pack_ui.feeds import FlowBus, SimOrderFeed, TunerRunner, clean
from pack_ui.flow_spec import EDGES, NODES, RESULT_JUMPS, check, inject_doc, spec
from pack_core.eval.constraints import defaults
from pack_core.store import JsonParamStore


def test_spec_is_consistent_and_json():
    assert check() == []
    s = json.loads(json.dumps(spec(), ensure_ascii=False))
    assert len(s["nodes"]) == len(NODES) and len(s["edges"]) == len(EDGES)
    assert all(n["io"]["in"] and n["io"]["fn"] and n["io"]["out"] for n in s["nodes"])


def test_inject_doc_idempotent(tmp_path):
    doc = tmp_path / "d.html"
    shutil.copy(__import__("pathlib").Path(__file__).parents[4] / "docs" / "설계" / "새구조_설계.html", doc)
    inject_doc(doc)
    a = doc.read_text(encoding="utf-8")
    inject_doc(doc)
    assert doc.read_text(encoding="utf-8") == a
    assert a.count('class="hit"') == len(NODES) and a.count("flow-io:start") == 1
    assert 'id="math"' not in a                        # 4장 수식 지움


def test_sim_feed_walks_flow_in_order():
    bus = FlowBus()
    feed = SimOrderFeed(bus, defaults(), items=2, faults=["none", "remove"], speed=50.0)
    feed.start()
    feed.join(60)
    assert not feed.running
    nodes = [e["node"] for e in bus.since(0) if e["type"] == "node"]
    assert nodes[:3] == ["order", "plan", "confirm"] and nodes[-1] == "done"
    for must in ("start", "rate", "wrist", "approach", "grasp", "place", "ev_gone"):
        assert must in nodes, must
    pairs = {(a, b) for a, b in zip(nodes, nodes[1:]) if a != b}
    known = {(a, b) for a, b, _ in EDGES}
    unknown = pairs - known
    # 흐름도에 선이 없는 이동은 '결과 반환' 뿐이어야 함
    assert unknown <= RESULT_JUMPS, unknown
    assert [r["reason"] for r in feed.results] == ["ok", "target_gone"]


def test_sim_feed_stops_quickly():
    bus = FlowBus()
    feed = SimOrderFeed(bus, defaults(), items=3, speed=0.2)
    feed.start()
    time.sleep(0.3)
    t = time.monotonic()
    feed.stop()
    assert not feed.running and time.monotonic() - t < 1.0
    assert bus.snapshot()["context"]["running"] is False


def test_tuner_runner_writes_store(tmp_path):
    store = JsonParamStore(tmp_path / "p.json")
    store.edit({"tune.closed_hz": {"value": 12.0, "locked": True}}, "시험")
    bus = FlowBus()
    run = TunerRunner(bus, store, episodes=24, batch=3, seed=1)
    run.start()
    run.join(300)
    evs = [e for e in bus.since(0) if e["type"] == "tune"]
    assert evs[0]["state"] == "start" and evs[-1]["state"] == "end"
    assert "closed_hz" in evs[0]["data"]["locked"]
    assert store.load()["tune.closed_hz"].value == 12.0          # 잠근 값은 그대로


def test_clean_nan():
    assert clean({"a": float("nan"), "b": [float("inf"), 1.0]}) == {"a": None, "b": [None, 1.0]}

from pack_ui.feeds import RealFlowMapper
from pack_ui.flow_spec import EDGES, NODES


def run(m, calls):
    out = []
    for fn, *a in calls:
        out += [n for n, _ in getattr(m, fn)(*a)]
    return out


def test_two_items_success_walks_known_nodes():
    m = RealFlowMapper()
    seq = run(m, [("on_order", "오레오 빼빼로 담아"), ("on_plan", "O1", "B003", 2), ("on_confirm", "yes")]
              + [("on_feedback", "oreo#1", 0, 2, s) for s in ("pre_grasp", "grasp", "lift", "pre_place", "place",
                                                              "retreat")]
              + [("on_feedback", "pepero#1", 1, 2, s) for s in ("pre_grasp", "grasp", "lift", "pre_place", "place",
                                                                "retreat")]
              + [("on_feedback", "pepero#1", 2, 2, "retreat"), ("on_status", 4)])
    ids = {n["id"] for n in NODES}
    assert set(seq) <= ids
    assert seq[:5] == ["order", "plan", "confirm", "next", "pick"] and seq[-1] == "done"
    assert seq.count("next") == 2 and seq.count("q_placed") == 2
    known = {(a, b) for a, b, _ in EDGES}
    moves = [(a, b) for a, b in zip(seq, seq[1:]) if a != b]
    # 선 없는 이동은 '내려가기 → 쥐기' 처럼 개루프라 중간 노드가 없는 곳만
    assert {x for x in moves if x not in known} <= {("approach", "grasp"), ("q_placed", "q_remain")} | known


def test_abort_goes_to_fail():
    m = RealFlowMapper()
    seq = run(m, [("on_feedback", "oreo#1", 0, 1, "grasp"), ("on_status", 6)])
    assert seq[-2:] == ["q_grasped", "fail_grasp"]


# ---------------------------------------------------------------- 구조 화면 (struct) 연동
import json  # noqa: E402
from types import SimpleNamespace  # noqa: E402

import pytest  # noqa: E402

from pack_ui import structure  # noqa: E402
from pack_ui.feeds import FlowBus, RosFlowFeed, handle_flow_json  # noqa: E402


def test_topics_make_struct():
    m = RealFlowMapper()
    s = m.struct_for_topic("/order", "오레오 담아")
    assert {"voice", "orchn"} <= set(s["impl"]) and s["text"]
    fb = m.struct_for_topic("/pack/_action/feedback", "grasp")
    assert {"motn", "cmot", "robot"} <= set(fb["impl"]) and "contact" in fb["sub"]["mot"]
    ids = structure.ids()
    for t in ("/stt/text", "/order", "/plan/preview", "/plan/confirm", "/pack/_action/feedback", "/perception/scene", "/alert"):
        s = m.struct_for_topic(t, "")
        assert set(s["impl"]) <= ids["impl"] and all(set(v) <= ids[k] for k, v in s["sub"].items())


def test_flow_json_struct_and_loop_passthrough():
    bus = FlowBus()
    handle_flow_json(bus, json.dumps({"struct": {"impl": ["motn"], "sub": {"mot": ["cmd"]}, "text": "speedl", "stage": "skill"},
                                      "loop": {"dt_ms": 20.4, "lat_ms": 12.0}}))
    handle_flow_json(bus, json.dumps({"node": "order", "data": {}}))     # 예전 모양도 그대로
    handle_flow_json(bus, "깨진 글")                                     # 무시
    kinds = [e["type"] for e in bus.since(0)]
    assert kinds == ["struct", "loop", "node", "log"]            # 예전 node 는 지나온 일(log)도 같이 (그대로)
    assert bus.snapshot()["struct"]["impl"] == ["motn"]


def test_ros_feed_order_topic_publishes_struct():
    pytest.importorskip("rclpy")

    class FakeNode:
        def __init__(self):
            self.subs = {}

        def create_subscription(self, typ, topic, cb, qos):
            self.subs[topic] = cb
    bus, node = FlowBus(), FakeNode()
    RosFlowFeed(bus).attach(node)
    node.subs["/order"](SimpleNamespace(data='{"items": []}'))
    node.subs["/perception/scene"](SimpleNamespace(data="{}"))
    st = [e for e in bus.since(0) if e["type"] == "struct"]
    assert [tuple(e["impl"][:2]) for e in st] == [("voice", "orchn"), ("obsn", "cams")]

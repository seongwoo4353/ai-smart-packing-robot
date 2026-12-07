"""구조 탭 흐름도 정의가 지휘 단계와 맞는지."""
from packing_looping.contracts import Stage
from packing_looping.ui.flow import FLOW


def test_flow_covers_every_stage():
    ids = {n["id"] for n in FLOW["nodes"]}
    assert ids == {s.value for s in Stage}


def test_flow_edges_point_to_known_nodes():
    ids = {n["id"] for n in FLOW["nodes"]}
    assert all(e["from"] in ids and e["to"] in ids for e in FLOW["edges"])
    assert FLOW["ladder_at"] in ids and len(FLOW["ladder"]) == 4


def test_flow_has_box_locate_edges():
    """상자 찾기 (docs/2026-12-03-상자찾기-설계.md): 빈 상자 확인 · 따라간 뒤 재계획 · 감시 알림."""
    from packing_looping.ui.flow import _E
    pairs = {(a, b) for a, b, _ in _E}
    assert {("WAIT_CONFIRM", "BOX_CHECK"), ("BOX_CHECK", "REOBSERVE"), ("EXECUTE", "BOX_CHECK"),
            ("REPLAN", "BOX_CHECK")} <= pairs

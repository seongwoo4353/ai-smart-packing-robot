import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import pytest  # noqa: E402

from agent.baseline import run_baseline  # noqa: E402
from agent.data_store import load_config  # noqa: E402
from run import make_session  # noqa: E402

SC = ROOT / "data" / "scenes"
EXPECTED_MIN_BOX = {"s1_four": "2", "s2_pepero_jelly": "1", "s3_oreo_jelly2": "2",
                    "s4_pepero2_jelly2": "1"}     # s5_too_many(어느 상자에도 다 안 들어감) → test_overflow_multi_box


def sess(tmp_path, scene, faults=None, same_attributes=False):
    """기본은 '같은 속성끼리' 끔 (폐루프 · 고장 시험용, 빠르게). 그 규칙 시험은 same_attributes=True."""
    cfg = load_config()
    cfg["rules"]["same_attributes"] = same_attributes
    return make_session(cfg, SC / f"{scene}.json", faults, False, tmp_path)


@pytest.mark.parametrize("scene,box", EXPECTED_MIN_BOX.items())
def test_baseline_min_box(tmp_path, scene, box):
    s = sess(tmp_path, scene)
    out = run_baseline(s)
    assert out["box_id"] == box
    assert out["success"] == (box is not None)
    assert s.engine.ground_truth_min_box(s.items) == box


def test_yolo_class_spelling_mapped(tmp_path):
    s = sess(tmp_path, "s1_four")
    ids = [it["product_id"] for it in s.observe_table()["items"]]
    assert "pepero_almond" in ids            # 장면은 인지 철자 peppero_almond


def test_commit_requires_smaller_boxes_tried(tmp_path):
    s = sess(tmp_path, "s2_pepero_jelly")
    s.observe_table()
    r = s.try_pack("2-1")
    c = s.commit_plan(r["plan_id"], "큰 상자 먼저")
    assert not c["ok"] and "더 작은 상자" in c["error"]
    s.try_pack("1")
    s.try_pack("2")
    c = s.commit_plan(r["plan_id"], "")
    assert not c["ok"] and "다 들어가는 계획" in c["error"]


def test_cannot_skip_verify(tmp_path):
    s = sess(tmp_path, "s2_pepero_jelly")
    s.observe_table()
    s.commit_plan(s.try_pack("1")["plan_id"], "")
    e = s.execute_next_step()
    assert not e["ok"] and "optimize_route" in e["error"]        # 마지막 계산(이동 경로) 없이 실행 못 함
    assert s.optimize_route()["ok"]
    assert s.execute_next_step()["ok"]
    assert not s.execute_next_step()["ok"]


@pytest.mark.parametrize("fault,status", [("1:drop", "missing"), ("1:offset:0:-25", "offset"),
                                          ("1:rotate", "collision")])
def test_fault_detected_and_recovered(tmp_path, fault, status):
    s = sess(tmp_path, "s1_four", [fault])
    s.observe_table()
    s.try_pack("1")
    s.commit_plan(s.try_pack("2")["plan_id"], "")
    s.optimize_route()
    s.execute_next_step()
    assert s.verify_step()["status"] in (status, "rotated")
    s.retry_step()
    assert s.verify_step()["status"] == "ok"


def test_retry_limit_then_accept(tmp_path):
    s = sess(tmp_path, "s4_pepero2_jelly2", ["1:offset:15:12:always"])
    out = run_baseline(s)
    assert out["success"]
    assert s.state[0] == "accepted"
    assert sum(e["kind"] == "retry" for e in s.events) == s.max_retry


def test_shifted_support_triggers_replan(tmp_path):
    """오레오가 14mm 밀려 인정되면, 그 위에 올릴 빼빼로 지지율이 모자람 → 막힘으로 잡고 부분 재계획.
    이동 경로 최적화 뒤 순서: 오레오(1) → 젤리(2) → 몽쉘(3) → 빼빼로(4, 오레오 위)."""
    s = sess(tmp_path, "s1_four", ["1:offset:0:14:always"])
    out = run_baseline(s, optimize_motion=False)      # 오레오 위에 빼빼로를 올리는 기본 배치에서 시험
    assert [p.item.product_id for p in s.steps][0] == "OREO_original"
    acc = [e for e in s.events if e["kind"] == "accept"]
    assert acc and 4 in acc[0]["blocked"]
    assert any(e["kind"] == "replan" and e["ok"] for e in s.events)
    assert out["success"]
    assert not any(e["kind"] == "verify" and e["status"] == "collision" for e in s.events)


def test_unrecoverable_offset_aborts(tmp_path):
    """몽쉘이 30mm 밀려 남은 물건이 안 들어가면 재계획 실패 → abort (다른 물건 위에 억지로 놓지 않음)."""
    s = sess(tmp_path, "s1_four", ["1:offset:0:30:always"])
    out = run_baseline(s, optimize_motion=False)
    assert not out["success"]
    assert any(e["kind"] == "abort" for e in s.events)


@pytest.mark.parametrize("scene", ["s1_four", "s2_pepero_jelly", "s3_oreo_jelly2", "s4_pepero2_jelly2"])
def test_optimize_motion_not_worse_and_valid(tmp_path, scene):
    """움직임 최소 계획: 기본 계획보다 느리지 않고, 같은 상자에 다 들어가며, 확정 · 실행까지 된다."""
    s = sess(tmp_path, scene)
    s.observe_table()
    box = next(b.box_id for b in s.store.boxes if s.try_pack(b.box_id).get("complete"))
    m = s.optimize_motion(box, top_k=3)
    assert m["ok"] and m["candidates"] >= 1
    secs = [r["est_seconds"] for r in m["ranked"]]
    assert secs == sorted(secs)
    assert secs[0] <= m["default_plan_est_seconds"] + 1e-6
    c = s.commit_plan(m["ranked"][0]["plan_id"], "")
    assert c["ok"] and c["motion_optimized"]


def test_optimize_motion_respects_min_box(tmp_path):
    """움직임이 작아도 더 큰 상자로는 확정 못 함 (가장 작은 상자 규칙이 먼저)."""
    s = sess(tmp_path, "s2_pepero_jelly")
    s.observe_table()
    for b in s.store.boxes:
        s.try_pack(b.box_id)
    m = s.optimize_motion("2-1", top_k=1)
    assert not s.commit_plan(m["ranked"][0]["plan_id"], "")["ok"]


def test_tipping_costs_more_than_upright():
    """세우기 1회는 비용이 더 든다 (멈춤턱 왕복 + tip_s)."""
    from agent.data_store import DataStore
    from agent.motion_cost import MotionModel
    from agent.packing_engine import make_items, PackingEngine
    cfg = load_config()
    st = DataStore(cfg)
    en = PackingEngine(st, cfg)
    items = make_items([{"product_id": "pepero_almond"}], st, True)
    r, _ = en.try_pack(items, "1")
    p = r.placements[0]
    from dataclasses import replace
    tipped = replace(p, axes=(0, 2, 1))
    mm = MotionModel(cfg, 90)
    picks = {"pepero_almond#1": {"xy": [400, 150], "yaw_deg": 0.0, "height_mm": 20}}
    ct, cu = mm.cost([tipped], picks), mm.cost([p], picks)
    assert ct.n_tip == 1 and cu.n_tip == 0
    assert ct.seconds > cu.seconds          # 세우기 시간(tip_s)이 손목 회전을 아끼는 것보다 큼


# ---------------------------------------------------------------- 포장 조건
def _pl(pid, pos, size, temp="room", w=50.0, val=False, n=1):
    from core.bin_packing import Item, Placement
    it = Item(f"{pid}#{n}", pid, tuple(size), weight_g=w, temperature=temp, is_valuable=val)
    return Placement(it, tuple(pos), tuple(size), (0, 1, 2), 1, 1, size[1], 10.0)


def test_rule_checks_unit():
    from agent.rules import check_rules
    R = {"same_temperature": True, "cold_bottom": True, "heavy_bottom": True, "valuable_top": True}
    floor_cold = _pl("ice", (0, 0, 0), (100, 80, 50), "cold", 300)
    warm_on_cold = _pl("snack", (0, 0, 50), (100, 80, 20), "room", 50)
    assert check_rules([floor_cold, warm_on_cold], R) == []
    cold_on_warm = _pl("ice", (0, 0, 20), (100, 80, 50), "cold", 300)
    v = check_rules([_pl("snack", (0, 0, 0), (100, 80, 20)), cold_on_warm], R)
    assert any("차가운 것 아래" in x for x in v) and any("무거운 것 아래" in x for x in v)
    # 귀중품: 위에 물건 / 먼저 놓음
    gem = _pl("gem", (0, 0, 0), (60, 60, 30), val=True, w=60)
    assert any("위에" in x for x in check_rules([gem, _pl("snack", (0, 0, 30), (60, 60, 10), w=10)], R))
    assert any("먼저 놓음" in x for x in check_rules([gem, _pl("snack", (100, 0, 0), (60, 60, 10))], R))
    # 같은 온도끼리: 상온 물건이 두 차가운 물건 사이
    a = _pl("ice", (0, 0, 0), (50, 50, 50), "cold", 100, n=1)
    b = _pl("ice", (120, 0, 0), (50, 50, 50), "cold", 100, n=2)
    mid = _pl("snack", (60, 0, 0), (50, 50, 20))
    assert any("같은 온도끼리" in x for x in check_rules([a, b, mid], R))


RULE_EXPECT = {"s6_cold_mix": ("1", "2"), "s8_two_valuables": ("1", "1"), "s10_all_rules": ("2", "2-1"),
               "s7_valuable": ("2", "2"), "s9_cold_vs_heavy": ("2", "2")}     # 같은 속성끼리 끈 상태


@pytest.mark.parametrize("scene,boxes", RULE_EXPECT.items())
def test_rules_change_min_box_and_plan_obeys(tmp_path, scene, boxes):
    s = sess(tmp_path, scene)
    out = run_baseline(s)
    assert out["success"] and out["box_id"] == boxes[1]
    assert s.engine.violations(s.steps) == []                 # 계획
    assert s.engine.violations(s._done_actuals()) == []       # 실제 놓인 자리 (폐루프)
    s.engine.rules = {}
    assert s.engine.ground_truth_min_box(s.items) == boxes[0]


def test_commit_refuses_rule_violating_plan(tmp_path):
    s = sess(tmp_path, "s8_two_valuables")
    s.observe_table()
    s.engine.rules = {}
    r = s.try_pack("1")                                       # 조건 없이 1호에 들어가는 계획
    s.engine.rules = dict(load_config()["rules"])
    assert r["complete"]
    c = s.commit_plan(r["plan_id"], "")
    assert not c["ok"] and c["rule_violations"]


# ---------------------------------------------------------------- 형태 (원통 · 육각기둥)
@pytest.mark.parametrize("scene,box", [("s11_cylinders", "2"), ("s12_hex", "2"), ("s13_mixed_shapes", "2")])   # 같은 속성끼리 끔
def test_shapes_upright_not_tipped(tmp_path, scene, box):
    s = sess(tmp_path, scene)
    out = run_baseline(s)
    assert out["success"] and out["box_id"] == box
    for p in s.steps:
        if p.item.shape != "box":
            assert p.item.upright_prism and not p.tipped and p.size_mm[2] == p.item.dims_mm[2]
    assert s.engine.violations(s._done_actuals()) == []


def test_rules_never_make_box_smaller(tmp_path):
    """조건을 더하면 상자가 같거나 커져야 한다 (작아지면 탐색 버그)."""
    for f in [SC / f"{n}.json" for n in ("s2_pepero_jelly", "s6_cold_mix", "s9_cold_vs_heavy", "s14_blocks_temp",
                                         "s16_blocks_four", "s20_fill_exact", "s22_fill_layers")]:
        s = make_session(load_config(), f, None, False, tmp_path)
        s.observe_table()
        with_r = s.engine.ground_truth_min_box(s.items)
        s.engine.rules = {}
        no_r = s.engine.ground_truth_min_box(s.items)
        if with_r and no_r:
            assert s.store.box(no_r).volume <= s.store.box(with_r).volume, f
        if no_r is None:
            assert with_r is None, f


# ---------------------------------------------------------------- 선호: 아래 부분 꽉 참
def test_floor_fill_metric():
    from agent.rules import floor_fill
    a = _pl("a", (0, 0, 0), (100, 50, 20))
    b = _pl("b", (0, 0, 20), (100, 50, 20))          # 위층은 세지 않음
    assert abs(floor_fill([a, b], (200, 100, 100)) - 0.25) < 1e-9


def test_floor_weight_can_change_ranking(tmp_path):
    """가중치를 크게 주면 움직임이 조금 늘어도 바닥이 더 찬 계획이 1등 (s4: 47% → 51%)."""
    cfg = load_config()
    cfg["preferences"]["floor_fill_weight_s"] = 0.0
    s = make_session(cfg, SC / "s4_pepero2_jelly2.json", None, False, tmp_path)
    s.observe_table()
    s.try_pack("1")
    low = s.optimize_motion("1", top_k=1)["ranked"][0]
    s.engine.prefs["floor_fill_weight_s"] = 1000.0
    high = s.optimize_motion("1", top_k=1)["ranked"][0]
    assert high["floor_fill"] > low["floor_fill"]
    assert high["est_seconds"] >= low["est_seconds"]



# ---------------------------------------------------------------- 같은 속성끼리 + 같은 크기 블록 + 빈틈없이 채우기
def test_attr_key_bands():
    from agent.rules import attr_key
    assert attr_key(_pl("a", (0, 0, 0), (10, 10, 10), "cold", 50)) == "cold/가벼움"
    assert attr_key(_pl("a", (0, 0, 0), (10, 10, 10), "room", 150)) == "room/보통"
    assert attr_key(_pl("a", (0, 0, 0), (10, 10, 10), "room", 300, val=True)) == "room/무거움/귀중품"


BLOCK_EXPECT = {   # 모든 조건 + 같은 속성끼리 켬
    "s14_blocks_temp": "1", "s15_blocks_weight": "1", "s16_blocks_four": "1", "s18_blocks_hot": "1",
    "s20_fill_exact": "1", "s22_fill_layers": "1", "s24_fill_std_blocks": "1", "s23_fill_conflict": "1",
}


@pytest.mark.parametrize("scene,box", BLOCK_EXPECT.items())
def test_blocks_and_fill(tmp_path, scene, box):
    s = sess(tmp_path, scene, same_attributes=True)
    out = run_baseline(s)
    assert out["success"] and out["box_id"] == box
    assert s.engine.violations(s._done_actuals()) == []


def test_fill_exact_is_tight(tmp_path):
    """딱맞음 블록 8개 = 1호 꽉 참 (부피 64%), 폭을 1mm 늘리면 1호에 안 들어감."""
    from agent.packing_engine import core_box, make_items
    s = sess(tmp_path, "s20_fill_exact", same_attributes=True)
    run_baseline(s)
    util = sum(p.item.volume for p in s.steps) / core_box(s.store.box("1")).volume
    assert s.box_id == "1" and util > 0.63
    s.engine.rules = {}
    s.store.ontology["wider"] = {**s.store.ontology["fit_warm_light"], "size": [96, 70, 41]}
    its = make_items([{"product_id": "wider"}] * 8, s.store, True)
    assert not s.engine.enumerate_plans(its, "1", max_perms=1, rules_only=True)


def test_fill_layers_cold_heavy_below(tmp_path):
    s = sess(tmp_path, "s22_fill_layers", same_attributes=True)
    run_baseline(s)
    for p in s.steps:
        assert (p.pos_mm[2] < 1) == p.item.is_cold          # 냉장 무거움 = 아래층, 상온 가벼움 = 위층



# ---------------------------------------------------------------- 마지막 단계: 가장 빠른 이동 경로
@pytest.mark.parametrize("scene", ["s1_four", "s7_valuable", "s8_two_valuables", "s22_fill_layers", "s13_mixed_shapes"])
def test_route_faster_and_feasible(tmp_path, scene):
    s = sess(tmp_path, scene)
    run_baseline(s)
    r = s.route
    assert r and r["after_s"] <= r["before_s"] + 1e-6
    assert sorted(r["old_order"]) == sorted(r["new_order"])       # 같은 물건 · 같은 자리, 순서만
    placed = []
    for p in s.steps:                                             # 그 순서로 놓을 때 매번 놓을 수 있어야 함
        assert s.engine.can_place(p, s.box_id, placed) is not None
        placed.append(p)
    assert s.engine.violations(s.steps) == []                     # 귀중품 마지막 등 조건 유지


def test_route_is_optimal_small(tmp_path):
    """물건이 적으면 모든 순서를 직접 세어 본 최소와 같아야 함."""
    from itertools import permutations
    s = sess(tmp_path, "s7_valuable")
    run_baseline(s)
    model = s._motion_model(s.box_id)
    best = None
    for perm in permutations(s.steps):
        placed, ok = [], True
        for p in perm:
            if s.engine.can_place(p, s.box_id, placed) is None:
                ok = False
                break
            placed.append(p)
        if ok and not s.engine.violations(list(perm)):
            c = model.cost(list(perm), s.picks).seconds
            best = c if best is None else min(best, c)
    assert abs(model.cost(s.steps, s.picks).seconds - best) < 0.05


# ---------------------------------------------------------------- 가장 큰 상자에도 안 들어감 → 최대한 넣고 다시 판단
def test_pack_most_guard(tmp_path):
    s = sess(tmp_path, "s5_too_many")
    s.observe_table()
    assert not s.pack_most()["ok"]                                # 상자를 다 시도하기 전에는 못 씀
    s2 = sess(tmp_path, "s2_pepero_jelly")
    s2.observe_table()
    for b in s2.store.boxes:
        s2.try_pack(b.box_id)
    assert not s2.pack_most()["ok"]                               # 다 들어가는 상자가 있으면 못 씀


def test_overflow_multi_box(tmp_path):
    s = sess(tmp_path, "s5_too_many")
    out = run_baseline(s)
    rep = s.report()
    assert out["success"] and s.finished and len(rep["rounds"]) == 2
    assert rep["rounds"][0]["box_id"] == s.store.boxes[-1].box_id  # 첫 상자 = 가장 큰 상자에 최대한
    packed = [x["instance_id"] for r in rep["rounds"] for x in r["steps"]]
    assert sorted(packed) == sorted(f"{p}#{k}" for p in ("pie", "OREO_original", "pepero_almond") for k in (1, 2))
    assert all(r["rule_violations_actual"] == [] for r in rep["rounds"])
    assert any(e["kind"] == "start_next_box" for e in s.events)


def test_overflow_blocks_fills_largest_box(tmp_path):
    """블록 20개: 2-1호에 18개(최대)를 넣고, 남은 2개는 다시 판단해 가장 작은 1호."""
    s = sess(tmp_path, "s25_overflow_blocks", same_attributes=True)
    out = run_baseline(s)
    rep = s.report()
    assert out["success"] and rep["boxes"] == ["2-1", "1"]
    assert len(rep["rounds"][0]["steps"]) == 18

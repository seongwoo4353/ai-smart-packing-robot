"""S3 속성 중력 배치 시험: 규칙(무거운 것 아래 · 온도 x · 귀중품 맨 위) · 같은 입력 같은 답 · 최소 상자 · 허용치 · 스킬."""
import math

from packing_looping.planning.bin_packing import Box, GripperSpec, Item, PackingConfig
from packing_looping.planning.ems_packing import select_box_ems
from packing_looping.planning.gravity import (GravityConfig, boxes_from_range, gravity_order, gravity_pack,
                                        select_box_gravity, temp_target)
from packing_looping.planning.plan import Plan, make_plan, should_switch

GRIP = GripperSpec()
CFG = PackingConfig()
# 시험용 상자 (우체국 상자 비슷한 크기, 실측 아님)
BOXES = [Box("S", (220.0, 190.0, 90.0)), Box("M", (270.0, 180.0, 150.0)), Box("L", (340.0, 250.0, 210.0))]


def item(iid, dims, w, temp="room", valuable=False, fragility=0.0):
    return Item(iid, iid.split("#")[0], dims, weight_g=w, temperature=temp, is_valuable=valuable, fragility=fragility)


ORDER = [
    item("MILK#1", (70.0, 70.0, 95.0), 1000, "cold"),
    item("ICE#1", (90.0, 60.0, 40.0), 400, "frozen"),
    item("OREO#1", (66.0, 52.0, 50.0), 150),
    item("POCKY#1", (150.0, 70.0, 22.0), 80),
    item("RING#1", (50.0, 50.0, 30.0), 50, valuable=True),
]


def by_id(r):
    return {p.item.instance_id: p for p in r.placements}


def test_order_heavy_first_valuable_last():
    o = [i.instance_id for i in gravity_order(ORDER, CFG)]
    assert o[0] == "MILK#1" and o[-1] == "RING#1"


def test_rules_heavy_low_temperature_by_x_valuable_on_top():
    r = gravity_pack(ORDER, BOXES[-1], GRIP, CFG)
    assert r.complete
    p = by_id(r)
    assert p["MILK#1"].pos_mm[2] == 0.0                                  # 가장 무거운 것 바닥
    ring = p["RING#1"]
    for q in r.placements:                                               # 귀중품 위에는 아무것도 없음
        if q is ring:
            continue
        over = (min(ring.hi(0), q.hi(0)) > max(ring.pos_mm[0], q.pos_mm[0]) and
                min(ring.hi(1), q.hi(1)) > max(ring.pos_mm[1], q.pos_mm[1]))
        assert not (over and q.pos_mm[2] >= ring.top - 0.5)
    cx = lambda k: p[k].pos_mm[0] + p[k].size_mm[0] / 2                  # noqa: E731
    assert cx("ICE#1") < cx("OREO#1") or cx("MILK#1") < cx("OREO#1")    # 차가운 쪽이 원점 x 쪽
    assert temp_target(ORDER[1]) < temp_target(ORDER[0]) < temp_target(ORDER[2])


def test_same_input_same_answer():
    a = gravity_pack(ORDER, BOXES[-1], GRIP, CFG)
    b = gravity_pack(list(reversed(ORDER)), BOXES[-1], GRIP, CFG)
    assert [(p.item.instance_id, p.pos_mm, p.axes) for p in a.placements] == \
           [(p.item.instance_id, p.pos_mm, p.axes) for p in b.placements]


def test_gathers_toward_origin():
    r = gravity_pack(ORDER[2:4], BOXES[-1], GRIP, CFG)
    for p in r.placements:
        assert p.pos_mm[2] == 0.0
    assert min(p.pos_mm[0] for p in r.placements) == 0.0 and min(p.pos_mm[1] for p in r.placements) == 0.0


def test_picks_smallest_box_not_bigger_than_fastpack():
    small = ORDER[2:]                                  # 과자 · 반지: 작은 상자에 들어감
    g = select_box_gravity(small, BOXES, GRIP, CFG)
    f, _ = select_box_ems(small, BOXES, GRIP, CFG)
    assert g is not None and g.complete
    assert g.box.volume <= f.box.volume
    assert g.box.box_id == "S"
    assert any("b*" in t for t in g.trace)


def test_too_much_for_any_box_returns_none_or_fastpack():
    many = [item(f"BIG#{k}", (200.0, 150.0, 100.0), 500) for k in range(6)]
    assert select_box_gravity(many, BOXES, GRIP, CFG) is None


def test_boxes_from_range():
    bs = boxes_from_range((200, 150, 80), (400, 300, 240), 40)
    assert bs[0].inner_mm == (200.0, 150.0, 80.0) and bs[-1].inner_mm == (400.0, 300.0, 240.0)
    assert all(a.volume < b.volume for a, b in zip(bs, bs[1:]))


def test_replan_keeps_fixed_items():
    full = gravity_pack(ORDER, BOXES[-1], GRIP, CFG)
    fixed = [p for p in full.placements if p.item.instance_id in ("MILK#1", "ICE#1")]
    rest = [i for i in ORDER if i.instance_id not in ("MILK#1", "ICE#1")]
    r = gravity_pack(rest, BOXES[-1], GRIP, CFG, fixed=fixed)
    assert r.complete and r.placements[:2] == fixed and r.order == [p.item.instance_id for p in r.placements[2:]]


def test_plan_tolerances_and_skills():
    r = select_box_gravity(ORDER, BOXES, GRIP, CFG)
    plan = make_plan(r, 1, (400.0, 100.0, 35.0), GRIP, tracks={"OREO#1": "T3"})
    assert isinstance(plan, Plan) and plan.version == 1
    for k, t in plan.tolerances.items():
        assert 0 < t.xy_mm <= 15.0 and 0 < t.yaw_rad < math.pi / 4
    assert plan.tolerances["RING#1"].xy_mm <= 15.0 * 0.7 + 1e-9               # 귀중품은 좁게
    kinds = [(s.kind, s.item) for s in plan.skills]
    assert kinds[0] == ("pick", plan.order[0]) and kinds[1] == ("place", plan.order[0])
    first_pick = next(s for s in plan.skills if s.item == "OREO#1" and s.kind == "pick")
    assert first_pick.data["track"] == "T3"
    pushes = [s for s in plan.skills if s.kind == "push"]
    assert pushes, "원점 쪽 벽에 붙는 물건은 띄워 놓고 밀어야 함"
    p0 = plan.placements[plan.order[0]]
    x, y, z = plan.slot_center(plan.order[0])
    assert x == 400.0 + p0.pos_mm[0] + p0.size_mm[0] / 2 and z == 35.0


def test_version_hysteresis():
    r = select_box_gravity(ORDER, BOXES, GRIP, CFG)
    a = make_plan(r, 1, (0, 0, 0), GRIP)
    b = make_plan(r, 2, (0, 0, 0), GRIP)
    assert not should_switch(a, b, blocked=False)
    assert should_switch(a, b, blocked=True)
    b.cost = a.cost * 0.5
    assert should_switch(a, b, blocked=False)
    assert should_switch(None, a, blocked=False)


def test_default_pack_uses_existing_ems():
    from packing_looping.planning.plan import DEFAULT_METHOD, pack
    assert DEFAULT_METHOD == "ems"
    r = pack(ORDER, BOXES, GRIP, CFG)
    f, _ = select_box_ems(ORDER, BOXES, GRIP, CFG)
    assert r.method == "ems" and r.box.box_id == f.box.box_id
    assert [p.pos_mm for p in r.placements] == [p.pos_mm for p in f.placements]
    g = pack(ORDER, BOXES, GRIP, CFG, method="gravity")
    assert g.method == "gravity"
    fixed = r.placements[:2]
    rest = [i for i in ORDER if i.instance_id not in {p.item.instance_id for p in fixed}]
    rr = pack(rest, BOXES, GRIP, CFG, fixed=fixed, box=r.box)
    assert rr is not None and rr.placements[:2] == fixed and len(rr.order) == len(rest)

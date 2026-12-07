"""2026-11-27 계획 변경 시험.

  [5단계] 목적: 가장 낮은 칸(바닥)을 빈칸 없이 많이 덮기 → 같으면 배치 · 동작 이동 시간이 짧은 것
  가로 · 세로 · 높이 면을 모두 바닥 면 후보로 (6방향)
  간격 6mm · 높이 여유 6mm · 손가락 여유 10mm 제약 삭제 (DB 상자 안쪽 실측값 그대로)
  손가락이 못 들어가는 자리 → 손가락이 들어가는 자리에 내려놓고 도구(판 · 자)로 밀어 넣기
  가장 큰 상자에도 다 안 들어가면 → 그 상자 하나에 들어가는 만큼 적재 + 남은 물건 알림
"""
from dataclasses import replace

import pytest

from packing_planner.bin_packing import (Box, GripperSpec, Item, PackingConfig, Placement, floor_uncovered_ratio,
                                         item_motion_s, orientations, plan_cost)
from packing_planner.exact_packing import exact_pack
from packing_planner.grasp import SceneObj
from packing_planner.motion_tasks import check_tasks, tasks_from_plan
from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
from packing_planner.planner import PlannerConfig, create_plan, plan_in_boxes
from packing_planner.sim_scene import inventory_to_scene
from packing_planner.tool_push import assign_tool_push, finger_sides, needs_tool_push, plan_tool_push
from packing_planner.transforms import BoxPose, yaw_from_quat

PRODUCTS = load_product_seed(*seed_paths())
BOXES = load_box_seed(seed_paths()[0])
GRIP, PCFG = GripperSpec(), PackingConfig()
CFG = PlannerConfig(box_pose=BoxPose(0.30, -0.25, 0.0, 0.0))
KO = {"P001": "빼빼로", "P002": "오레오", "P003": "마이쮸", "P004": "몽쉘"}


def scene(inv):
    objs, _ = inventory_to_scene({KO[k]: v for k, v in inv.items()}, PRODUCTS)
    return [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, yaw_from_quat(o.quat),
                     (0.0, 0.0, 0.0), o.quat, "PR-T") for o in objs]


def plan(inv, cfg=CFG):
    return plan_in_boxes(dict(inv), scene(inv), PRODUCTS, BOXES, cfg)


def pl(item, pos, size, gb=1, clr=50.0):
    return Placement(item, pos, size, (0, 1, 2), gb, gb, size[gb], clr)


# ------------------------------------------------------------------ 설정
def test_defaults_no_gap_no_finger_clearance_all_faces():
    assert PCFG.tolerance_mm == 0.0 and PCFG.height_margin_mm == 0.0
    assert GRIP.finger_clearance_mm == 0.0 and GRIP.finger_need_mm == 10.0
    assert CFG.tipping.all_faces is False                            # 세움은 더 작은 상자에 들어갈 때만 (2026-11-28)
    assert PCFG.w_floor == 1.0 and PCFG.w_motion_s < 0.01            # 바닥 덮기가 먼저, 시간은 작게


def test_all_faces_gives_six_orientations():
    it = Item("a", "x", (150, 70, 40), allow_tipping=True)
    assert len(orientations(it, replace(PCFG, allow_tipping=True))) == 6
    assert len(orientations(it, PCFG)) == 2


# ------------------------------------------------------------------ [5단계] 목적
def test_floor_uncovered_counts_only_bottom_layer():
    box = Box("B", (200, 100, 100))
    a, b = Item("a", "x", (100, 100, 20)), Item("b", "x", (100, 100, 20))
    on_floor = [pl(a, (0, 0, 0), (100, 100, 20)), pl(b, (100, 0, 0), (100, 100, 20))]
    stacked = [pl(a, (0, 0, 0), (100, 100, 20)), pl(b, (0, 0, 20), (100, 100, 20))]
    assert floor_uncovered_ratio(box, on_floor) == pytest.approx(0.0)
    assert floor_uncovered_ratio(box, stacked) == pytest.approx(0.5)
    assert plan_cost(box, on_floor, PCFG) < plan_cost(box, stacked, PCFG)


def test_motion_time_prefers_spot_near_pick():
    near = Item("a", "x", (50, 50, 20), pick_xy_mm=(-100.0, 25.0))
    p_near = pl(near, (0, 0, 0), (50, 50, 20))
    p_far = pl(near, (300, 0, 0), (50, 50, 20))
    assert item_motion_s(p_near, PCFG) < item_motion_s(p_far, PCFG)
    tight = replace(p_near, clearance_mm=0.0)
    assert item_motion_s(tight, PCFG) == pytest.approx(item_motion_s(p_near, PCFG) + PCFG.tool_push_s)


def test_bnb_covers_floor_before_stacking():
    """같은 물건 2개, 바닥에 둘 다 들어가는 상자: 쌓지 않고 바닥에 나란히."""
    box = Box("B", (240, 80, 100))
    items = [Item(f"I{k}", "x", (100, 60, 20), pick_xy_mm=(-50.0, 40.0)) for k in range(2)]
    ex = exact_pack(items, box, GRIP, PCFG)
    assert ex is not None and all(p.pos_mm[2] == 0 for p in ex.placements)
    assert ex.floor_uncovered == pytest.approx(1 - 2 * 100 * 60 / (240 * 80))


def test_bnb_tie_broken_by_motion_time():
    """바닥 덮음이 같으면 집는 자리에 가까운 쪽에 놓는다 (상자 왼쪽 밖에서 집음)."""
    box = Box("B", (300, 100, 100))
    it = Item("I", "x", (100, 60, 20), pick_xy_mm=(-200.0, 50.0))
    ex = exact_pack([it], box, GRIP, PCFG)
    assert ex.placements[0].pos_mm[0] < 50


# ------------------------------------------------------------------ 도구로 밀어 넣기
def test_needs_tool_push_when_against_wall():
    box = Box("B", (200, 100, 100))
    it = Item("I", "x", (100, 60, 30))
    tight = pl(it, (0, 0, 0), (100, 60, 30), gb=1)                    # y 쪽 벽에 붙음 → 손가락 자리 0
    assert finger_sides(tight.pos_mm, tight.size_mm, 1, box, [], GRIP)[0] == 0
    assert needs_tool_push(tight, box, [], GRIP)
    tp = plan_tool_push(tight, box, [], GRIP, PCFG)
    assert tp is not None and tp.axis == 1 and tp.sign == -1 and tp.dist_mm == pytest.approx(GRIP.finger_need_mm)
    assert tp.release_pos_mm[1] == pytest.approx(10.0)                # 10mm 띄워 놓고 −y 로 10mm 민다
    roomy = pl(it, (50, 20, 0), (100, 60, 30), gb=1)
    assert not needs_tool_push(roomy, box, [], GRIP)


def test_tool_push_impossible_when_boxed_in():
    """사방이 막혀 손가락도 도구 길도 없으면 오류."""
    box = Box("B", (100, 60, 100))
    it = Item("I", "x", (100, 60, 30))
    errs = assign_tool_push([pl(it, (0, 0, 0), (100, 60, 30), gb=1)], box, GRIP, PCFG)[1]
    assert errs and "도구" in errs[0]


def test_tool_push_goes_into_goal_and_control_steps():
    """계획 결과에 도구 밀기가 있으면 /pack 작업(tasks)에 내려놓을 자리 · 축 · 거리가 실리고 약속 검사를 통과한다."""
    from pack_control_sim.tcp_motion import plan_all
    res = plan({"P002": 2, "P003": 3})
    assert res.success
    tasks = tasks_from_plan(res, CFG.box_pose)
    assert check_tasks(tasks, res.box.inner_mm, CFG.gripper) == []
    for it, t in zip(res.items, tasks):
        if it.tool_push is None:
            assert t.place_method in ("", "push_down")
            continue
        assert t.place_method == "tool_push" and t.push_axis_in_box in ("x", "y") and t.push_distance_mm > 0
    # 도구 밀기 작업이 하나라도 있으면 제어 경유점에 도구 집기 · 밀기 · 반납이 들어간다
    fake = replace(tasks[0], place_method="tool_push",
                   release_center_box_mm=(tasks[0].place_center_box_mm[0], tasks[0].place_center_box_mm[1] + 10.0,
                                          tasks[0].place_center_box_mm[2]),
                   push_axis_in_box="y", push_dir=-1, push_distance_mm=10.0)
    assert check_tasks([fake], res.box.inner_mm, CFG.gripper) == []
    bp = (CFG.box_pose.x, CFG.box_pose.y, CFG.box_pose.z, CFG.box_pose.yaw)
    names = [s.name for s in plan_all([fake], bp, res.box.inner_mm)[0].steps]
    for n in ("place", "tool_grasp", "push_start", "push_end", "tool_return"):
        assert n in names
    assert names.index("place") < names.index("tool_grasp") < names.index("push_end") < names.index("tool_return")


def test_check_tasks_catches_bad_tool_push():
    res = plan({"P001": 1, "P003": 1})
    t = tasks_from_plan(res, CFG.box_pose)[0]
    bad = replace(t, place_method="tool_push", release_center_box_mm=t.place_center_box_mm,
                  push_axis_in_box="y", push_dir=1, push_distance_mm=10.0)
    assert any("최종 자리" in e for e in check_tasks([bad], res.box.inner_mm, CFG.gripper))


def test_plans_are_executable_without_finger_clearance():
    """바짝 붙여도 모든 물건은 손가락 자리가 있거나 도구 밀기 자리가 정해져 있다."""
    for inv in ({"P001": 1, "P003": 1}, {"P001": 2, "P003": 2}, {"P001": 1, "P002": 1, "P003": 1},
                {"P002": 2, "P003": 3}):
        res = plan(inv)
        assert res.success, (inv, res.message)
        placed = []
        for it in res.items:
            p = it.placement
            if needs_tool_push(p, res.box, placed, GRIP):
                assert it.tool_push is not None, (inv, it.instance_id)
            placed.append(p)


# ------------------------------------------------------------------ 간격 0 · 상자 결과
def test_zero_gap_allows_wall_contact():
    box = Box("B", (100, 60, 50))
    it = Item("I", "x", (100, 60, 50))
    ex = exact_pack([it], box, GRIP, replace(PCFG, allow_tipping=False))
    assert ex is not None and ex.placements[0].pos_mm == (0.0, 0.0, 0.0)   # 상자에 딱 맞음 (간격 · 높이 여유 0)


@pytest.mark.parametrize("inv,box", [
    ({"P001": 1, "P002": 1, "P003": 1}, "B002"),     # 오레오 222 > 1호 211 → 2호
    ({"P001": 1, "P003": 1}, "B001"),
    ({"P001": 2, "P003": 2}, "B001"),
    ({"P002": 2, "P003": 3}, "B002"),
])
def test_smallest_box_still_chosen(inv, box):
    res = plan(inv)
    assert res.success and res.box.box_id == box


def test_cold_never_on_room_item():
    res = plan({"P001": 1, "P002": 1, "P003": 1})
    for up in res.items:
        if up.placement.pos_mm[2] <= 0 or up.placement.item.temperature != "cold":
            continue
        for lo in res.items:
            q, p = lo.placement, up.placement
            if abs(q.top - p.pos_mm[2]) < 0.5 and q.item.temperature == "room":
                ox = min(p.hi(0), q.hi(0)) - max(p.pos_mm[0], q.pos_mm[0])
                oy = min(p.hi(1), q.hi(1)) - max(p.pos_mm[1], q.pos_mm[1])
                assert ox <= 0 or oy <= 0


# ------------------------------------------------------------------ 한 상자 적재
def test_partial_load_when_largest_box_is_full():
    """몽쉘 2개: 가장 큰 상자(2-1호)에도 1개만 → 1개 적재 + 남은 1개."""
    res = plan({"P004": 2})
    assert res.success and res.box.box_id == "B003" and len(res.items) == 1
    assert res.leftover == {"P004": 1}
    assert any("남은 물건" in w for w in res.warnings)


def test_no_partial_when_user_fixed_the_box():
    """상자를 지정한 경우(create_plan)는 이전처럼 '더 큰 상자로 바꾸세요'."""
    inv = {"P001": 1, "P002": 1, "P003": 1, "P004": 1}
    res = create_plan(inv, scene(inv), PRODUCTS, BOXES, CFG, "simple", "B001")
    assert not res.success and res.error_code == "BOX_TOO_SMALL" and res.leftover == {}


# ------------------------------------------------------------------ 세우기 규칙 (2026-11-28): 더 작은 상자에 들어갈 때만 세움
def test_no_standing_when_flat_fits_same_box():
    """빼빼로 · 오레오 · 마이쮸: 눕혀서 2호에 들어감 → 세우지 않음 (6방향 같은 기준이면 마이쮸를 세웠음)."""
    res = plan({"P001": 1, "P002": 1, "P003": 1})
    assert res.success and res.box.box_id == "B002"
    assert not any(it.placement.tipped for it in res.items)
    from packing_planner.grasp import TippingConfig
    all6 = plan({"P001": 1, "P002": 1, "P003": 1}, replace(CFG, tipping=TippingConfig(all_faces=True)))
    assert all6.success and all6.box.box_id == "B002"                 # 같은 상자 → 기본 규칙은 눕힘을 고름


def test_standing_when_it_gives_smaller_box():
    """250 × 80 × 40: 눕히면 큰 상자(300 × 120 × 50), 옆으로 세우면(높이 80) 좁은 상자(260 × 60 × 100) → 세움 채택."""
    from packing_planner.db_schema import BoxSpec
    from packing_planner.grasp import TippingConfig
    from packing_planner.ontology import ProductInfo
    slim = {"slim": ProductInfo("slim", "납작한 상자", 80, 250, 40, 200)}
    obj = [SceneObj("INST-1", "slim", 0.9, 0.25, -0.15, 0.054, 0.0, (0.25, 0.08, 0.04), (0, 0, 0, 1))]
    boxes = [BoxSpec("S", "좁은 상자", 60, 260, 100), BoxSpec("L", "큰 상자", 120, 300, 50)]
    cfg = replace(CFG, tipping=TippingConfig(enabled=True, station=(0.35, -0.10, 0.0)))
    flat = plan_in_boxes({"slim": 1}, obj, slim, boxes, replace(cfg, tipping=TippingConfig(enabled=False)))
    res = plan_in_boxes({"slim": 1}, obj, slim, boxes, cfg)
    assert flat.success and flat.box.box_id == "L"
    assert res.success and res.box.box_id == "S"
    assert any(it.placement.tipped for it in res.items)
    assert any("방향을 바꿔" in w for w in res.warnings)

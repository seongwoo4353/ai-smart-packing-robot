"""12-04 실물: 계획이 손가락 여유 0 으로 물건을 벽 · 옆 물건에 붙임 → 매번 10 mm 띄워 놓고 밀기 → 밀다가 틀어짐 · 멈춤.

  - 계획: robot.yaml 손가락 여유(10)로 먼저, 안 들어가면 여유 0 (밀기)
  - 놓기 벌림: 손가락이 닫히는 축 양옆 틈 안에서만 벌림 (늘 +20 이던 것)
"""
from packing_looping.adapters import PackingPlanner, Product
from packing_looping.contracts import Scene, Track
from packing_looping.planning.bin_packing import Box, GripperSpec

CAT = {"OREO_original": Product((222.0, 52.0, 52.0), 100.0), "다이제": Product((70.0, 70.0, 106.0), 100.0),
       "jelly_red": Product((126.0, 31.0, 12.0), 30.0), "초코비": Product((93.0, 77.0, 129.0), 50.0),
       "pepero_almond": Product((164.0, 88.0, 25.0), 50.0), "초코송이": Product((123.0, 86.0, 35.0), 50.0)}
BOX = [Box("B002", (260.0, 170.0, 150.0))]


def _plan(grip, names):
    pl = PackingPlanner(CAT, BOX, (0, 0, 0), grip=grip)
    sc = Scene(0.0, tuple(Track(f"t{i}", p, (500.0, 0.0, 0.0), conf=1.0) for i, p in enumerate(names)))
    plan = pl.plan("o", 1, [(f"{p}#1", p) for p in names], [], sc)
    pl.adopt(plan)
    return pl


def test_from_config_reads_robot_yaml_values():
    g = GripperSpec.from_config({"finger_clearance_mm": 10.0, "finger_thickness_mm": 12.0, "open_margin_mm": 20.0})
    assert g.finger_clearance_mm == 10.0 and g.finger_need_mm == 12.0 and g.open_margin_mm == 20.0
    assert GripperSpec.from_config(None) == GripperSpec()


def test_clearance_removes_push_for_small_orders():
    names = ["OREO_original", "다이제", "jelly_red"]
    assert any(s.kind == "push" for s in _plan(GripperSpec(), names).cur.skills)              # 지금 (여유 0)
    pl = _plan(GripperSpec(finger_clearance_mm=10.0), names)
    assert not any(s.kind == "push" for s in pl.cur.skills) and pl.clearance_used == 10.0


def test_falls_back_to_zero_clearance_when_it_does_not_fit():
    names = ["pepero_almond", "OREO_original", "jelly_red", "다이제", "초코송이"]
    pl = _plan(GripperSpec(finger_clearance_mm=10.0), names)                 # 여유 10 으로는 안 들어감
    assert pl.clearance_used == 0.0 and any("여유 0" in t for t in pl.cur.trace)


def test_release_open_fits_side_gap():
    g = GripperSpec()                                                        # 여유 +20 (한쪽 10), 두께 10, 최소 3
    assert g.release_open_mm(50.0) == 70.0
    assert g.release_open_mm(50.0, side_gap_mm=40.0) == 70.0                 # 넓으면 그대로
    assert g.release_open_mm(50.0, side_gap_mm=14.0) == 58.0                 # 틈 14 − 두께 10 = 한쪽 4
    assert g.release_open_mm(50.0, side_gap_mm=10.0) == 56.0                 # 틈이 두께뿐이어도 최소 3 은 벌림
    assert g.release_open_mm(100.0, side_gap_mm=40.0) == 110.0               # 최대 벌림


def test_place_open_mm_never_wider_than_default():
    pl = _plan(GripperSpec(finger_clearance_mm=10.0), ["OREO_original", "다이제", "jelly_red"])
    for s in pl.cur.skills:
        if s.kind == "place":
            w = pl.cur.placements[s.item].grip_width_mm
            assert w + 2 * 3.0 - 1e-6 <= s.data["open_mm"] <= min(w + 20.0, 110.0) + 1e-6


def test_wall_margin_keeps_items_off_walls():
    """12-04 사용자: 상자 벽 쪽 여유 5 mm (모든 상자 같게)."""
    names = ["OREO_original", "다이제", "jelly_red"]
    pl = PackingPlanner(CAT, BOX, (0, 0, 0), grip=GripperSpec(finger_clearance_mm=10.0))
    pl.wall_margin_mm = 5.0
    sc = Scene(0.0, tuple(Track(f"t{i}", p, (500.0, 0.0, 0.0), conf=1.0) for i, p in enumerate(names)))
    pl.adopt(pl.plan("o", 1, [(f"{p}#1", p) for p in names], [], sc))
    W, D, _ = BOX[0].inner_mm
    assert pl.cur.box_inner[:2] == (W, D)                                    # 계획 상자는 원래 크기
    for q in pl.cur.placements.values():
        assert q.pos_mm[0] >= 5.0 - 1e-6 and q.pos_mm[1] >= 5.0 - 1e-6
        assert q.hi(0) <= W - 5.0 + 1e-6 and q.hi(1) <= D - 5.0 + 1e-6
    assert any(abs(q.pos_mm[0] - 5.0) < 1e-6 or abs(q.pos_mm[1] - 5.0) < 1e-6 for q in pl.cur.placements.values())


def test_wall_margin_partial_replan_keeps_fixed_item():
    from packing_looping.contracts import PlanStep
    pl = PackingPlanner(CAT, BOX, (0, 0, 0), grip=GripperSpec(finger_clearance_mm=10.0))
    pl.wall_margin_mm = 5.0
    sc = Scene(0.0, (Track("t0", "다이제", (500.0, 0.0, 0.0), conf=1.0), Track("t1", "jelly_red", (500.0, 0.0, 0.0), conf=1.0)))
    first = pl.plan("o", 1, [("다이제#1", "다이제"), ("jelly_red#1", "jelly_red")], [], sc)
    pl.adopt(first)
    done = first.steps[0]
    pos0 = pl.cur.placements[done.item_id].pos_mm
    sc2 = Scene(0.0, (Track("t1", "jelly_red", (500.0, 0.0, 0.0), conf=1.0),))   # 놓은 것 트랙은 장면에 없음 → 계획 자리 그대로
    rest = [(s.item_id, s.item_id.split("#")[0]) for s in first.steps[1:]]
    again = pl.plan("o", 2, rest, [done], sc2)
    pl.adopt(again)
    assert pl.cur.placements[done.item_id].pos_mm == pos0                    # 놓은 물건 자리 그대로
    for q in pl.cur.placements.values():
        assert q.pos_mm[0] >= 5.0 - 1e-6 and q.pos_mm[1] >= 5.0 - 1e-6


def test_release_opens_wider_than_measured_grip():
    """12-04 실물: 계획 쥐는 폭 50 · 읽은 폭 59 · 계획 벌림 56 → '열기' 가 닫음 → 물건 든 채 올라감."""
    from packing_looping.motion.skills import SkillConfig, SkillExecutor
    from packing_looping.planning.plan import Skill
    ex = SkillExecutor.__new__(SkillExecutor)
    ex.cfg, ex.held_w = SkillConfig(), 58.9
    s = Skill("place", "OREO_original#1", {"open_mm": 56.0, "open_extra_mm": 6.0})
    assert abs(ex._release_width(s) - 64.9) < 1e-6                         # 읽은 폭 + 계획 여유
    s = Skill("place", "x", {"open_mm": 70.0, "open_extra_mm": 20.0})
    assert abs(ex._release_width(s) - 78.9) < 1e-6
    s = Skill("place", "x", {"open_mm": 70.0})                              # 옛 계획 (여유 없음) → 최소 6
    assert ex._release_width(s) == 70.0
    ex.held_w = 100.0
    assert ex._release_width(Skill("place", "x", {"open_mm": 110.0, "open_extra_mm": 20.0})) == 110.0   # 최대
    ex.held_w = None                                                         # 폭 모름 → 계획 값
    assert ex._release_width(Skill("place", "x", {"open_mm": 56.0, "open_extra_mm": 6.0})) == 56.0

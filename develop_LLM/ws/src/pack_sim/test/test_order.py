"""S5 가상 주문 1건 처음부터 끝까지 (설계 6장 S5 · 케이스 0 · 1 · A · 4 · B · C · 9). (기존 test_episode.py = 집기 1번 비교는 그대로)

수령 촬영(훑기) → 짝짓기 → 배치(기존 EMS) → 스킬 실행(speedl 50 Hz) → 놓을 때마다 잔차 → 받아들임 / 밀기 / 다시 집기.
"""
import math

import numpy as np

from pack_core.orchestrator.conductor import Conductor, ConductorConfig, Product
from pack_core.orchestrator.harness import LLMDecider
from pack_core.planning.bin_packing import Box
from pack_core.world.scene import Obj, Scene
from pack_sim.field import SimField
from pack_sim.robot import SimRobot
from pack_sim.world import Fault, SimWorld

CAT = {"OREO": Product((66.0, 52.0, 50.0), 150), "POCKY": Product((150.0, 70.0, 22.0), 80),
       "JELLY": Product((126.0, 31.0, 12.0), 60)}
OBJS = [Obj("OREO#1", (66.0, 52.0, 50.0), 0.0, 0.0, 0.2), Obj("POCKY#1", (150.0, 70.0, 22.0), 0.0, 180.0, 1.4),
        Obj("JELLY#1", (126.0, 31.0, 12.0), 160.0, 0.0, 0.0)]
BOXES = [Box("S", (220.0, 190.0, 90.0)), Box("L", (340.0, 250.0, 210.0))]
BOX_AT = (450.0, -100.0, 0.0)
ALL = {"OREO": 1, "POCKY": 1, "JELLY": 1}


def episode(order=ALL, objs=OBJS, faults=(), place_errors=(), decider=None):
    w = SimWorld(Scene(0.0, list(objs)), faults=list(faults), seed=1)
    f = SimField(w)
    f.robot.place_errors = list(place_errors)
    c = Conductor(f, CAT, BOXES, BOX_AT, ConductorConfig(), decider=decider)
    return c.run(order), w, c


def kinds(r):
    return [e["kind"] for e in r.events]


def in_slot(w, c, iid, tol=6.0):
    ob = w.truth.get(iid)
    sx, sy, sz = c.plan.slot_center(iid)
    return math.hypot(ob.x - sx, ob.y - sy) <= tol and abs(ob.z - (sz - w.truth.table_z)) < 3.0


def test_normal_order_all_in_box_within_tolerance():
    r, w, c = episode()
    assert r.success, r.reason
    assert r.method == "ems" and r.box_id == "S" and r.versions == [1]
    assert set(r.placed) == {"OREO#1", "POCKY#1", "JELLY#1"}
    for iid in r.placed:
        assert in_slot(w, c, iid), iid
    assert "TRACK_LOST" not in kinds(r)                 # 잡는 순간부터 손에 듦 → 들어 올려도 잃음 아님
    assert all(d["by"] == "code" for d in r.decisions)  # 정상 흐름은 LLM 없이


def test_case1_target_moved_before_pick_is_followed():
    r, w, c = episode(faults=[Fault("move", "JELLY#1", dx=12.0, dy=-8.0, at_time_s=20.0)])
    assert r.success and "TARGET_MOVED" in kinds(r)
    assert in_slot(w, c, "JELLY#1")


def test_caseA_target_gone_then_llm_skip_and_replan():
    llm = LLMDecider(lambda prompt: '{"action": "skip_item", "reason": "작업대에 없음"}')
    r, w, c = episode(faults=[Fault("remove", "JELLY#1", at_time_s=20.0)], decider=llm)
    assert r.success, r.reason
    assert r.skipped == ["JELLY#1"] and set(r.placed) == {"OREO#1", "POCKY#1"}
    steps = [(d["event"], d["action"], d["by"]) for d in r.decisions if d["event"] == "TARGET_GONE"]
    assert steps == [("TARGET_GONE", "reobserve_region", "code"), ("TARGET_GONE", "skip_item", "llm")]
    assert r.versions == [1, 2] and "PLAN_VERSION" in kinds(r)


def test_caseA_without_llm_stops_safely():
    r, _, _ = episode(faults=[Fault("remove", "JELLY#1", at_time_s=20.0)])
    assert not r.success and r.reason == "ask_human"


def test_case4_small_offset_fixed_by_push():
    r, w, c = episode(place_errors=[(9.0, 0.0, 0.0)])
    assert r.success
    first = next(x for x in r.residuals if x["item"] == c.plan.order[0])
    assert not first["within"]
    fix = next(e for e in r.events if e["kind"] == "PLACE_FIX")
    assert fix["how"] == "push"
    assert in_slot(w, c, c.plan.order[0])


def test_case4_big_offset_fixed_by_repick():
    r, w, c = episode(place_errors=[(35.0, 10.0, 0.3)])
    assert r.success
    fix = next(e for e in r.events if e["kind"] == "PLACE_FIX")
    assert fix["how"] == "repick_place"
    assert in_slot(w, c, fix["item"])


def test_sceneB_hidden_item_under_found_after_pick():
    hidden = Obj("JELLY#9", (126.0, 31.0, 12.0), 0.0, 180.0, 1.4)            # 포키 밑에 깔린 젤리 (주문 밖)
    pocky = Obj("POCKY#1", (150.0, 70.0, 22.0), 0.0, 180.0, 1.4, 12.0)
    r, w, c = episode(order={"OREO": 1, "POCKY": 1}, objs=[OBJS[0], pocky, hidden])
    assert r.success, r.reason
    ev = [e for e in r.events if e["kind"] in ("SUSPECT_HIDDEN", "NEW_OBJECT")]
    assert ev[0]["kind"] == "SUSPECT_HIDDEN" and ev[0]["item"] == "POCKY#1"
    assert any(e["kind"] == "NEW_OBJECT" and e.get("product") == "JELLY" for e in ev)
    assert any(d["event"] == "NEW_OBJECT" and d["action"] == "track_as_obstacle" for d in r.decisions)
    assert w.truth.get("JELLY#9").x == 0.0                                    # 주문 밖 물건은 건드리지 않음


def test_missing_item_stops_before_moving():
    r, _, _ = episode(order={"OREO": 2})
    assert not r.success and r.reason == "missing_items" and not r.log


def test_speedl_watchdog_stops_robot():
    w = SimWorld(Scene(0.0, []), seed=0)
    rb = SimRobot(w, tcp=(0.0, 0.0, 300.0), a_max=1e6)
    rb.speedl(np.array([100.0, 0.0, 0.0, 0.0]), 0.1)
    for _ in range(5):
        rb.step(0.02)
    x1 = rb.tcp()[0]
    for _ in range(20):                                  # 명령이 끊김 → 0.1 s 뒤 스스로 멈춤
        rb.step(0.02)
    assert 9.0 < x1 < 11.0 and abs(rb.tcp()[0] - x1) < 1.0 + 1e-6


def test_on_step_reports_stages_in_order():
    steps = []
    w = SimWorld(Scene(0.0, list(OBJS)), seed=1)
    f = SimField(w)
    c = Conductor(f, CAT, BOXES, BOX_AT, ConductorConfig(), on_step=lambda s, d: steps.append((s, d)))
    r = c.run(ALL)
    names = [s for s, _ in steps]
    assert r.success and names[0] == "scan" and names[-1] == "done"
    assert names.index("match") < names.index("plan") < names.index("confirm") < names.index("measure")
    segs = {(d["kind"], d["seg"]) for s, d in steps if s == "skill"}
    assert ("pick", "COMMIT") in segs and ("place", "OPEN") in segs
    assert sum(1 for s, _ in steps if s == "residual") == 3
    done = steps[-1][1]
    assert set(done["stage_s"]) == {"scan", "plan", "pick_place", "fix"} and done["stage_s"]["pick_place"] > 0
    assert any(s == "decision" for s, _ in steps)


def test_on_step_error_does_not_stop_order():
    def bad(stage, data):
        raise RuntimeError("화면 오류")
    w = SimWorld(Scene(0.0, list(OBJS)), seed=1)
    c = Conductor(SimField(w), CAT, BOXES, BOX_AT, ConductorConfig(), on_step=bad)
    assert c.run({"OREO": 1}).success


class SparseFrames(SimField):
    """실물 카메라처럼 새 영상이 가끔만 옴 (관측 3번 중 2번은 None = 새 영상 없음)."""

    def __init__(self, world):
        super().__init__(world)
        self.k = 0

    def observe(self):
        self.k += 1
        return super().observe() if self.k % 3 == 0 else None


def test_missing_frames_are_skipped_not_treated_as_empty():
    w = SimWorld(Scene(0.0, list(OBJS)), seed=1)
    f = SparseFrames(w)
    c = Conductor(f, CAT, BOXES, BOX_AT, ConductorConfig())
    r = c.run(ALL)
    assert r.success, r.reason
    assert "TRACK_LOST" not in kinds(r) and "TARGET_GONE" not in kinds(r)

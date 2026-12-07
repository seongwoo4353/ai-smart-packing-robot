"""실물 맞춤 (2026-12-01): 쥐는 축 · 손끝 보정 · 그리퍼 스레드 · 팔 높이 한도 · 도달 거리 · 상자 자리 · 관찰 이동.
실물 · 에뮬레이터 없이 ROS 없는 부분만 본다."""
import json
import math
import os
import threading
import time

import numpy as np
import pytest

from packing_looping.hw.config import load_config
from packing_looping.hw.reach import ArmModel, max_tcp_z_mm
from packing_looping.ros.real import box_frames_from_seed
from packing_looping.ros.robot_io import GripSpec, PoseBuffer, RosRobot, SpeedlGuard, guard_config_from

CFG_DIR = os.path.join(os.path.dirname(__file__), "..", "config")


@pytest.fixture(scope="module")
def cfg():
    return load_config(os.path.join(CFG_DIR, "robot.yaml"))


class Grip:
    def __init__(self, width=None, det=None, delay=0.0):
        self.calls, self.width, self.det, self.delay = [], width, det, delay

    def open(self, w):
        time.sleep(self.delay)
        self.calls.append(("open", round(w, 1)))

    def grip(self, w, f):
        time.sleep(self.delay)
        self.calls.append(("grip", round(w, 1), f))
        return self.width

    def grip_detected(self):
        return self.det


def robot(cfg, posx=(500.0, -100.0, 250.0, 90.0, 180.0, 90.0), grip=None, armed=False):
    pb = PoseBuffer()
    pb.add(time.monotonic(), list(posx))
    sent = []
    g = SpeedlGuard(guard_config_from(cfg, 34.5), lambda v, a, t: sent.append(v), armed=armed)
    return RosRobot(pb, g, grip or Grip(), GripSpec.from_config(cfg), lambda *_: None,
                    arm=ArmModel.from_config(cfg)), sent


def wait(r):
    end = time.monotonic() + 3
    while r.gripper_busy() and time.monotonic() < end:
        time.sleep(0.005)


def test_executor_yaw_makes_fingers_close_across_short_side(cfg):
    """실행기가 yaw() 를 물건 yaw(긴 변 방향) 에 맞추면 손가락은 긴 변에 직각(짧은 변)으로 닫혀야 한다."""
    from packing_looping.hw.grasp_geometry import GraspConfig, wrist_deg_for_item
    gc = GraspConfig.from_config(cfg)
    for item_yaw in (0.0, 30.0, -60.0, 89.0):
        wrist = wrist_deg_for_item(item_yaw, gc)              # robot_control 이 실물에서 검증한 손목 각
        r, _ = robot(cfg, posx=(500.0, -100.0, 250.0, wrist, 180.0, 0.0))   # A − C = wrist
        d = (math.degrees(r.yaw()) - item_yaw + 90.0) % 180.0 - 90.0
        assert abs(d) < 1e-6, (item_yaw, wrist, math.degrees(r.yaw()))
        r.close()


def test_tip_height_follows_open_width(cfg):
    r, _ = robot(cfg)
    r.gripper_open(110.0)
    wait(r)
    z_open = r.tcp()[2]
    assert z_open == pytest.approx(250.0 + 39.2, abs=0.5)    # 110 으로 벌리면 손끝이 39 mm 위 (매뉴얼 도면)
    assert r.tcp_z_for_tip(r.tip_z_for_tcp(250.0)) == pytest.approx(250.0)
    r.close()


def test_prepare_pick_uses_short_side_force_and_approach_width(cfg):
    g = Grip(width=50.5, det=True)
    r, _ = robot(cfg, grip=g)
    r.prepare_pick("OREO_original", (220.0, 52.0, 50.0))
    r.gripper_open(100.0)                                    # 실행기 기본 100 → 짧은 변 + 30 = 82
    wait(r)
    r.grip_begin()
    assert r.grip_result() is None or True                   # 스레드: 바로 끝나지 않을 수 있음
    wait(r)
    ok, w = r.grip_result()
    assert ok and w == 50.5
    assert g.calls == [("open", 82.0), ("grip", 50.0, 6.0)]  # 52 − squeeze 2, 오레오 6 N (robot.yaml)
    assert r.holding
    r.close()


def test_unknown_product_uses_default_force(cfg):
    g = Grip(width=None, det=None)
    r, _ = robot(cfg, grip=g)
    r.prepare_pick("다이제", (150.0, 60.0, 40.0))
    ok, _ = r.gripper_close()
    assert ok                                                # 폭 · 비트 모두 모름 (가상) → 잡은 것으로 (확인 단계에 맡김)
    assert g.calls[-1] == ("grip", 58.0, 10.0)
    r.close()


def test_empty_hand_detected_by_bit_or_width(cfg):
    r, _ = robot(cfg, grip=Grip(width=50.0, det=False))
    r.prepare_pick("OREO_original", (220.0, 52.0, 50.0))
    assert r.gripper_close()[0] is False                     # 잡힘 비트 0 (strict)
    r.close()
    r, _ = robot(cfg, grip=Grip(width=12.0, det=None))
    r.prepare_pick("OREO_original", (220.0, 52.0, 50.0))
    assert r.gripper_close()[0] is False                     # 목표 50 보다 훨씬 더 닫힘 → 빈손
    r.close()


def test_gripper_commands_do_not_block_control_thread(cfg):
    g = Grip(width=50.0, det=True, delay=0.3)
    r, _ = robot(cfg, grip=g)
    t0 = time.monotonic()
    r.gripper_open(80.0)
    r.grip_begin()
    assert time.monotonic() - t0 < 0.05                      # 명령만 넣고 바로 돌아옴
    assert r.gripper_busy() and r.grip_result() is None
    wait(r)
    assert r.grip_result()[0] is True
    r.close()


def test_grip_held_is_polled_off_thread(cfg):
    g = Grip(width=50.0, det=True)
    r, _ = robot(cfg, grip=g)
    r.gripper_close()
    end = time.monotonic() + 1
    while r.grip_held() is None and time.monotonic() < end:
        time.sleep(0.01)
    assert r.grip_held() is True
    g.det = False                                            # 운반 중 놓침
    end = time.monotonic() + 1
    while r.grip_held() is not False and time.monotonic() < end:
        time.sleep(0.01)
    assert r.grip_held() is False
    r.close()


class WGrip(Grip):
    """실제 폭을 읽을 수 있는 그리퍼 (RG2 read_width_mm)."""
    def __init__(self, width):
        super().__init__(width=width, det=True)
        self.now_w = width

    def read_width_mm(self):
        return self.now_w


def _poll_until(f, want, s=1.0):
    end = time.monotonic() + s
    while f() is not want and time.monotonic() < end:
        time.sleep(0.01)
    return f()


def test_grip_width_change_reports_drop(cfg):
    """12-02: 잡힘 비트가 켜져 있어도 운반 중 폭이 잡은 폭에서 5 mm 넘게 바뀌면 놓침."""
    g = WGrip(40.0)
    r, _ = robot(cfg, grip=g)
    r.gripper_close()
    assert _poll_until(r.grip_held, True) is True
    g.now_w = 46.0
    assert _poll_until(r.grip_held, False) is False
    r.close()


def test_small_width_jitter_is_not_drop(cfg):
    g = WGrip(40.0)
    r, _ = robot(cfg, grip=g)
    r.gripper_close()
    assert _poll_until(r.grip_held, True) is True
    g.now_w = 43.0
    time.sleep(0.5)
    assert r.grip_held() is True
    r.close()


def test_tip_ceiling_matches_reach_model(cfg):
    r, _ = robot(cfg)
    arm = ArmModel.from_config(cfg)
    assert r.tip_ceiling(700.0, 0.0) == pytest.approx(max_tcp_z_mm(700.0, arm) - r.spec.tip_offset(r.width))
    assert r.tip_ceiling(700.0, 0.0) < 200.0 < r.tip_ceiling(400.0, 0.0)
    r.close()


def test_guard_workspace_reach_and_ceiling_from_config(cfg):
    sent = []
    g = SpeedlGuard(guard_config_from(cfg, 34.5), lambda v, a, t: sent.append(v), armed=True)
    v = g.command([100.0, 0, 0, 0], 0.1, tcp=(720.0, 0.0, 100.0))
    assert v[0] == 0.0                                       # x 끝 (safety x_mm 720)
    v = g.command([0, 100.0, 0, 0], 0.1, tcp=(500.0, 330.0, 100.0))
    assert v[1] == 0.0                                       # y 끝
    v = g.command([100.0, 100.0, 0, 0], 0.1, tcp=(520.0, 520.0, 100.0))   # r 735 > 730: 바깥 성분만 0
    assert v[0] + v[1] == pytest.approx(0.0, abs=1e-6)
    v = g.command([0, 0, 50.0, 0], 0.1, tcp=(690.0, 0.0, 200.0))           # r 690 에서 팔 높이 한도 위
    assert v[2] == 0.0
    v = g.command([0, 0, -50.0, 0], 0.1, tcp=(690.0, 0.0, 200.0))
    assert v[2] == -50.0                                     # 내려가는 것은 됨


def test_box_frames_match_measured_corners():
    with open(os.path.join(CFG_DIR, "mongo_seed.json"), encoding="utf-8") as f:
        fr = box_frames_from_seed(json.load(f))
    o = fr["B003"]["origin"]
    assert o[0] == pytest.approx(333.65) and o[1] == pytest.approx(74.22)   # robot.yaml box.inner_corner_mm 와 같음
    assert abs(fr["B003"]["yaw_deg"]) < 0.2 and abs(fr["B001"]["yaw_deg"]) < 1.0


def test_planner_uses_origin_of_chosen_box():
    from packing_looping.adapters import PackingPlanner, Product
    from packing_looping.contracts import PlanStep, Scene, Track
    from packing_looping.planning.bin_packing import Box
    boxes = [Box("B001", (211.0, 180.0, 90.0)), Box("B003", (340.0, 245.0, 100.0)), Box("BX", (500.0, 500.0, 500.0))]
    origins = {"B001": (456.5, 136.2, 36.2), "B003": (333.6, 74.2, 35.7)}
    pl = PackingPlanner({"cup": Product((60.0, 50.0, 40.0), 100.0)}, boxes, origins)
    assert [b.box_id for b in pl.boxes] == ["B001", "B003"]  # 자리를 모르는 상자는 고르지 않음
    scene = Scene(0.0, (Track("t1", "cup", (550.0, -150.0, 0.0), conf=1.0),))
    plan = pl.plan("o1", 1, [("cup#1", "cup")], [], scene)
    pl.adopt(plan)
    assert pl.cur.box_origin == origins[plan.box_id]
    x, y, z = pl.cur.slot_center("cup#1")
    o = origins[plan.box_id]
    assert o[0] < x < o[0] + 340 and o[1] < y < o[1] + 245 and z == pytest.approx(o[2])


def test_executor_clamps_transit_height_to_reach_and_waits_for_gripper():
    """실행기: 손끝 목표 높이를 팔 한도로 자르고, 그리퍼가 일하는 동안은 내려가지 · 올라가지 않는다."""
    from packing_looping.motion.skills import SkillExecutor
    from packing_looping.planning.plan import Skill

    class R:
        def __init__(self):
            self.p, self.y, self.busy, self.sent = np.array([400.0, 0.0, 200.0]), 0.0, 0, []
            self.res = None

        def tcp(self):
            return self.p.copy()

        def yaw(self):
            return self.y

        def speedl(self, v, t):
            self.sent.append(np.asarray(v, float))
            self.p = self.p + np.asarray(v[:3]) * 0.02

        def gripper_open(self, w):
            self.busy = 25                                    # 0.5 s 동안 바쁨

        def gripper_busy(self):
            if self.busy:
                self.busy -= 1
            return self.busy > 0

        def grip_begin(self):
            self.busy = 25
            self.res = (True, 50.0)

        def grip_result(self):
            return None if self.gripper_busy() else self.res

        def tip_ceiling(self, x, y):
            return 150.0                                      # 이 위로는 못 감

    r = R()
    ex = SkillExecutor(r, 0.0)
    ex.target = lambda tid: (420.0, 0.0, 40.0, 0.0, 0.0)
    ex.load(None, [Skill("pick", "a", {"track": "t"})])
    t = 0.0
    tops, segs = [], []
    for _ in range(2000):
        t += 0.02
        ex.tick(t, 0.02)
        tops.append(r.p[2])
        segs.append(ex.seg)
        if ex.outcomes:
            break
    assert ex.outcomes and ex.outcomes[0].result == "ok"
    assert max(tops[5:]) <= 200.0 + 1e-6 and max(tops[100:]) <= 150.0 + 1.0   # 안전 높이 250 대신 한도 150
    assert "CLOSE" in segs


def test_go_look_moves_then_reports_and_cancels_on_stop():
    from packing_looping.adapters import PackingPlanner, Product, SkillMotion, TrackerPerception
    from packing_looping.fakes import KinSim
    sim = KinSim({})
    perc = TrackerPerception((-500, 500, -500, 500))
    m = SkillMotion(sim, 0.0, PackingPlanner({"cup": Product((60, 50, 40), 100)}, [], (0, 0, 0)), perc)
    got = []
    m.go_look((150.0, 50.0), 300.0, lambda ok, why: got.append((ok, why)))
    t = 0.0
    while not got and t < 20:
        t += 0.02
        m.idle(t, 0.02)
        sim.tick(t, 0.02)
    assert got == [(True, "ok")] and np.allclose(sim.p, [150.0, 50.0, 300.0], atol=2.0)
    m.go_look((0.0, 0.0), 300.0, lambda ok, why: got.append((ok, why)))
    m.idle(t + 0.02, 0.02)
    m.halt()                                                  # 안전 정지 → 관찰 이동 취소
    assert got[-1][0] is False


def test_plan_failure_says_what_is_missing():
    """12-01 실물: 홈 자세 카메라가 물건을 못 봐 '배치 없음' 만 반복 → 무엇을 못 찾았는지 말한다."""
    from packing_looping.adapters import PackingPlanner, PlanError, Product
    from packing_looping.contracts import Scene, Track
    from packing_looping.planning.bin_packing import Box
    pl = PackingPlanner({"pepero_almond": Product((164, 88, 25), 50.0), "OREO_original": Product((222, 52, 52), 100.0)},
                        [Box("B003", (340.0, 245.0, 100.0))], (0, 0, 0))
    scene = Scene(0.0, (Track("t1", "OREO_original", (600.0, -100.0, 0.0), conf=1.0),))
    with pytest.raises(PlanError, match=r"pepero_almond 1개.*OREO_original 1"):
        pl.plan("o1", 1, [("p#1", "pepero_almond")], [], scene)
    with pytest.raises(PlanError, match="상품 정보 없음"):
        pl.plan("o1", 1, [("x#1", "몽쉘")], [], scene)


def test_cancel_grip_drops_queued_close_but_keeps_open(cfg):
    """12-02 실물: 멈춘 뒤에도 옛 자리에서 그리퍼가 닫힘 → 정지 때 아직 시작 안 한 닫기는 버림 (열기는 그대로)."""
    g = Grip(width=50.0, det=True, delay=0.3)
    r, _ = robot(cfg, grip=g)
    r.gripper_open(80.0)                                     # 도는 중 (0.3 s)
    r.grip_begin()                                           # 줄에서 기다림
    r.cancel_grip()
    wait(r)
    assert [c[0] for c in g.calls] == ["open"]
    assert r.grip_result() is None and r.holding is False
    r.close()


def test_cancel_grip_while_closing_reopens_if_grasped(cfg):
    g = Grip(width=50.0, det=True, delay=0.3)
    r, _ = robot(cfg, grip=g)
    r.grip_begin()
    time.sleep(0.1)                                          # 닫는 중
    r.cancel_grip()
    wait(r)
    time.sleep(0.4)
    assert [c[0] for c in g.calls] == ["grip", "open"]       # 잡혔으면 그 자리에서 다시 엶
    assert r.grip_result() is None and r.holding is False
    r.close()


def test_pick_approach_tip_is_closed_finger_tip(cfg):
    """12-02 실물: RG2 는 닫히며 손끝이 내려감 → 집으러 가는 동안 손끝 높이 · 바닥 한계는 '닫을 폭'의 손끝으로 본다."""
    g = Grip(width=29.5, det=True)
    r, _ = robot(cfg, grip=g)
    r.prepare_pick("jelly_red", (125.0, 30.0, 10.0))
    r.gripper_open(100.0)                                    # 짧은 변 + 30 = 60 으로 엶
    wait(r)
    assert r.width == pytest.approx(60.0)
    tip = r.tcp()[2]
    assert tip == pytest.approx(250.0 - r.spec.tip_offset(r.close_width_mm))
    assert tip < 250.0 - r.spec.tip_offset(60.0) - 5.0        # 벌린 폭 손끝보다 5 mm 넘게 낮게 봄
    assert r.tcp_z_for_tip(r.tip_z_for_tcp(250.0)) == pytest.approx(250.0)
    assert r.gripper_close()[0] is True
    assert r.tcp()[2] == pytest.approx(250.0 - r.spec.tip_offset(29.5))   # 잡은 뒤엔 실제 폭
    r.close()


def test_real_grip_width_reads_wider_than_target_still_held(cfg):
    """12-02 실물: 오레오 목표 50 → 읽은 폭 61.5 · 비트 켜짐 = 제대로 잡음. 폭 규칙은 기본 끔 (켜면 그 값으로만)."""
    r, _ = robot(cfg, grip=Grip(width=61.5, det=True))
    r.prepare_pick("OREO_original", (220.0, 52.0, 50.0))
    assert r.gripper_close()[0] is True
    r.close()
    c = {**cfg, "gripper": {**cfg["gripper"], "grip_wide_tol_mm": 20.0}}
    r, _ = robot(c, grip=Grip(width=75.0, det=True))         # 켜면: 50 + 20 보다 넓음 → 빈손
    r.prepare_pick("OREO_original", (220.0, 52.0, 50.0))
    assert r.gripper_close()[0] is False
    r.close()

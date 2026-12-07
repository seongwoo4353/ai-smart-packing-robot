"""방안 3 (12-01): 관찰 자세 movejx · 제어권 전환 · 프레임 시각 · 이동 중 미검출 · 집기 직전 확인. ROS · 로봇 없이."""
import math
import threading
import time

import numpy as np
import pytest

from packing_looping.adapters import TrackerPerception
from packing_looping.motion.observe_move import (ObserveMoveConfig, ObserveMover, camera_view_point,
                                                 plan_observe_move, pose_error, tcp_for_camera_view)
from packing_looping.motion.skills import SkillConfig, SkillExecutor
from packing_looping.ros.observe import (FramePairer, FrameQualityConfig, Observation, camera_motion, classify,
                                         feed_observation, stamp_to_mono)
from packing_looping.ros.robot_io import GuardConfig, PoseBuffer, SpeedlGuard
from packing_looping.world.camera import Intrinsics, look_down
from packing_looping.world.track import Detection, Tracker, TrackState, Vis
from packing_looping.world.track_view import render_visibility

T_TCP_CAM = np.eye(4)
T_TCP_CAM[:3, 3] = (31.8, 76.7, 0.0)        # robot.yaml 처럼 TCP 옆 ~83 mm (회전 없음: 광축 = TCP z)


# ---------------------------------------------------------------- 가짜 두산
class FakeKin:
    """단순 모형: 관절 = (x/10, y/10, z/10, A, B − 180, C). 경로 샘플 높이는 관절 보간 = 직선 보간, J6 = C."""

    def __init__(self, cur, guard=None, block: threading.Event | None = None, ik_ok=True):
        self.cur, self.guard, self.block, self.ik_ok = list(cur), guard, block, ik_ok
        self.moves, self.stops, self.owner_during = [], 0, []

    @staticmethod
    def j(p):
        return [p[0] / 10, p[1] / 10, p[2] / 10, p[3], p[4] - 180.0, p[5]]

    def current_posj(self):
        return self.j(self.cur)

    def solution_space(self):
        return 2

    def ikin(self, posx, sol):
        return self.j(posx) if self.ik_ok else None

    def fkin(self, q):
        return [q[0] * 10, q[1] * 10, q[2] * 10, q[3], q[4] + 180.0, q[5]]

    def movejx(self, posx, vel, acc, sol):
        self.owner_during.append(self.guard.owner if self.guard else None)
        self.moves.append(list(posx))
        if self.block is not None:
            self.block.wait(2.0)
        if self.stops:
            return False
        self.cur = list(posx)
        return True

    def stop(self):
        self.stops += 1
        if self.block is not None:
            self.block.set()


class Posted:
    def __init__(self):
        self.fns, self.ev = [], threading.Event()

    def __call__(self, fn):
        self.fns.append(fn)
        self.ev.set()

    def run(self, timeout=2.0):
        assert self.ev.wait(timeout)
        for f in self.fns:
            f()


def guard(armed=True):
    sent = []
    g = SpeedlGuard(GuardConfig(), lambda v, a, t: sent.append(list(v)), armed=armed)
    return g, sent


def mover(kin, g, post, cur, armed=True, **cfg):
    return ObserveMover(kin, g, post, ObserveMoveConfig(handoff_wait_s=0.0, **cfg), 34.5, lambda: kin.cur, armed,
                        sleep=lambda s: None)


OBSERVE = [568.2, -108.3, 287.6, 180.0, 180.0, 0.0]   # robot.yaml camera_scan.observe_posx (A − C = 180)
HOME_LIKE = [500.0, 0.0, 400.0, 0.0, 180.0, 0.6]      # 손목 A − C ≈ −0.6 (12-01 실물 로그와 같은 쪽)


# ---------------------------------------------------------------- 1. 관찰 자세: 방향까지 movejx 로
def test_observe_target_rotation_reaches_movejx_unfolded():
    g, sent = guard()
    kin, post = FakeKin(HOME_LIKE, g), Posted()
    got = []
    m = mover(kin, g, post, HOME_LIKE)
    assert m.start(OBSERVE, lambda ok, why: got.append((ok, why)))
    post.run()
    assert got and got[0][0], got
    assert kin.moves == [OBSERVE]                          # A=180, C=0 그대로 (180° 접기 없음)
    dp, da = pose_error(HOME_LIKE, OBSERVE)
    assert da > 170.0                                      # 손목을 거의 반 바퀴 돌려야 하는 목표였음
    assert g.owner == "speedl"                             # 끝나면 제어권 되돌림


def test_camera_view_differs_by_180_so_not_symmetric():
    """같은 TCP 위치라도 손목 180° 차이면 카메라가 보는 점이 ~2 × 83 mm 달라짐 → 그리퍼처럼 접으면 안 됨."""
    a = camera_view_point([500, 0, 300, 0, 180, 0], T_TCP_CAM, 34.5)
    b = camera_view_point([500, 0, 300, 180, 180, 0], T_TCP_CAM, 34.5)
    assert math.dist(a, b) == pytest.approx(2 * math.hypot(31.8, 76.7), abs=0.5)


def test_tcp_for_camera_view_puts_optical_axis_on_point():
    for wrist in (0.0, 90.0, 180.0, -45.0):
        p = tcp_for_camera_view((520.0, -90.0), 300.0, wrist, T_TCP_CAM, 34.5)
        assert camera_view_point(p, T_TCP_CAM, 34.5) == pytest.approx((520.0, -90.0), abs=1e-6)
        assert p[3] - p[5] == pytest.approx(wrist)


# ---------------------------------------------------------------- 2. speedl 과 movejx 가 겹치지 않음
def test_speedl_blocked_and_zeroed_while_movejx_runs():
    g, sent = guard()
    g.command([50.0, 0, 0, 0], 0.1, tcp=[500, 0, 300])
    assert sent[-1][0] == 50.0
    block = threading.Event()
    kin, post = FakeKin(HOME_LIKE, g, block), Posted()
    m = mover(kin, g, post, HOME_LIKE)
    m.start(OBSERVE, lambda ok, why: None)
    t_end = time.monotonic() + 2
    while not kin.moves and time.monotonic() < t_end:
        time.sleep(0.005)
    assert sent[-1] == [0.0] * 6                           # movejx 전에 speedl 0 을 명시적으로 보냄
    n = len(sent)
    g.command([80.0, 0, 0, 0], 0.1, tcp=[500, 0, 300])     # 실행기가 그사이 speedl 을 내도
    g.tick()
    assert len(sent) == n and g.blocked == 1               # 하나도 안 나감
    assert kin.owner_during == ["movejx"]
    block.set()
    post.run()
    assert g.owner == "speedl"
    g.command([10.0, 0, 0, 0], 0.1, tcp=[500, 0, 300])
    assert len(sent) == n + 1                              # 되돌린 뒤에만 다시 나감


def test_cancel_during_movejx_calls_move_stop_and_releases():
    g, sent = guard()
    block = threading.Event()
    kin, post = FakeKin(HOME_LIKE, g, block), Posted()
    got = []
    m = mover(kin, g, post, HOME_LIKE)
    m.start(OBSERVE, lambda ok, why: got.append((ok, why)))
    t_end = time.monotonic() + 2
    while m.state != "moving" and time.monotonic() < t_end:
        time.sleep(0.005)
    g.stop()                                               # 안전 정지 래치 (movejx 중엔 speedl 0 대신)
    m.cancel("안전 정지")
    post.run()
    assert kin.stops == 1 and got[0][0] is False and "취소" in got[0][1]
    assert g.owner == "speedl" and g.stopped               # 래치는 유지
    assert not g.acquire("movejx")                         # 정지 중엔 새 movejx 도 못 감


def test_start_returns_immediately_control_thread_not_blocked():
    g, _ = guard()
    block = threading.Event()
    kin, post = FakeKin(HOME_LIKE, g, block), Posted()
    m = mover(kin, g, post, HOME_LIKE)
    t = time.monotonic()
    m.start(OBSERVE, lambda ok, why: None)
    assert time.monotonic() - t < 0.05                     # 검사 · movejx 는 다른 스레드
    assert not m.start(OBSERVE, lambda ok, why: None)      # 두 번 겹쳐 보내지 않음
    block.set()
    post.run()


# ---------------------------------------------------------------- 3. 한계 · 도달 불가 → 안 움직이고 이유
@pytest.mark.parametrize("kw,target,word", [
    ({}, [568.2, -108.3, 287.6, 180.0, 180.0, 400.0], "J6"),                 # 모형에서 J6 = C = 400° > 360
    ({"max_joint_turn_deg": 90.0}, OBSERVE, "한 번에"),
    ({}, [568.2, -108.3, 60.0, 180.0, 180.0, 0.0], "높이"),                 # 작업대 + 60 아래
])
def test_limits_refuse_without_moving(kw, target, word):
    g, _ = guard()
    kin, post = FakeKin(HOME_LIKE, g), Posted()
    got = []
    m = mover(kin, g, post, HOME_LIKE, **kw)
    m.start(target, lambda ok, why: got.append((ok, why)))
    post.run()
    assert got[0][0] is False and word in got[0][1], got
    assert kin.moves == [] and g.owner == "speedl"


def test_ik_failure_and_workspace_refuse():
    g, _ = guard()
    kin = FakeKin(HOME_LIKE, g, ik_ok=False)
    p = plan_observe_move(OBSERVE, kin, HOME_LIKE, 34.5, ObserveMoveConfig())
    assert not p.ok and "역기구학" in p.why
    p = plan_observe_move(OBSERVE, FakeKin(HOME_LIKE), HOME_LIKE, 34.5, ObserveMoveConfig(),
                          workspace=lambda q: "반경 밖" if q[0] > 560 else "")
    assert not p.ok and "작업 공간" in p.why
    low = [500.0, 0.0, 80.0, 0.0, 180.0, 0.0]               # 낮은 곳에서 출발 → 경로 첫 샘플부터 거부
    p = plan_observe_move(OBSERVE, FakeKin(low), low, 34.5, ObserveMoveConfig())
    assert not p.ok and "경로" in p.why
    assert not plan_observe_move([1, 2, 3], FakeKin(HOME_LIKE), None, 34.5, ObserveMoveConfig()).ok


def test_not_armed_checks_only():
    g, sent = guard(armed=False)
    kin, post = FakeKin(HOME_LIKE, g), Posted()
    got = []
    m = ObserveMover(kin, g, post, ObserveMoveConfig(handoff_wait_s=0.0), 34.5, lambda: kin.cur, False,
                     sleep=lambda s: None)
    m.start(OBSERVE, lambda ok, why: got.append((ok, why)))
    post.run()
    assert got[0][0] and "검사만" in got[0][1] and kin.moves == []


# ---------------------------------------------------------------- 4 ~ 6. 미검출을 언제 부재 증거로 쓰나
INTR = Intrinsics(600.0, 600.0, 320.0, 240.0, 640, 480)


def seeded(x=500.0, y=0.0):
    tk = Tracker()
    for k in range(3):
        tk.step(0.1 * k, [Detection(x, y, 0.0, 0.0, "A", 0.9, (60.0, 50.0, 40.0))], lambda tr: Vis.VISIBLE)
    tr = next(iter(tk.tracks.values()))
    assert tr.state == TrackState.VISIBLE
    return tk, tr


def test_edge_band_track_is_unknown_not_missing():
    tk, tr = seeded()
    # 물건이 영상 왼쪽 끝에 걸리게: 카메라를 +x 로 옮김 (카메라 x = BASE x). 중심은 안쪽이지만 윤곽이 띠에 닿음
    T = look_down(674.0, 0.0, 400.0)                       # 물건 중심은 영상 u ≈ 30, 왼쪽 윤곽은 밖으로 걸침
    vis_old = render_visibility(tk, INTR, T, 0.0)                         # 이전 판정 (중심 2 px)
    vis_new = render_visibility(tk, INTR, T, 0.0, det_edge_px=10)
    assert vis_old(tr) == Vis.VISIBLE and vis_new(tr) == Vis.UNKNOWN
    l0 = tr.l
    tk.step(1.0, [], vis_new)                                             # 검출이 '가장자리' 로 뺐음
    assert tr.l == l0 and tr.state == TrackState.VISIBLE


def test_fast_frame_miss_keeps_existence_and_fast_hit_updates_with_big_noise():
    tk, tr = seeded()
    l0 = tr.l
    unk = render_visibility(tk, INTR, look_down(500, 0, 400), 0.0, unknown=True)
    tk.step(1.0, [], unk, cam_speed=300.0)
    assert tr.l == l0                                                     # 빠를 때 미검출 → 그대로
    vis = render_visibility(tk, INTR, look_down(500, 0, 400), 0.0)
    tk.step(1.1, [], vis)
    assert tr.l < l0                                                      # 멈춰서 안 보이면 줄어듦 (대조)

    def gain(speed):
        tk2, tr2 = seeded()
        x0 = tr2.s[0]
        tk2.step(1.0, [Detection(510.0, 0.0, 0.0, 0.0, "A", 0.9)], lambda t: Vis.VISIBLE, cam_speed=speed)
        return tr2.s[0] - x0, tr2.t_meas, tr2.meas_speed
    slow, fast = gain(0.0), gain(300.0)
    assert 0 < fast[0] < slow[0]                                          # 빨라도 갱신은 하되 덜 믿음
    assert fast[2] == 300.0 and slow[1] == 1.0


def test_excluded_detection_box_makes_track_unknown():
    from packing_looping.ros.observe import excluded_unknown
    tk, tr = seeded()
    T = look_down(500, 0, 400)
    vis = excluded_unknown(render_visibility(tk, INTR, T, 0.0), [(300.0, 220.0, 340.0, 260.0)], INTR, T, 0.0)
    assert vis(tr) == Vis.UNKNOWN                                          # 점수 낮음 등으로 뺀 검출 자리
    vis2 = excluded_unknown(render_visibility(tk, INTR, T, 0.0), [(0.0, 0.0, 30.0, 30.0)], INTR, T, 0.0)
    assert vis2(tr) == Vis.VISIBLE


# ---------------------------------------------------------------- 7 ~ 9. 시각 · 짝 · 자세 보간
def test_pairer_rejects_mismatched_color_depth():
    p = FramePairer(tol_s=0.02)
    assert p.add_color(10.000, "c0") is None
    assert p.add_color(10.033, "c1") is None
    c, d, st, dt = p.add_depth(10.030, "d1")
    assert (c, d, st) == ("c1", "d1", 10.030) and dt == pytest.approx(0.003)
    assert p.unpaired == 1                                                # c0 은 짝 없이 밀려남
    assert p.add_color(10.200, "c2") is None
    assert p.add_depth(10.133, "d2") is None                              # 67 ms 차 → 짝 없음
    assert p.last_dt == pytest.approx(0.067)


def test_pairer_depth_before_color_still_pairs():
    """실측(D435, aligned): 깊이가 같은 stamp 컬러보다 약 2 ms 먼저 옴 → 깊이 먼저여도 짝지어야 함."""
    p = FramePairer(tol_s=0.02)
    out = []
    for k in range(5):
        t = 10.0 + k / 15
        out.append(p.add_depth(t, f"d{k}"))
        out.append(p.add_color(t, f"c{k}"))
    pairs = [o for o in out if o is not None]
    assert [(c, d) for c, d, _, _ in pairs] == [(f"c{k}", f"d{k}") for k in range(5)]
    assert p.unpaired == 0


def test_stamp_to_monotonic_keeps_capture_time():
    # ROS now 1000.5, monotonic now 20.5, 찍은 stamp 1000.4 → 찍은 monotonic 20.4 (받은 시각 아님)
    assert stamp_to_mono(1000.4, 1000.5, 20.5) == pytest.approx(20.4)


def _ob(**kw):
    base = dict(t_cap=1.0, t_recv=1.03, dt_cd_s=0.004, posx=[500, 0, 300, 0, 180, 0], cam_v_mm_s=5.0,
                cam_w_deg_s=1.0, depth_valid=0.9)
    base.update(kw)
    return classify(Observation(**base), FrameQualityConfig())


def test_classify_quality():
    assert _ob().quality == "good"
    assert _ob(dt_cd_s=0.05).quality == "bad"                              # 컬러 · 깊이 시각 불일치
    assert _ob(dt_cd_s=None).quality == "bad"
    assert _ob(posx=None).quality == "bad"
    assert _ob(depth_valid=0.1).quality == "bad"
    assert _ob(t_recv=2.0).quality == "bad"                               # 받을 때 이미 1 s 지남
    assert _ob(cam_v_mm_s=200.0).quality == "fast"
    assert _ob(cam_w_deg_s=60.0).quality == "fast"
    assert _ob(cam_v_mm_s=None).quality == "fast"                         # 속도 모르면 미검출을 증거로 안 씀


def test_bad_frame_not_used_for_coordinates():
    tk, tr = seeded()
    perc = TrackerPerception((0, 1000, -500, 500), tk)
    x0, l0 = tr.s[0], tr.l
    ob = _ob(dt_cd_s=0.05)
    ob.T_base_cam, ob.depth = look_down(500, 0, 400), None
    ob.dets = [Detection(560.0, 0.0, 0.0, 0.0, "A", 0.9)]
    assert feed_observation(perc, ob, INTR, 0.0, 2.0) == "skipped"
    assert tr.s[0] == x0 and tr.l == l0


def test_fast_observation_via_feed_keeps_track():
    tk, tr = seeded()
    perc = TrackerPerception((0, 1000, -500, 500), tk)
    l0 = tr.l
    ob = _ob(cam_v_mm_s=250.0)
    ob.T_base_cam = look_down(500, 0, 400)
    assert feed_observation(perc, ob, INTR, 0.0, 2.0) == "fast"
    assert tr.l == l0


def test_pose_interpolated_at_capture_time_and_camera_speed_includes_rotation():
    from packing_looping.ros.real import RealObserver
    from packing_looping.hw.config import load_config
    from packing_looping.hw.vision_refine import VisionConfig
    from packing_looping.hw.camera_scan import ScanConfig
    import os
    cfg = load_config(os.path.join(os.path.dirname(__file__), "..", "config", "robot.yaml"))
    pb = PoseBuffer()
    for k in range(11):                                    # 0.02 s 마다, x 는 100 mm/s, 손목은 그대로
        pb.add(10.0 + 0.02 * k, [500.0 + 2.0 * k, 0, 300, 0, 180, 0])
    obs = RealObserver(pb, lambda bgr: [], T_TCP_CAM, VisionConfig.from_config(cfg), ScanConfig.from_config(cfg),
                       clock=lambda: 10.25)
    obs.on_frame(10.05, np.zeros((480, 640, 3), np.uint8), np.full((480, 640), 400, np.uint16), None,
                 t_recv=10.2, dt_cd_s=0.003)
    ob = obs()
    assert ob.posx[0] == pytest.approx(505.0)              # 받은 시각(10.2 → 515) 이 아니라 찍은 시각
    assert ob.cam_v_mm_s == pytest.approx(100.0, rel=0.02) and ob.quality == "good"
    assert obs() is None                                   # 같은 프레임 두 번 안 씀
    d = ob.diag()
    assert d["age_at_recv_s"] == pytest.approx(0.15) and d["dt_color_depth_s"] == pytest.approx(0.003)
    # 제자리 손목 회전: TCP 는 안 움직여도 카메라(83 mm 옆)는 움직임
    pr = PoseBuffer()
    for k in range(11):
        pr.add(k * 0.02, [500, 0, 300, 30.0 * k * 0.02, 180, 0])   # 30 °/s
    v, w, _ = camera_motion(pr, 0.1, T_TCP_CAM)
    assert w == pytest.approx(30.0, rel=0.05)
    assert v == pytest.approx(math.radians(30.0) * math.hypot(31.8, 76.7), rel=0.05)
    v2, _, why = camera_motion(PoseBuffer(), 0.1, T_TCP_CAM)
    assert v2 is None and why


def test_pose_gap_too_large_means_speed_unknown():
    pb = PoseBuffer()
    pb.add(0.0, [500, 0, 300, 0, 180, 0])
    pb.add(0.5, [520, 0, 300, 0, 180, 0])
    v, w, why = camera_motion(pb, 0.25, T_TCP_CAM)
    assert v is None and "간격" in why


# ---------------------------------------------------------------- 10. 집기 직전 확인
class KinBot:
    def __init__(self):
        self.p, self.y, self.v = np.array([300.0, 0.0, 250.0]), 0.0, np.zeros(4)

    def tcp(self):
        return self.p.copy()

    def yaw(self):
        return self.y

    def speedl(self, v, t):
        self.v = np.asarray(v, float)

    def gripper_close(self):
        return True, 50.0

    def gripper_open(self, w):
        pass


def _pick_exec(fresh, **cfg):
    from packing_looping.planning.bin_packing import Box, GripperSpec, Item, PackingConfig
    from packing_looping.planning.plan import make_plan, pack
    rb = KinBot()
    ex = SkillExecutor(rb, 0.0, SkillConfig(precheck=True, precheck_timeout_s=1.0, **cfg))
    ex.target = lambda tid: (320.0, 0.0, 50.0, 0.0, 0.0)
    ex.fresh = fresh
    r = pack([Item("A#1", "A", (66.0, 52.0, 50.0), weight_g=100)], [Box("L", (340.0, 250.0, 210.0))],
             GripperSpec(), PackingConfig())
    ex.load(make_plan(r, 1, (450.0, -100.0, 0.0), GripperSpec()))
    t, dt, segs = 0.0, 0.02, []
    while t < 15.0 and ex.busy:
        ex.tick(t, dt)
        rb.p += rb.v[:3] * dt
        rb.y += rb.v[3] * dt
        segs.append((t, ex.seg, ex.cur.kind if ex.cur else None, rb.p[2]))
        t += dt
        if ex.outcomes:
            break
    return ex, segs


def test_precheck_without_new_frame_never_descends():
    ex, segs = _pick_exec(lambda tid, since: None, precheck_no_frame_go=False)
    assert ex.outcomes and ex.outcomes[0].result == "ABORTED"
    assert ex.outcomes[0].data["why"] == "PRECHECK_NO_FRAME"
    assert "DESCEND" not in {s for _, s, k, _ in segs if k == "pick"}
    assert min(z for *_, z in segs) > 200.0                               # 접근 높이 아래로 안 내려감


def test_precheck_big_shift_aborts_small_shift_updates_target():
    ex, segs = _pick_exec(lambda tid, since: (380.0, 0.0, 50.0, 0.0, 0.0))
    assert ex.outcomes[0].data["why"] == "PRECHECK_MOVED"
    seen = []

    def fresh(tid, since):
        seen.append(since)
        return (325.0, 2.0, 50.0, 0.0, 0.0)
    ex, segs = _pick_exec(fresh)
    pick_segs = [s for _, s, k, _ in segs if k == "pick"]
    assert "CHECK" in pick_segs and "DESCEND" in pick_segs
    t_check = next(t for t, s, k, _ in segs if s == "CHECK")
    assert seen[0] == pytest.approx(t_check + SkillConfig().precheck_settle_s, abs=0.03)   # settle 뒤 관측만


def test_perception_fresh_requires_new_slow_measurement():
    tk, tr = seeded()
    perc = TrackerPerception((0, 1000, -500, 500), tk)
    assert perc.fresh(tr.id, since=0.15, table_z=0.0) is not None          # 0.2 에 멈춰서 봄
    assert perc.fresh(tr.id, since=0.5, table_z=0.0) is None               # 그 뒤 관측 없음 → 옛 값 재사용 안 함
    tk.step(1.0, [Detection(500.0, 0.0, 0.0, 0.0, "A", 0.9)], lambda t: Vis.VISIBLE, cam_speed=200.0)
    assert perc.fresh(tr.id, since=0.5, table_z=0.0) is None               # 빠를 때 관측은 확인으로 안 씀
    tk.step(1.2, [], lambda t: Vis.UNKNOWN)
    assert perc.fresh(tr.id, since=1.1, table_z=0.0) is None               # 예측만 된 시각은 새 관측 아님


def test_skill_motion_go_pose_uses_mover_and_stop_cancels_with_move_stop():
    from packing_looping.adapters import PackingPlanner, Product, SkillMotion
    from packing_looping.fakes import KinSim
    sim = KinSim({})
    m = SkillMotion(sim, 0.0, PackingPlanner({"cup": Product((60, 50, 40), 100)}, [], (0, 0, 0)),
                    TrackerPerception((-500, 500, -500, 500)))
    got = []
    assert m.mover is None
    m.go_pose(OBSERVE, lambda ok, why: got.append((ok, why)))
    assert got[-1][0] is False and "관찰 이동기 없음" in got[-1][1]     # 시뮬: movejx 경로 없음 → 조용히 무시 안 함
    g, sent = guard()
    block = threading.Event()
    kin, post = FakeKin(HOME_LIKE, g, block), Posted()
    m.mover = mover(kin, g, post, HOME_LIKE)
    m.go_pose(OBSERVE, lambda ok, why: got.append((ok, why)))
    t_end = time.monotonic() + 2
    while m.mover.state != "moving" and time.monotonic() < t_end:
        time.sleep(0.005)
    m.idle(0.0, 0.02)                                                    # movejx 중 틱: speedl 안 냄
    assert sim.v[:3].tolist() == [0.0, 0.0, 0.0]
    m.stop()                                                             # 정지 → move_stop, 바로 실패 알림
    assert kin.stops == 1 and got[-1] == (False, "정지")
    post.run()                                                           # 늦게 온 movejx 결과는 무시
    assert len(got) == 2


# ---------------------------------------------------------------- 12-02 실물 회귀: 검출 객체 필드는 bbox
def _vdet(conf, bbox):
    from packing_looping.hw.camera_scan import Detection as VDet
    return VDet("Diget", conf, np.zeros((480, 640), bool), bbox)


def test_excluded_boxes_use_real_detection_bbox():
    """실물 12-02: 뺀 검출 상자를 d.box 로 읽어 매 프레임 AttributeError → 추적기에 아무것도 안 들어가 PERCEIVE 에 멈춤."""
    from types import SimpleNamespace
    from packing_looping.ros.observe import to_pack_detections
    scfg = SimpleNamespace(conf_min=0.6, edge_margin_px=10)
    excluded = []
    out, notes = to_pack_detections([_vdet(0.3, (100, 100, 200, 200)), _vdet(0.9, (300, 380, 420, 479))],
                                    np.ones((480, 640)), None, [0.0] * 6, None, scfg, excluded=excluded)
    assert out == [] and excluded == [(100.0, 100.0, 200.0, 200.0), (300.0, 380.0, 420.0, 479.0)]


def test_real_observer_bad_frame_keeps_raw_boxes_as_excluded():
    from packing_looping.ros.real import RealObserver
    poses = PoseBuffer()
    for k in range(10):
        poses.add(9.6 + 0.05 * k, [500.0, 0.0, 300.0, 0.0, 180.0, 0.0])
    raw = [_vdet(0.9, (300, 380, 420, 479))]
    ob_ = RealObserver(poses, lambda bgr: raw, np.eye(4), None, None, clock=lambda: 10.1)
    ob_.on_frame(10.0, np.zeros((480, 640, 3), np.uint8), np.ones((480, 640)), None, t_recv=10.05, dt_cd_s=0.1)
    ob = ob_()
    assert ob.quality == "bad" and ob.excluded_px == [(300.0, 380.0, 420.0, 479.0)]


def test_precheck_without_new_frame_keeps_chosen_target():
    """12-02 실물: 접근점에서 물체가 화면 끝에 걸려 새 관측이 안 됨 → 다시 찾기 ↔ 접근 왕복.
    정한 대상 트랙이 살아 있으면 그 위치로 그대로 내려감."""
    ex, segs = _pick_exec(lambda tid, since: None)
    pick = [s for _, s, k, _ in segs if k == "pick"]
    assert "CHECK" in pick and "DESCEND" in pick
    assert not any(o.data.get("why") == "PRECHECK_NO_FRAME" for o in ex.outcomes)


# ---------------------------------------------------------------- 12-02 끝까지 집기: 낮은 곳에서는 먼저 올라감
class FakeMover:
    def __init__(self):
        self.started, self.cancels, self.fin = [], [], None

    def start(self, posx, fin):
        self.started.append(list(posx))
        self.fin = fin
        return True

    def cancel(self, why):
        self.cancels.append(why)


def _low_motion():
    from packing_looping.adapters import PackingPlanner, Product, SkillMotion
    from packing_looping.fakes import KinSim
    sim = KinSim({}, tcp=(500.0, 0.0, 30.0))                             # 정지 뒤 작업대 바로 위 (12-02: 손끝 68)
    m = SkillMotion(sim, 0.0, PackingPlanner({"cup": Product((60, 50, 40), 100)}, [], (0, 0, 0)),
                    TrackerPerception((-500, 500, -500, 500)))
    m.mover = FakeMover()
    return sim, m


def _run_idle(sim, m, until, t_max=10.0, dt=0.02):
    t = 0.0
    while not until() and t < t_max:
        m.idle(t, dt)
        sim.p += sim.v[:3] * dt
        t += dt
    return t


def test_go_pose_from_low_rises_first_then_moves():
    """12-02 실물: 정지 뒤 손끝 68 mm → 관찰 이동이 '작업대 + 60 아래' 로 전부 거부 → 먼저 수직 상승."""
    sim, m = _low_motion()
    got = []
    m.go_pose(OBSERVE, lambda ok, why: got.append((ok, why)))
    assert m.mover.started == []                                         # 낮은 곳에서는 movejx 를 바로 안 부름
    _run_idle(sim, m, lambda: m.mover.started)
    assert m.mover.started == [OBSERVE]
    assert sim.p[2] >= 60.0                                              # 기준 위로 올라옴
    assert abs(sim.p[0] - 500.0) < 5.0 and abs(sim.p[1]) < 5.0           # 수직으로
    m.mover.fin(True, "도착")
    assert got == [(True, "도착")]


def test_go_pose_rise_cancelled_by_stop():
    sim, m = _low_motion()
    got = []
    m.go_pose(OBSERVE, lambda ok, why: got.append((ok, why)))
    _run_idle(sim, m, lambda: sim.p[2] > 40.0)
    m.stop()
    _run_idle(sim, m, lambda: False, t_max=1.0)
    assert m.mover.started == []
    assert len(got) == 1 and got[0][0] is False


def test_go_pose_from_high_moves_directly():
    sim, m = _low_motion()
    sim.p[2] = 250.0
    m.go_pose(OBSERVE, lambda ok, why: None)
    assert m.mover.started == [OBSERVE]


# ---------------------------------------------------------------- 12-02 실물: J6 크게 돌기 · 묵은 자세로 '도착'
class JointKin(FakeKin):
    def movej(self, posj, vel, acc):
        self.moves.append(("movej", list(posj)))
        self.cur = self.fkin(posj)
        return True


def test_j6_wraps_to_same_pose_with_less_turn_and_uses_movej():
    start = [500.0, 0.0, 400.0, 0.0, 180.0, 200.0]          # 모형 J6 = C = 200°
    tgt = [568.2, -108.3, 287.6, 0.0, 180.0, -64.0]         # 그대로면 264° → J6 = 296° 로 같은 자세, 96° 만 돎
    p = plan_observe_move(tgt, JointKin(start), start, 34.5, ObserveMoveConfig())
    assert p.ok and p.joint and p.q1[5] == 296.0, p
    g, _ = guard()
    kin, post = JointKin(start, g), Posted()
    got = []
    mover(kin, g, post, start).start(tgt, lambda ok, why: got.append((ok, why)))
    post.run()
    assert kin.moves[0][0] == "movej"                       # movejx 는 관절을 못 고름
    assert got[0][0] is True and "J6" in got[0][1], got     # 모형 fkin: C = 296 (= −64 와 같은 방향) → 회전 오차 0


def test_arrival_needs_fresh_pose_after_move():
    g, _ = guard()
    kin, post = FakeKin(HOME_LIKE, g), Posted()
    got = []
    stale = time.monotonic() - 9.0                          # 이동 내내 자세가 안 옴
    m = ObserveMover(kin, g, post, ObserveMoveConfig(handoff_wait_s=0.0, fresh_pose_s=0.2), 34.5,
                     lambda: HOME_LIKE, True, sleep=time.sleep, pose_t=lambda: stale)
    m.start(OBSERVE, lambda ok, why: got.append((ok, why)))
    post.run()
    assert got[0][0] is False and "자세" in got[0][1], got
    got.clear()
    kin2, post2 = FakeKin(HOME_LIKE, g), Posted()
    m2 = ObserveMover(kin2, g, post2, ObserveMoveConfig(handoff_wait_s=0.0), 34.5, lambda: HOME_LIKE, True,
                      sleep=lambda s: None, pose_t=lambda: time.monotonic() + 1.0)   # 새 자세지만 목표와 멂
    m2.start(OBSERVE, lambda ok, why: got.append((ok, why)))
    post2.run()
    assert got[0][0] is False and "도착 확인 실패" in got[0][1], got

"""실시간 구조 (2026-12-01): 사건 우선 · 늦은 옛 결과 버림 · 새 관측 기다림 · 속도 벡터 다듬기 · 관측 나이 정지."""
import math
import threading
import time

import numpy as np

from packing_looping.contracts import Ev, Event, Mode, ModeCmd, Plan, PlanStep, Scene, Stage, Track
from packing_looping.fakes import FakeMotion, FakePerception, FakePlanner, FakeVerifier, FakeWorld
from packing_looping.jobs import ThreadRunner
from packing_looping.motion.vector import ShapedRobot, ShaperConfig, VelocityShaper
from packing_looping.ros.bus import RosBus
from packing_looping.system import System, SystemConfig
from packing_looping.workers import MotionWorker, PerceptionWorker, PlannerWorker


def make():
    w = FakeWorld()
    w.add("t1", "cup", (100, 0, 0))
    w.add("t2", "cup", (100, 100, 0))
    m = FakeMotion(w)
    return System(FakePerception(w), FakePlanner(), m, FakeVerifier()), w, m


def start(s, items=None):
    s.order(items or {"cup": 2})
    s.run(lambda x: x.conductor.stage == Stage.WAIT_CONFIRM, 2)
    s.send(Ev.CONFIRM)


# ------------------------------------------------------------------ 사건 우선 (RosBus)
def test_pump_runs_critical_first_and_coalesces_duplicates():
    bus, got = RosBus(lambda: 0.0), []
    for k in (Ev.ORDER, Ev.CONFIRM, Ev.SAFETY_STOP, Ev.PAUSE):
        bus.subscribe(k, lambda ev: got.append(ev.kind))
    bus.post(Ev.ORDER, {"items": {}}, "o1")
    bus.post(Ev.CONFIRM)
    bus.post(Ev.CONFIRM)                                  # 두 번 눌러도 한 번
    bus.post(Ev.PAUSE)
    bus.post(Ev.SAFETY_STOP)
    bus.post(Ev.PAUSE)
    bus.pump()
    assert got[:2] == [Ev.PAUSE, Ev.SAFETY_STOP]          # 중요 사건 먼저 (서로 순서 유지, 중복 일시 정지는 하나)
    assert got[2:] == [Ev.ORDER, Ev.CONFIRM]


def test_pump_drops_oldest_backlog_but_never_safety_or_results():
    bus, got, ran = RosBus(lambda: 0.0, max_keep=3), [], []
    for k in (Ev.ORDER, Ev.SAFETY_STOP, Ev.CANCEL):
        bus.subscribe(k, lambda ev: got.append((ev.kind, ev.order_id)))
    bus.post(Ev.SAFETY_STOP)
    for i in range(10):
        bus.post(Ev.ORDER, {}, f"o{i}")
    bus.post_fn(lambda: ran.append("plan result"))
    bus.post(Ev.CANCEL)
    bus.pump()
    assert got[0] == (Ev.SAFETY_STOP, "") and (Ev.CANCEL, "") in got
    assert [o for k, o in got if k == Ev.ORDER] == ["o7", "o8", "o9"] and len(bus.dropped) == 7
    assert ran == ["plan result"]


# ------------------------------------------------------------------ 늦게 온 옛 계획 결과
class HeldRunner:
    """작업을 쥐고 있다가 원하는 순서로 끝내 봄."""

    def __init__(self):
        self.jobs = []

    def submit(self, fn, done):
        self.jobs.append((fn, done))

    def finish(self, i):
        fn, done = self.jobs[i]
        done(fn())


def test_late_old_plan_result_is_not_applied():
    from packing_looping.bus import InProcBus
    bus, runner, got = InProcBus(), HeldRunner(), []
    w = FakeWorld()
    w.add("t1", "cup", (100, 0, 0))
    pw = PlannerWorker(bus, FakePlanner(), lambda: 0.0, runner)
    bus.subscribe(Ev.PLAN_READY, lambda ev: got.append(ev.data.version))
    bus.publish(Ev.SCENE_READY, Event(Ev.SCENE_READY, 0.0, "o1", 1, w.scene(0.0)))
    for v in (1, 2):
        bus.publish(Ev.PLAN_REQ, Event(Ev.PLAN_REQ, 0.0, "o1", v, {"remaining": [("cup#1", "cup")], "fixed": []}))
    runner.finish(1)                                      # 새 것이 먼저 끝남
    runner.finish(0)                                      # 옛 것이 늦게 옴 → 버림
    assert got == [2] and pw.dropped == [("o1", 1)]


def test_thread_runner_delivers_on_control_thread_via_pump():
    bus = RosBus(lambda: 0.0)
    runner, done, threads = ThreadRunner(bus.post_fn), [], []
    runner.submit(lambda: (time.sleep(0.05), threading.current_thread().name)[1],
                  lambda r: (done.append(r), threads.append(threading.current_thread().name)))
    end = time.monotonic() + 2
    while not done and time.monotonic() < end:
        bus.pump()                                        # 지휘 스레드 (여기서는 시험 스레드)
        time.sleep(0.01)
    runner.close()
    assert done and "packing_looping-plan" in done[0]     # 계산은 작업 스레드에서
    assert threads == [threading.current_thread().name]   # 적용은 pump 를 부른 스레드에서


def test_system_with_thread_runner_completes_order():
    bus = RosBus(lambda: 0.0)
    w = FakeWorld()
    w.add("t1", "cup", (100, 0, 0))
    runner = ThreadRunner(bus.post_fn)
    s = System(FakePerception(w), FakePlanner(), FakeMotion(w), FakeVerifier(), bus=bus, runner=runner)
    bus.clock = s.clock
    s.order({"cup": 1})
    end = time.monotonic() + 5
    while s.conductor.stage != Stage.WAIT_CONFIRM and time.monotonic() < end:
        bus.pump()
        s.tick()
    s.send(Ev.CONFIRM)
    while s.conductor.stage not in (Stage.DONE, Stage.FAILED) and time.monotonic() < end:
        bus.pump()
        s.tick()
    runner.close()
    assert s.conductor.stage == Stage.DONE


# ------------------------------------------------------------------ 새 관측 기다림
def test_reobserve_waits_for_scene_after_request():
    from packing_looping.bus import InProcBus
    bus, now, got = InProcBus(), [10.0], []
    scene = [Scene(9.0, (Track("t1", "cup", (0, 0, 0)),))]

    class P:
        def latest(self, t):
            return scene[0]

        def observe(self, t):
            return scene[0]

    pw = PerceptionWorker(bus, P(), lambda: now[0], settle_s=0.3, timeout_s=2.0)
    bus.subscribe(Ev.SCENE_READY, lambda ev: got.append(("ready", ev.data.t)))
    bus.subscribe(Ev.SCENE_STALE, lambda ev: got.append(("stale", ev.data)))
    bus.publish(Ev.PERCEIVE_REQ, Event(Ev.PERCEIVE_REQ, 10.0, "o1", 1))
    assert got == []                                       # 요청 전 장면(캐시)은 돌려주지 않음
    now[0], scene[0] = 10.2, Scene(10.2, ())
    pw.tick()
    assert got == []                                       # settle 전
    now[0], scene[0] = 10.35, Scene(10.35, ())
    pw.tick()
    assert got == [("ready", 10.35)]
    bus.publish(Ev.PERCEIVE_REQ, Event(Ev.PERCEIVE_REQ, 11.0, "o1", 1))
    now[0] = 13.5
    pw.tick()
    assert got[-1][0] == "stale"


def test_track_lost_pauses_reobserves_and_replans():
    s, w, m = make()
    start(s)
    s.run(lambda x: x.clock.t > 0.15)
    del w.tracks["t1"]                                     # 집으러 가던 대상 트랙 잃음
    w.add("t1b", "cup", (160, 0, 0))                       # 다른 자리에 같은 물건
    assert s.run() == Stage.DONE
    st = s.stages()
    assert "REOBSERVE" in st and "REPLAN" in st and s.conductor.version >= 2


# ------------------------------------------------------------------ 속도 벡터 다듬기
def test_shaper_limits_change_rate_and_speed():
    sh = VelocityShaper(ShaperConfig(a_lin=300.0, a_stop=600.0, v_max=250.0))
    v = sh.shape([1000.0, 0, 0, 0], 0.02)
    assert math.isclose(v[0], 6.0)                        # 300 mm/s² × 0.02 s
    for _ in range(200):
        v = sh.shape([1000.0, 0, 0, 0], 0.02)
    assert math.isclose(v[0], 250.0)                      # 상한
    v = sh.shape([0, 0, 0, 0], 0.02, stopping=True)
    assert math.isclose(v[0], 238.0)                      # 정지 감속 600 mm/s²
    assert np.allclose(sh.halt(), 0)


class Rec:
    def __init__(self):
        self.sent = []

    def speedl(self, v, t):
        self.sent.append(np.asarray(v, float))


def test_shaped_robot_coasts_to_zero_and_sends_zero():
    r = Rec()
    out = ShapedRobot(r, VelocityShaper(ShaperConfig(a_stop=600.0)))
    out.dt = 0.02
    for _ in range(100):
        out.speedl(np.array([0, 0, -60.0, 0.5]), 0.1)
    n = 0
    while not out.coast_to_zero(0.02, 0.1):
        n += 1
        assert n < 100
    assert np.allclose(r.sent[-1], 0) and n <= 8          # 60 mm/s 를 600 mm/s² 로 ≈ 0.1 s


def test_sim_robot_stops_after_pause_instead_of_drifting():
    from test_parts import go, make as make_parts
    s, sim, *_ = make_parts()
    go(s, {"A": 1})
    s.run(lambda x: x.clock.t > 3.0)
    assert np.linalg.norm(sim.v[:3]) > 1.0                 # 움직이는 중
    s.send(Ev.PAUSE)
    s.run(t_max=0.5)
    p0 = sim.p.copy()
    s.run(t_max=1.0)
    assert np.allclose(sim.v, 0) and np.linalg.norm(sim.p - p0) < 1e-6   # 전에는 마지막 속도로 계속 움직였음


def test_wrist_rotation_obeys_gate():
    from packing_looping.motion.skills import SkillExecutor
    r = Rec()
    ex = SkillExecutor(r, 0.0)
    ex.scale = 0.0
    out = ex._send(np.array([10.0, 0, 0, 0.8]))
    assert np.allclose(out, 0)


# ------------------------------------------------------------------ 관측 나이 · 새 목표
def test_motion_stops_when_observation_is_old_even_with_continue():
    from packing_looping.bus import InProcBus
    bus, now = InProcBus(), [5.0]
    w = FakeWorld()
    w.add("t1", "cup", (100, 0, 0))

    class Old:
        def latest(self, t):
            return Scene(4.0, ())                          # 1 s 전 장면

        def observe(self, t):
            return Scene(4.0, ())

    m = FakeMotion(w)
    mw = MotionWorker(bus, m, lambda: now[0], Old(), obs_stale_s=0.5)
    step = PlanStep("cup#1", "t1", "pick_place", (500, 0, 0), (100, 0, 0))
    bus.publish(Ev.EXEC_STEP, Event(Ev.EXEC_STEP, 5.0, "o1", 1, step))
    mw.gate.update(ModeCmd(Mode.CONTINUE, 1.0, "o1", 1, 5.0, 0.3, seq=1))
    mw.tick(0.02)
    assert m.speeds == [0.0] and "관측 오래됨" in mw.last_gate.why


def test_new_step_stops_previous_before_starting():
    from packing_looping.bus import InProcBus
    bus = InProcBus()
    calls = []

    class M:
        def start(self, step):
            calls.append(("start", step.item_id))

        def stop(self):
            calls.append(("stop",))

        def step(self, now, dt, gate):
            return None

    MotionWorker(bus, M(), lambda: 0.0)
    for i in ("a", "b"):
        bus.publish(Ev.EXEC_STEP, Event(Ev.EXEC_STEP, 0.0, "o1", 1, PlanStep(i, "t", "pick_place", (0, 0, 0))))
    assert calls == [("start", "a"), ("stop",), ("start", "b")]


def test_safety_stop_halts_without_ramp():
    from test_parts import go, make as make_parts
    s, sim, *_ = make_parts()
    go(s, {"A": 1})
    s.run(lambda x: x.clock.t > 3.0)
    s.send(Ev.SAFETY_STOP, "버튼")
    assert np.allclose(sim.v, 0)                           # 같은 틱에 바로 0
    s.run(t_max=1.0)
    assert np.allclose(sim.v, 0) and s.conductor.stage == Stage.SAFETY_STOP


def test_motion_keeps_going_when_camera_blind_near_box_floor():
    """12-04 실물: 놓기 하강 중 상자 바닥 가까이 '깊이 부족' 으로 장면이 오래됨 → 동작 쪽이 0 으로 막고 감시는 '내려가는 중'
    이라 계속 → 3.8 mm 남기고 1 분 넘게 멈춤. 하강 뒤 구간(camera_blind)은 관측 나이 검사를 빼야 한다."""
    from packing_looping.bus import InProcBus
    bus, now = InProcBus(), [5.0]
    w = FakeWorld()
    w.add("t1", "cup", (100, 0, 0))

    class Old:
        def latest(self, t):
            return Scene(4.0, ())

    m = FakeMotion(w)
    m.camera_blind = lambda: True
    mw = MotionWorker(bus, m, lambda: now[0], Old(), obs_stale_s=0.5)
    step = PlanStep("cup#1", "t1", "pick_place", (500, 0, 0), (100, 0, 0))
    bus.publish(Ev.EXEC_STEP, Event(Ev.EXEC_STEP, 5.0, "o1", 1, step))
    mw.gate.update(ModeCmd(Mode.CONTINUE, 1.0, "o1", 1, 5.0, 0.3, seq=1))
    mw.tick(0.02)
    assert m.speeds == [1.0]


def test_monitor_does_not_pause_on_stale_scene_while_camera_blind():
    """12-04 실물: 마이쮸 놓기 하강 3 mm 앞 '깊이 부족' → 감시 '관측 공백' (하강 표시는 집기 때만, 재개로 꺼짐)
    → 재관측이 새 프레임을 끝없이 기다림. 동작이 카메라 못 보는 구간이면 감시도 카메라 판정 안 함."""
    from dataclasses import replace as _replace

    from packing_looping.contracts import Mode, Scene, Stage
    from packing_looping.judge import Judge
    from packing_looping.bus import InProcBus
    from packing_looping.monitor import Monitor

    class _P:
        def latest(self, now):
            return Scene(0.0, ())                                  # 10 s 묵은 장면

    bus, blind = InProcBus(), [True]
    m = Monitor(bus, _P(), Judge(), lambda: 10.0)
    m.ctx = _replace(m.ctx, stage=Stage.EXECUTE)
    m.camera_blind = lambda: blind[0]
    m.tick()
    assert m.last.mode == Mode.CONTINUE
    blind[0], m._next = False, 0.0                                 # 위로 빠진 뒤에는 다시 관측 공백으로 멈춤
    m.tick()
    assert m.last.mode == Mode.PAUSE_AND_OBSERVE and "관측 공백" in m.last.reason

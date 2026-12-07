"""부품 시험: 게이트(데드맨) · 판정 히스테리시스 · 지휘의 옛 사건 거르기 · 버스 순서."""
from packing_looping.bus import InProcBus
from packing_looping.conductor import Conductor
from packing_looping.contracts import (Ev, Event, Mode, ModeCmd, Outcome, Plan, PlanStep, Scene, Stage, Track)
from packing_looping.gate import MotionGate
from packing_looping.judge import Judge, JudgeConfig, JudgeCtx


# ------------------------------------------------------------------ 게이트
def cmd(mode, t=0.0, ver=1, speed=1.0, seq=1):
    return ModeCmd(mode, speed, "o1", ver, t, 0.3, seq=seq)


def test_gate_stops_without_fresh_command():
    g = MotionGate()
    g.set_plan("o1", 1)
    assert g.effective(0.0).speed == 0.0                       # 명령 없음
    g.update(cmd(Mode.CONTINUE, t=0.0))
    assert g.effective(0.2).speed == 1.0
    assert g.effective(0.5).speed == 0.0                       # 만료 (감시 루프가 죽은 경우)


def test_gate_rejects_old_plan_version_and_clamps_slow():
    g = MotionGate()
    g.set_plan("o1", 2)
    g.update(cmd(Mode.CONTINUE, ver=1))
    assert g.effective(0.0).speed == 0.0
    g.update(cmd(Mode.SLOW, ver=2, speed=1.7, seq=2))
    assert g.effective(0.0).speed == 1.0


def test_gate_safety_latch_only_by_events():
    g = MotionGate()
    g.set_plan("o1", 1)
    g.latch_safety()
    g.update(cmd(Mode.CONTINUE))
    assert g.effective(0.0).speed == 0.0
    g.release_safety()
    g.update(cmd(Mode.SAFETY_STOP, seq=2))                     # 주기 명령은 래치를 걸지 않음
    g.release_safety()
    g.update(cmd(Mode.CONTINUE, seq=3))
    assert g.effective(0.0).speed == 1.0


# ------------------------------------------------------------------ 판정
STEP = PlanStep("cup#1", "t1", "pick_place", (500, 0, 0), (100, 0, 0))
CTX = JudgeCtx(stage=Stage.EXECUTE, step=STEP)


def scene(x, t=0.0, conf=1.0):
    return Scene(t, (Track("t1", "cup", (x, 0, 0), conf=conf, t=t),))


def test_judge_rules():
    j = JudgeConfig()
    from packing_looping.judge import assess
    assert assess(None, 0, CTX, j).mode == Mode.PAUSE_AND_OBSERVE
    assert assess(scene(100, t=0), 1.0, CTX, j).mode == Mode.PAUSE_AND_OBSERVE      # 오래된 장면
    assert assess(scene(100), 0, CTX, j).mode == Mode.CONTINUE
    assert assess(scene(120), 0, CTX, j).mode == Mode.SLOW
    assert assess(scene(160), 0, CTX, j).mode == Mode.PAUSE_AND_OBSERVE
    assert assess(scene(100, conf=0.2), 0, CTX, j).mode == Mode.PAUSE_AND_OBSERVE
    assert assess(Scene(0), 0, CTX, j).mode == Mode.PAUSE_AND_OBSERVE                # 대상 안 보임


def test_judge_hysteresis_up_fast_down_slow():
    jd = Judge(JudgeConfig(hold_s=0.5))
    assert jd.step(scene(120, 0.0), 0.0, CTX).mode == Mode.SLOW
    assert jd.step(scene(100, 0.1), 0.1, CTX).mode == Mode.SLOW         # 아직 유지
    assert jd.step(scene(100, 0.4), 0.4, CTX).mode == Mode.SLOW
    assert jd.step(scene(100, 0.6), 0.6, CTX).mode == Mode.CONTINUE     # hold_s 지남
    assert jd.step(scene(160, 0.7), 0.7, CTX).mode == Mode.PAUSE_AND_OBSERVE   # 올라갈 땐 즉시


# ------------------------------------------------------------------ 지휘: 옛 사건
def test_conductor_ignores_stale_step_done():
    bus, t = InProcBus(), [0.0]
    c = Conductor(bus, lambda: t[0])
    sent = []
    bus.subscribe(Ev.PERCEIVE_REQ, lambda ev: bus.publish(Ev.SCENE_READY, Event(Ev.SCENE_READY, 0, ev.order_id, 0, Scene(0))))
    bus.subscribe(Ev.EXEC_STEP, sent.append)
    bus.publish(Ev.ORDER, Event(Ev.ORDER, 0, "o1", 0, {"items": {"cup": 1}}))
    assert c.stage == Stage.PLAN and c.version == 1
    plan = Plan("o1", 1, "B", (STEP,))
    bus.publish(Ev.PLAN_READY, Event(Ev.PLAN_READY, 0, "o1", 1, plan))
    bus.publish(Ev.CONFIRM, Event(Ev.CONFIRM, 0, "o1"))
    assert c.stage == Stage.EXECUTE and len(sent) == 1
    bus.publish(Ev.STEP_DONE, Event(Ev.STEP_DONE, 0, "o1", 0, Outcome(STEP, True)))   # 버전 틀림
    bus.publish(Ev.STEP_DONE, Event(Ev.STEP_DONE, 0, "o2", 1, Outcome(STEP, True)))   # 주문 틀림
    assert c.stage == Stage.EXECUTE and len(c.ignored) == 2
    bus.publish(Ev.PLAN_READY, Event(Ev.PLAN_READY, 0, "o1", 1, plan))                # 단계 틀림
    assert c.stage == Stage.EXECUTE


# ------------------------------------------------------------------ 버스
def test_bus_fifo_without_reentry():
    bus, order = InProcBus(), []
    bus.subscribe("a", lambda m: (order.append("a1"), bus.publish("b", None), order.append("a2")))
    bus.subscribe("b", lambda m: order.append("b"))
    bus.publish("a", None)
    assert order == ["a1", "a2", "b"]


def test_left_behind_counts_table_level_same_product_under_gripper():
    """들어 올린 뒤 집은 자리: 든 물건 근처라 추적기에서 뺀 검출 중 작업대 위(바닥 낮음) · 같은 물건만 센다."""
    from packing_looping.adapters import TrackerPerception
    from packing_looping.world.track import Detection
    held = [(100.0, 0.0)]
    p = TrackerPerception((0, 500, -300, 300), held_xy=lambda: held[0])
    for i in range(4):
        p.feed(1.0 + 0.1 * i, [Detection(103.0, 2.0, 0.0, 0.0, "jelly_red"),       # 작업대 위에 그대로
                               Detection(100.0, 0.0, 0.0, 170.0, "jelly_red"),     # 든 물건 (손끝 높이)
                               Detection(105.0, 0.0, 0.0, 0.0, "oreo")])            # 다른 물건
    assert p.left_behind("jelly_red", (100.0, 0.0), window_s=1.0) == 4
    assert p.left_behind("jelly_red", (200.0, 0.0)) == 0          # 다른 자리
    assert p.left_behind("jelly_red", (100.0, 0.0), window_s=0.15) == 0   # 2 장뿐 → 오검출로 봄
    held[0] = None
    p.feed(2.0, [Detection(103.0, 2.0, 0.0, 0.0, "jelly_red")])
    assert p.left_behind("jelly_red", (100.0, 0.0), window_s=0.5) == 0    # 빈손일 땐 안 모음


def test_grasp_width_check_passes_real_reading():
    """12-02 실물: 오레오(짧은 변 52)를 잡으면 읽은 폭 61.5 → 통과해야 함."""
    from packing_looping.adapters import TrackVerifier
    st = PlanStep("OREO_original#1", "T1", "pick_place", (0.0, 0.0, 0.0))
    assert TrackVerifier().verify_grasp(st, 61.5, [52.0, 220.0], None)[0]
    assert not TrackVerifier().verify_grasp(st, 75.0, [52.0, 220.0], None)[0]

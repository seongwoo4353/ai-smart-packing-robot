"""골격 시험: 정상 흐름 + 설계 3장 예외 + 안전 · 취소 · 재현성. 전부 가짜 구현 위에서 이벤트 흐름만 본다."""
from packing_looping.contracts import Ev, Stage
from packing_looping.conductor import ConductorConfig
from packing_looping.fakes import FakeMotion, FakePerception, FakePlanner, FakeVerifier, FakeWorld
from packing_looping.system import System, SystemConfig


def make(cfg: SystemConfig = SystemConfig()):
    w = FakeWorld()
    w.add("t1", "cup", (100, 0, 0))
    w.add("t2", "cup", (100, 100, 0))
    w.add("t3", "box", (200, 50, 0))
    m, v = FakeMotion(w), FakeVerifier()
    s = System(FakePerception(w), FakePlanner(), m, v, cfg)
    return s, w, m, v


def start(s: System, items=None):
    s.order(items or {"cup": 2})
    assert s.run(lambda x: x.conductor.stage == Stage.WAIT_CONFIRM, 1) == Stage.WAIT_CONFIRM
    s.send(Ev.CONFIRM)
    assert s.conductor.stage == Stage.EXECUTE


def step_running(item: str):
    return lambda s: s.conductor.stage == Stage.EXECUTE and s.conductor.plan.steps[s.conductor.idx].item_id == item


# ------------------------------------------------------------------ 정상
def test_normal_order_completes():
    s, w, m, _ = make()
    start(s)
    assert s.run() == Stage.DONE
    assert s.stages() == ["PERCEIVE", "PLAN", "WAIT_CONFIRM", "EXECUTE", "VERIFY", "EXECUTE", "VERIFY", "DONE"]
    assert set(s.conductor.placed) == {"cup#1", "cup#2"}
    assert s.conductor.ignored == []


def test_nothing_moves_before_confirm():
    s, _, m, _ = make()
    s.order({"cup": 1})
    s.run(t_max=2)
    assert s.conductor.stage == Stage.WAIT_CONFIRM and m.speeds == []


def test_cancel_while_waiting_confirm():
    s, *_ = make()
    s.order({"cup": 1})
    s.run(t_max=0.5)
    s.send(Ev.CANCEL)
    assert s.conductor.stage == Stage.CANCELLED


# ------------------------------------------------------------------ 3장 예외
def test_small_shift_slows_without_stopping():
    s, w, m, _ = make()
    start(s)
    s.run(lambda x: x.clock.t > 0.1)          # 잡으러 가는 중 (가짜 동작은 0.4 에서 집음)
    w.move("t1", dx=20)                        # 10 < 20 < 40 mm → SLOW
    assert s.run() == Stage.DONE
    assert 0.3 in m.speeds
    assert "REOBSERVE" not in s.stages()


def test_large_shift_pauses_and_replans():
    s, w, m, _ = make()
    start(s)
    s.run(lambda x: x.clock.t > 0.1)          # 잡으러 가는 중 (가짜 동작은 0.4 에서 집음)
    w.move("t1", dx=60)                        # > 40 mm → 일시 정지 · 재관측 · 계획 무효 → 재계획
    s.run(lambda x: x.conductor.stage == Stage.REOBSERVE, 2)
    assert s.motion.active is None             # 재관측 동안 동작 단계 없음 (속도 0, 새 관측 기다림)
    assert s.run() == Stage.DONE
    st = s.stages()
    assert st[st.index("PAUSED"):st.index("PAUSED") + 3] == ["PAUSED", "REOBSERVE", "REPLAN"]
    assert s.conductor.version == 2


def test_brief_low_confidence_does_not_stop_pick():
    """12-02: 잡으러 가는 중 인식값이 잠깐 흔들리는 것은 그대로 감 ('없음'은 lost_hold_s 이어질 때만)."""
    s, w, *_ = make()
    start(s)
    s.run(lambda x: x.clock.t > 0.1)          # 잡으러 가는 중 (가짜 동작은 0.4 에서 집음)
    w.move("t1", conf=0.3)
    s.run(lambda x: x.clock.t > 0.3)
    w.move("t1", conf=0.9)
    assert s.run() == Stage.DONE
    assert "REOBSERVE" not in s.stages() and s.conductor.version == 1


def test_persistent_uncertainty_waits_for_human():
    s, w, *_ = make()
    start(s)
    w.blackout = True                          # 관측 공백이 안 풀림 → 새 관측 기다리다 timeout → 사람 확인
    s.run(t_max=6)
    assert s.conductor.stage == Stage.PAUSED and s.conductor._await_human and "재관측 실패" in s.conductor_why()
    w.blackout = False
    s.send(Ev.RESUME)
    assert s.run() == Stage.DONE


def test_grasp_failed_reobserves_and_replans():
    s, _, m, _ = make()
    m.fail_once.add("cup#1")
    start(s)
    assert s.run() == Stage.DONE
    assert s.conductor.replans == 1 and "REPLAN" in s.stages()


def test_bad_placement_replans():
    s, _, _, v = make()
    v.bad_once.add("cup#1")
    start(s)
    assert s.run() == Stage.DONE
    assert s.conductor.replans == 1


def test_placed_object_pushed_locks_real_position_and_replans_rest():
    s, w, *_ = make()
    start(s)
    s.run(step_running("cup#2"), 5)
    w.move("t1", dy=30)                        # 놓은 cup#1 이 밀림
    assert s.run() == Stage.DONE
    assert s.conductor.replans == 1
    assert s.conductor.placed["cup#1"].target == w.tracks["t1"].xyz   # 실제 위치로 잠금 → 다시 걸리지 않음


def test_new_object_pauses_then_continues():
    s, w, *_ = make()
    start(s)
    s.run(lambda x: x.clock.t > 0.3)
    w.add("t9", "pen", (300, 300, 0))
    assert s.run() == Stage.DONE
    assert "REOBSERVE" in s.stages() and s.conductor.version == 1


def test_replan_limit_asks_human_then_resumes():
    s, _, m, _ = make(SystemConfig(conductor=ConductorConfig(max_replans=1)))
    m.fail_once.update({"cup#1"})
    start(s)
    s.run(lambda x: x.conductor.version == 2, 5)
    m.fail_once.add("cup#1")
    s.run(lambda x: x.conductor._await_human, 5)
    assert s.conductor.stage == Stage.PAUSED and "재계획" in s.conductor_why()
    s.send(Ev.RESUME)                              # 사람 확인 → 재계획 횟수 새로 셈
    assert s.run() == Stage.DONE


# ------------------------------------------------------------------ 일시 정지 · 사람 확인 (2026-12-01 추가)
def human_waiting(s):
    stage = [m.data for k, m in s.bus.log if k == Ev.STAGE][-1]
    return s.conductor.stage == Stage.PAUSED and stage["needs_human"]


def test_user_pause_waits_for_resume_then_keeps_plan():
    s, w, m, _ = make()
    start(s)
    s.run(lambda x: x.clock.t > 0.2)
    s.send(Ev.PAUSE)
    s.run(t_max=s.clock.t + 1.0)
    assert human_waiting(s) and s.motion.active is None
    n = len(m.speeds)
    s.run(t_max=s.clock.t + 1.0)
    assert len(m.speeds) == n                      # 재개 전에는 움직이지 않음
    s.send(Ev.RESUME)
    assert s.run() == Stage.DONE
    assert s.conductor.version == 1 and "REPLAN" not in s.stages()   # 계획이 유효하면 그대로


def test_pause_is_not_cancel_and_cancel_still_works_while_paused():
    s, *_ = make()
    start(s)
    s.run(lambda x: x.clock.t > 0.2)
    s.send(Ev.PAUSE)
    assert s.conductor.stage == Stage.PAUSED
    s.send(Ev.PAUSE)                               # 두 번 눌러도 그대로
    assert s.conductor.stage == Stage.PAUSED
    s.send(Ev.CANCEL)
    assert s.conductor.stage == Stage.CANCELLED


def test_pause_ignored_while_waiting_confirm():
    s, *_ = make()
    s.order({"cup": 1})
    s.run(lambda x: x.conductor.stage == Stage.WAIT_CONFIRM, 2)
    s.send(Ev.PAUSE)
    assert s.conductor.stage == Stage.WAIT_CONFIRM


def test_bad_grasp_asks_human_releases_then_replans():
    s, w, m, _ = make()
    m.bad_grasp_once.add("cup#1")
    start(s)
    s.run(lambda x: x.conductor._await_human, 3)
    d = [m.data for k, m in s.bus.log if k == Ev.STAGE][-1]
    assert human_waiting(s) and d["release_on_resume"] and "집기 확인 실패" in d["why"]
    assert Ev.GRASP_BAD in s.bus.kinds() and m.released == []
    s.send(Ev.RESUME)
    assert m.released == ["cup#1"] and Ev.RELEASE_HELD in s.bus.kinds()
    assert s.run() == Stage.DONE
    assert s.conductor.version == 2                # 들고 가던 것을 믿지 않고 재관측 → 재계획


def test_good_grasp_reports_ok_and_continues():
    s, *_ = make()
    start(s)
    assert s.run() == Stage.DONE
    assert Ev.GRASP_OK in s.bus.kinds() and Ev.GRASP_BAD not in s.bus.kinds()
    assert s.conductor.ignored == []


def test_drop_during_carry_reobserves_and_replans():
    s, w, m, _ = make()
    m.drop_once.add("cup#1")
    start(s)
    assert s.run() == Stage.DONE
    assert s.conductor.version == 2 and any(getattr(x, "data", None) is not None and getattr(x.data, "why", "") == "DROPPED"
                                            for k, x in s.bus.log if k == Ev.STEP_DONE)


def test_plan_failure_asks_human_instead_of_failing():
    s, w, *_ = make()
    s.order({"cup": 3})                            # 컵은 2개뿐 → 배치(대상) 없음
    s.run(t_max=1)
    assert human_waiting(s) and "계획 실패" in s.conductor_why()
    w.add("t4", "cup", (100, 200, 0))              # 사람이 물건을 놓아 줌
    s.send(Ev.RESUME)
    assert s.run(lambda x: x.conductor.stage == Stage.WAIT_CONFIRM, 2) == Stage.WAIT_CONFIRM
    s.send(Ev.CONFIRM)
    assert s.run() == Stage.DONE


# ------------------------------------------------------------------ 안전 · 취소
def test_safety_stop_needs_release_and_human_resume():
    s, _, m, _ = make()
    start(s)
    s.run(lambda x: x.clock.t > 0.3)
    s.send(Ev.SAFETY_STOP, "버튼")
    s.run(t_max=1)
    assert s.conductor.stage == Stage.SAFETY_STOP
    s.send(Ev.RESUME)                          # 해제 전 재개 → 무시
    assert s.conductor.stage == Stage.SAFETY_STOP
    s.send(Ev.SAFETY_RELEASE)
    s.run(t_max=1)
    assert s.conductor.stage == Stage.SAFETY_STOP   # 해제만으로 자동 재개 금지
    s.send(Ev.RESUME)
    assert s.run() == Stage.DONE


def test_cancel_during_execute_stops_motion():
    s, _, m, _ = make()
    start(s)
    s.run(lambda x: x.clock.t > 0.3)
    s.send(Ev.CANCEL)
    assert s.conductor.stage == Stage.CANCELLED
    assert s.motion.active is None
    assert Ev.STOP_MOTION in s.bus.kinds()


# ------------------------------------------------------------------ 재현성
def test_same_scenario_same_log():
    def once():
        s, w, m, _ = make()
        m.fail_once.add("cup#2")
        start(s)
        s.run(lambda x: x.clock.t > 0.3)
        w.move("t1", dx=60)
        s.run()
        return [(tp, getattr(msg, "kind", None), getattr(msg, "t", None)) for tp, msg in s.bus.log]
    assert once() == once()


def test_left_behind_after_lift_opens_and_retries_without_human():
    """12-02 실물: 닫힘이 작업대에 막혀 잡힘 비트가 켜짐 → 들어 올린 뒤 집은 자리에 같은 물건이 그대로 보이면 못 잡음.
    사람 없이 그리퍼를 열고 다시 보고 재계획 → 끝까지."""
    w = FakeWorld()
    w.add("t1", "cup", (100, 0, 0))
    w.add("t2", "cup", (100, 100, 0))
    m, v, perc = FakeMotion(w), FakeVerifier(), FakePerception(w)
    left = {"n": 1}

    def left_behind(prod, xy, window_s=1.0, **_):
        if left["n"]:
            left["n"] -= 1
            return 4
        return 0
    perc.left_behind = left_behind
    s = System(perc, FakePlanner(), m, v, SystemConfig())
    start(s)
    assert s.run() == Stage.DONE
    bad = [e.data for k, e in s.bus.log if k == Ev.GRASP_BAD]
    assert len(bad) == 1 and bad[0]["code"] == "LEFT_BEHIND" and "그대로" in bad[0]["why"]
    assert m.released == ["cup#1"] and Ev.RELEASE_HELD in s.bus.kinds()
    assert not any(e.data.get("needs_human") for k, e in s.bus.log if k == Ev.STAGE)
    assert s.conductor.version == 2                # 다시 보고 재계획

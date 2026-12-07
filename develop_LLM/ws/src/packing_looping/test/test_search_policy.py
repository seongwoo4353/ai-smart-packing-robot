"""탐색 정책 (2026-12-02): 파지 ~ 놓임 확인 동안 능동 탐색 잠금, 다음 집기 전 조건부 재확인 (CHECK_NEXT).

  - 들고 있는 동안: 집기 전 확인 요청 · 시점 이동 없음, 새 물체 판정은 놓은 뒤로
  - 최근 양질 관측이면 이동 없이 바로 집기, 불확실하면 그 물체만 시점 이동 (물건당 · 주문당 상한)
  - 확인 못 하면 집지 않음: 1번째 재관측 · 재계획, 2번째 '위치 확인 불가'로 빼고 부분 완료
  - 새 프레임이 없으면 알림만 (3 s 뒤 사람 확인 없음)
"""
import math
from dataclasses import replace

from packing_looping.adapters import TrackerPerception
from packing_looping.bus import InProcBus
from packing_looping.conductor import ConductorConfig
from packing_looping.contracts import Ev, Event, Mode, PlanStep, Scene, Stage, Track
from packing_looping.fakes import FakeMotion, FakePerception, FakePlanner, FakeVerifier, FakeWorld
from packing_looping.judge import JudgeConfig, JudgeCtx, assess
from packing_looping.system import PickCheckConfig, System, SystemConfig
from packing_looping.world.track import Detection, Tracker, TrackState
from packing_looping.workers import PerceptionWorker, PickCheckWorker


STEP = PlanStep("cup#1", "t1", "pick_place", (500.0, 0.0, 0.0), (100.0, 0.0, 0.0))


def _system(perception=None, motion=None, items=1, **ccfg):
    w = FakeWorld()
    for i in range(items):
        w.add(f"t{i + 1}", "cup", (100, 100 * i, 0))
    m = motion(w) if motion else FakeMotion(w)
    p = perception(w) if perception else FakePerception(w)
    cfg = SystemConfig(conductor=ConductorConfig(check_next=True, **ccfg))
    return System(p, FakePlanner(), m, FakeVerifier(), cfg), w, m


def _run_order(s, n):
    s.order({"cup": n})
    s.run(lambda x: x.conductor.stage == Stage.WAIT_CONFIRM, 3)
    s.send(Ev.CONFIRM)
    return s.run(t_max=40)


# ------------------------------------------------------------------ 1. 파지 ~ 놓임 확인: 탐색 잠금
def test_no_pick_check_or_look_while_holding_and_unlock_after_place_verified():
    s, _, _ = _system(items=2)
    assert _run_order(s, 2) == Stage.DONE
    seq = []
    for tp, ev in s.bus.log:
        if tp == Ev.SEARCH_LOCK:
            seq.append(("lock" if ev.data["locked"] else "unlock", ev.data["item"]))
        elif tp in (Ev.CHECK_REQ, Ev.VERIFY_OK, Ev.GRASP_OK):
            seq.append((tp, getattr(ev.data, "item_id", None) or ev.data["step"].item_id))
    held = None
    for kind, iid in seq:
        if kind == "lock":
            held = iid
        elif kind == "unlock":
            held = None
        elif kind == Ev.CHECK_REQ:
            assert held is None, f"{iid} 확인 요청이 {held} 을 든 동안 나감"
    assert ("lock", "cup#1") in seq and ("unlock", "cup#1") in seq
    i_lock, i_ok, i_unlock = seq.index(("lock", "cup#1")), seq.index((Ev.VERIFY_OK, "cup#1")), seq.index(("unlock", "cup#1"))
    assert i_lock < i_ok < i_unlock                                       # 놓임 확인 뒤에만 해제
    assert "CHECK_NEXT" in s.stages()
    phases = [ev.data.get("phase") for tp, ev in s.bus.log if tp == Ev.STAGE]
    assert "place_verify" in phases and "reobserve_before_next_pick" in phases and "pick" in phases
    assert [ev.data.get("held") for tp, ev in s.bus.log if tp == Ev.STAGE and ev.data["to"] == "VERIFY"] == \
        ["cup#1", "cup#2"]                                                # 놓임 확인 단계 = 아직 든 상태 (carrying 끝)


def test_new_object_verdict_is_deferred_while_holding():
    sc = Scene(10.0, (Track("t1", "cup", (100, 0, 0)), Track("n9", "box", (300, 0, 0))))
    base = JudgeCtx(stage=Stage.EXECUTE, step=STEP, known=frozenset({"t1"}))
    assert assess(sc, 10.0, replace(base, held=True), JudgeConfig()).mode == Mode.CONTINUE
    assert assess(sc, 10.0, base, JudgeConfig()).mode == Mode.PAUSE_AND_OBSERVE   # 놓은 뒤(든 것 없음)에는 판정


# ------------------------------------------------------------------ 2 · 3. 집기 전 확인 작업자
class StubPerc:
    def __init__(self, answers):
        self.answers, self.calls = answers, []

    def pick_status(self, tid, pick_xyz, since, frames_since, recheck, cfg):
        self.calls.append((since, frames_since, recheck))
        a = self.answers(since, frames_since, recheck)
        return a[0], a[1], (100.0, 0.0), (a[2] if len(a) > 2 else None)


class StubMotion:
    def __init__(self, ok=True):
        self.looks, self.cancelled, self.ok = [], [], ok

    def look_at(self, xy, k, done):
        self.looks.append((tuple(xy), k))
        done(self.ok, "도착" if self.ok else "검사 거부")

    def cancel_look(self, why):
        self.cancelled.append(why)


def _worker(perc, motion, now, cfg=PickCheckConfig()):
    bus, got = InProcBus(), []
    w = PickCheckWorker(bus, perc, motion, lambda: now[0], cfg)
    for k in (Ev.CHECK_OK, Ev.CHECK_FAIL, Ev.CHECK_NOTE):
        bus.subscribe(k, lambda ev: got.append((ev.kind, ev.data)))
    return bus, w, got


def _req(bus):
    bus.publish(Ev.CHECK_REQ, Event(Ev.CHECK_REQ, 0.0, "o1", 1, {"step": STEP}))


def test_recent_good_observation_picks_without_moving():
    now = [20.0]
    perc, mot = StubPerc(lambda *a: ("ok", "최근 관측으로 확인", (101.0, 0.0, 0.0))), StubMotion()
    bus, w, got = _worker(perc, mot, now)
    _req(bus)
    assert got[-1][0] == Ev.CHECK_OK and got[-1][1]["looks"] == 0 and got[-1][1]["xyz"] == (101.0, 0.0, 0.0)
    assert mot.looks == []
    assert perc.calls[0][0] == 20.0 - PickCheckConfig().fresh_age_s      # '최근' = fresh_age_s 안


def test_suspect_looks_once_then_uses_only_frames_after_arrival_and_settle():
    now = [20.0]

    def ans(since, frames_since, recheck):
        if not recheck:
            return ("suspect", "위치 바뀜 40 mm")
        return ("ok", "다시 봐서 확인", (140.0, 0.0, 0.0)) if now[0] >= since else ("wait", "정지 프레임 0/3")
    perc, mot = StubPerc(ans), StubMotion()
    bus, w, got = _worker(perc, mot, now)
    _req(bus)
    assert mot.looks == [((100.0, 0.0), 0)]
    assert not any(k in (Ev.CHECK_OK, Ev.CHECK_FAIL) for k, _ in got)     # 도착 직후 프레임은 안 씀
    assert perc.calls[-1][0] == 20.0 + PickCheckConfig().settle_s
    now[0] = 20.0 + PickCheckConfig().settle_s + 0.1
    w.tick()
    assert got[-1][0] == Ev.CHECK_OK and got[-1][1]["looks"] == 1


def test_look_limit_per_item_then_fail_without_picking():
    now = [5.0]
    perc, mot = StubPerc(lambda *a: ("suspect", "최근 정지 관측 없음")), StubMotion()
    bus, w, got = _worker(perc, mot, now, PickCheckConfig(max_looks_item=2, max_looks_order=6))
    _req(bus)
    assert [k for _, k in mot.looks] == [0, 1]                            # 다른 시점 한 번 더까지만
    assert got[-1][0] == Ev.CHECK_FAIL and got[-1][1]["looks"] == 2 and "다 씀" in got[-1][1]["why"]
    _req(bus)                                                             # 같은 물건 다시 요청: 더 움직이지 않음
    assert len(mot.looks) == 2 and got[-1][0] == Ev.CHECK_FAIL


def test_rejected_viewpoint_counts_and_no_infinite_retry():
    now = [5.0]
    perc, mot = StubPerc(lambda *a: ("suspect", "트랙 잃음")), StubMotion(ok=False)
    bus, w, got = _worker(perc, mot, now, PickCheckConfig(max_looks_item=2))
    _req(bus)
    assert len(mot.looks) == 2 and got[-1][0] == Ev.CHECK_FAIL


def test_order_wide_look_limit():
    now = [5.0]
    perc, mot = StubPerc(lambda *a: ("suspect", "판단 불가")), StubMotion()
    bus, w, got = _worker(perc, mot, now, PickCheckConfig(max_looks_item=5, max_looks_order=3))
    _req(bus)
    assert len(mot.looks) == 3 and "주문당" in got[-1][1]["why"]


def test_search_lock_blocks_look_and_cancels_running_look():
    now = [5.0]
    perc = StubPerc(lambda *a: ("suspect", "판단 불가"))

    class Slow(StubMotion):
        def look_at(self, xy, k, done):
            self.looks.append((tuple(xy), k))
            self.done = done                                              # 아직 도착 안 함
    mot = Slow()
    bus, w, got = _worker(perc, mot, now)
    _req(bus)
    assert w.looking
    bus.publish(Ev.SEARCH_LOCK, Event(Ev.SEARCH_LOCK, 5.0, "o1", 1, {"locked": True, "item": "cup#2"}))
    assert mot.cancelled and not w.looking and w.req is None
    mot.done(True, "늦게 도착")                                            # 취소 뒤 늦은 결과는 무시
    assert not any(k == Ev.CHECK_OK for k, _ in got)
    _req(bus)                                                             # 잠금 중 요청: 움직이지 않고 실패
    assert len(mot.looks) == 1 and got[-1][0] == Ev.CHECK_FAIL and "탐색 잠금" in got[-1][1]["why"]


def test_stop_motion_cancels_look():
    now = [5.0]
    perc = StubPerc(lambda *a: ("suspect", "판단 불가"))

    class Slow(StubMotion):
        def look_at(self, xy, k, done):
            self.looks.append((tuple(xy), k))
    mot = Slow()
    bus, w, got = _worker(perc, mot, now)
    _req(bus)
    bus.publish(Ev.STOP_MOTION, Event(Ev.STOP_MOTION, 5.0, "o1", 1))
    assert mot.cancelled == ["정지"] and w.req is None


def test_cancelled_look_does_not_start_another_viewpoint():
    """일시 정지 · 정지가 관찰 이동을 취소하면(취소 알림이 PAUSE 보다 먼저 와도) 다른 시점으로 다시 움직이지 않는다."""
    now = [5.0]
    perc = StubPerc(lambda *a: ("suspect", "판단 불가"))

    class Cancelling(StubMotion):
        look_cancelled = False

        def look_at(self, xy, k, done):
            self.look_cancelled = False
            self.looks.append((tuple(xy), k))
            self.done = done

        def cancel_look(self, why):
            self.cancelled.append(why)
            self.look_cancelled = True
            self.done(False, why)
    mot = Cancelling()
    bus, w, got = _worker(perc, mot, now)
    _req(bus)
    mot.cancel_look("일시 정지")                                           # 노드가 버스보다 먼저 취소
    assert len(mot.looks) == 1 and got[-1][0] == Ev.CHECK_FAIL and "취소" in got[-1][1]["why"]


def test_no_frames_notes_fault_once_and_keeps_waiting():
    now = [5.0]
    perc, mot = StubPerc(lambda *a: ("wait", "정지 프레임 0/3")), StubMotion()
    bus, w, got = _worker(perc, mot, now, PickCheckConfig(frame_timeout_s=3.0))
    _req(bus)
    now[0] = 9.0
    w.tick()
    w.tick()
    assert [k for k, _ in got] == [Ev.CHECK_NOTE]                         # 알림 한 번, 실패 · 사람 확인 없음
    assert w.req is not None and mot.looks == []


# ------------------------------------------------------------------ pick_status (실제 추적기)
def _perc_with_track(t_meas_speed=0.0):
    perc = TrackerPerception((0.0, 600.0, -300.0, 300.0), Tracker())
    for k in range(4):
        perc.feed(1.0 + 0.1 * k, [Detection(100.0, 0.0, 0.0, product="cup")], cam_speed=t_meas_speed)
    tid = next(iter(perc.tk.tracks))
    return perc, tid


def test_pick_status_ok_for_recent_still_measurement_and_suspect_when_moved():
    perc, tid = _perc_with_track()
    cfg = PickCheckConfig()
    st, why, xy, xyz = perc.pick_status(tid, (100.0, 0.0, 0.0), 0.0, 1.35, False, cfg)
    assert st == "ok" and xyz is not None and math.isclose(xyz[0], 100.0, abs_tol=2.0)
    st, why, _, _ = perc.pick_status(tid, (160.0, 0.0, 0.0), 0.0, 1.35, False, cfg)
    assert st == "suspect" and "위치 바뀜" in why
    st, _, _, _ = perc.pick_status(tid, (160.0, 0.0, 0.0), 0.0, 1.35, True, cfg)
    assert st == "ok"                                                     # 다시 본 값은 새 위치로 받아들임


def test_pick_status_waits_for_frames_then_suspects_when_not_seen():
    perc, tid = _perc_with_track()
    cfg = PickCheckConfig(min_still_frames=3)
    since = 5.0                                                           # 그 뒤 실제 검출 없음
    assert perc.pick_status(tid, (100.0, 0.0, 0.0), since, since, False, cfg)[0] == "wait"
    for k in range(3):                                                    # 정지 프레임은 오는데 그 물건은 안 잡힘
        perc.feed(since + 0.1 * (k + 1), [], cam_speed=0.0)
    st, why, _, _ = perc.pick_status(tid, (100.0, 0.0, 0.0), since, since, False, cfg)
    assert st == "suspect"


def test_pick_status_fast_frames_do_not_count_as_absence():
    perc, tid = _perc_with_track()
    cfg = PickCheckConfig(min_still_frames=3)
    for k in range(10):                                                   # 빠르게 움직이며 찍은 프레임만
        perc.feed(5.0 + 0.05 * k, [], cam_speed=300.0)
    assert perc.pick_status(tid, (100.0, 0.0, 0.0), 5.0, 5.0, False, cfg)[0] == "wait"


def test_pick_status_rejects_held_track():
    perc, tid = _perc_with_track()
    perc.tk.mark(tid, TrackState.HELD)
    assert perc.pick_status(tid, (100.0, 0.0, 0.0), 0.0, 0.0, False, PickCheckConfig())[0] == "suspect"


# ------------------------------------------------------------------ 지휘: 확인 실패 → 재계획 → 빼고 부분 완료
class Doubtful(FakePerception):
    def pick_status(self, tid, pick_xyz, since, frames_since, recheck, cfg):
        return "suspect", "판단 불가", (100.0, 0.0), None


class Looker(FakeMotion):
    def __init__(self, w):
        super().__init__(w)
        self.looks = []

    def look_at(self, xy, k, done):
        self.looks.append(k)
        done(True, "도착")

    def cancel_look(self, why):
        pass


def test_unconfirmed_item_is_never_picked_and_order_ends_partial():
    s, _, m = _system(perception=Doubtful, motion=Looker, items=1)
    assert _run_order(s, 1) == Stage.DONE
    assert not any(tp == Ev.EXEC_STEP for tp, _ in s.bus.log)              # 확인 전 집기 없음
    assert "REPLAN" in s.stages()                                         # 1번째 실패: 재관측 · 재계획
    assert len(m.looks) == PickCheckConfig().max_looks_item               # 시점 이동 상한
    fin = next(ev.data for tp, ev in s.bus.log if tp == Ev.FINISHED)
    assert "cup#1" in fin["unconfirmed"] and "부분 완료" in fin["why"]


def test_scene_stale_only_notes_and_continues_when_frames_return():
    bus, now = InProcBus(), [10.0]
    scene = [None]

    class P:
        def latest(self, t):
            return scene[0]
    pw = PerceptionWorker(bus, P(), lambda: now[0], settle_s=0.3, timeout_s=3.0)
    got = []
    for k in (Ev.SCENE_READY, Ev.SCENE_STALE):
        bus.subscribe(k, lambda ev: got.append(ev.kind))
    bus.publish(Ev.PERCEIVE_REQ, Event(Ev.PERCEIVE_REQ, 10.0, "o1", 1))
    now[0] = 13.5
    pw.tick()
    pw.tick()
    assert got == [Ev.SCENE_STALE]                                        # 한 번만 알림
    now[0], scene[0] = 14.0, Scene(14.0, ())
    pw.tick()
    assert got == [Ev.SCENE_STALE, Ev.SCENE_READY]                         # 프레임이 오면 그대로 이어감


def test_conductor_scene_stale_does_not_ask_human():
    s, w, _ = _system(items=1)
    w.blackout = True
    s.order({"cup": 1})
    s.run(lambda x: x.clock.t > 4.0, 5)
    assert s.conductor.stage == Stage.PERCEIVE and not s.conductor._await_human
    w.blackout = False
    s.run(lambda x: x.conductor.stage == Stage.WAIT_CONFIRM, 3)
    assert s.conductor.stage == Stage.WAIT_CONFIRM

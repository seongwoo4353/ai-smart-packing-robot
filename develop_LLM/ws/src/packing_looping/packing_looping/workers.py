"""작업자: 포트를 버스에 잇는 얇은 어댑터. 요청 사건 → 포트 호출 → 결과 사건.

결과 사건은 요청의 order_id · plan_version 을 그대로 달아 보낸다 → 지휘가 옛 결과를 거를 수 있다.
실물(ROS)에서는 같은 역할을 노드 · 액션 서버가 맡는다. 계획처럼 느린 일은 그때 비동기로 바뀐다.
"""
from __future__ import annotations

from dataclasses import replace
from typing import Callable

from .bus import Bus
from .jobs import InlineRunner
from .contracts import MODE_TOPIC, Ev, Event, Mode, PlanStep, Scene
from .gate import GateOut, MotionGate
from .ports import MotionPort, PerceptionPort, PlannerPort, VerifierPort


def _reply(bus: Bus, req: Event, kind: str, data: object, now: float) -> None:
    bus.publish(kind, Event(kind, now, req.order_id, req.plan_version, data))


class PerceptionWorker:
    """관측 요청 → '요청 뒤 settle_s 넘게 지나 찍힌' 장면이 나오면 SCENE_READY.
    timeout_s 안에 새 장면이 없으면 SCENE_STALE 를 한 번 알리고 (카메라 · 자세 고장 감지) 계속 기다린다.
    (12-02: 3 s 동안 재인식이 없다고 사람 재개 승인을 받던 것을 뺌 — 프레임이 다시 오면 그대로 이어감)

    추적기 캐시(요청 전 장면)를 그대로 돌려주지 않는다: 멈춘 뒤 새 프레임 몇 장으로 트랙이 확정되기를 기다림.
    기다리는 동안 제어 주기는 막지 않는다 (tick 마다 확인). 새 요청이 오면 옛 요청은 버린다 (최신만).
    TODO [제안]: 실물은 look 자세로 옮겨 다시 보는 동작 — 관측 자세 · 이동 허용(REOBSERVE 중 움직임)은 팀 결정 필요."""

    HOME_SETTLE_S = 0.6               # 관찰 자세 도착 뒤 이만큼 지난 프레임만 (주문 시작 관찰과 같은 값)

    def __init__(self, bus: Bus, port: PerceptionPort, clock: Callable[[], float],
                 settle_s: float = 0.0, timeout_s: float = 3.0, motion=None):
        self.bus, self.port, self.clock = bus, port, clock
        self.settle_s, self.timeout_s = settle_s, timeout_s
        self.motion = motion              # data {"look_home": True} 이면 motion.look_home 으로 작업대 전체 관찰 자세에 간 뒤 봄
        self._settle = settle_s
        self._look_token = None
        self.pending: Event | None = None
        self.t_req = 0.0
        self._stale_sent = False
        bus.subscribe(Ev.PERCEIVE_REQ, self._on_req)
        bus.subscribe(Ev.FINISHED, lambda ev: self._drop())   # 끝난 주문의 관측은 그만 기다림
        self._order = None

    def _on_req(self, ev: Event) -> None:
        if ev.order_id != self._order:                   # 새 주문의 첫 관측 요청: 새로 (사용자 12-02) — 지난 주문의 상자 안 트랙 정리
            self._order = ev.order_id                    # (ORDER 구독 순서와 상관없이 장면을 만들기 전에 정리됨)
            reset = getattr(self.port, "new_order", None)
            if reset is not None:
                reset()
        self._look_token = None
        home = getattr(self.motion, "look_home", None)
        if isinstance(ev.data, dict) and ev.data.get("look_home") and home is not None:   # 12-03: 끝내기 전 작업대 다시 보기
            self.pending = None
            token = self._look_token = object()
            _reply(self.bus, ev, Ev.CHECK_NOTE, "작업대 전체 관찰 자세로 이동", self.clock())
            return home(lambda ok, why, token=token: self._home_done(token, ev, ok, why))
        self._start(ev, self.settle_s)

    def _start(self, ev: Event, settle: float) -> None:
        self.pending, self.t_req, self._stale_sent, self._settle = ev, self.clock(), False, settle
        self.tick()

    def _home_done(self, token, ev: Event, ok: bool, why: str) -> None:
        if token is not self._look_token:
            return                                       # 취소 · 새 요청 뒤 늦게 온 결과
        self._look_token = None
        if not ok:
            _reply(self.bus, ev, Ev.CHECK_NOTE, f"관찰 자세 이동 실패 ({why}) → 지금 자리에서 봄", self.clock())
        self._start(ev, max(self.settle_s, self.HOME_SETTLE_S) if ok else self.settle_s)

    def _drop(self) -> None:
        self.pending, self._look_token = None, None

    def tick(self) -> None:
        if self.pending is None:
            return
        now = self.clock()
        sc = self.port.latest(now)
        if sc is not None and sc.t >= self.t_req + self._settle - 1e-9:
            req, self.pending = self.pending, None
            _reply(self.bus, req, Ev.SCENE_READY, sc, now)
        elif now - self.t_req > self.timeout_s and not self._stale_sent:
            self._stale_sent = True                       # 알림만 한 번. 요청은 살려 둠
            _reply(self.bus, self.pending, Ev.SCENE_STALE, f"{self.timeout_s:.1f}s 동안 새 관측 없음", now)


class PlannerWorker:
    """계획(3D 배치)은 요청이 올 때만 계산한다 — 정상 주기에는 다시 풀지 않음.
    runner=ThreadRunner 면 제어 주기 밖 스레드에서 계산하고, 결과는 지휘 스레드에서 적용한다.
    늦게 온 옛 결과(지금 원하는 order_id · plan_version 이 아님)는 적용하지 않고 버린다 (dropped).
    port.adopt(plan) 이 있으면 결과를 받아들일 때 지휘 스레드에서 부른다 (동작이 쓰는 현재 배치 갈아 끼우기)."""

    def __init__(self, bus: Bus, port: PlannerPort, clock: Callable[[], float], runner=None):
        self.bus, self.port, self.clock = bus, port, clock
        self.runner = runner or InlineRunner()
        self.scene: Scene | None = None
        self.want: tuple[str, int] | None = None
        self.dropped: list[tuple[str, int]] = []
        bus.subscribe(Ev.SCENE_READY, lambda ev: setattr(self, "scene", ev.data))
        bus.subscribe(Ev.PLAN_REQ, self._on_plan)
        bus.subscribe(Ev.VALIDATE_REQ, self._on_validate)

    def _on_plan(self, ev: Event) -> None:
        d, scene = ev.data, self.scene
        self.want = (ev.order_id, ev.plan_version)
        if scene is None:
            return _reply(self.bus, ev, Ev.PLAN_FAILED, "장면 없음", self.clock())
        remaining, fixed = list(d["remaining"]), list(d["fixed"])
        avoid = set(d.get("avoid") or ())
        if avoid:                                                 # 보류 물건 트랙은 계획에서 뺌 (LLM 복구 설계 B)
            scene = replace(scene, tracks=tuple(t for t in scene.tracks if t.id not in avoid))
        self.runner.submit(lambda: self.port.plan(ev.order_id, ev.plan_version, remaining, fixed, scene),
                           lambda plan: self._done(ev, plan))

    def _done(self, ev: Event, plan) -> None:
        if (ev.order_id, ev.plan_version) != self.want:          # 그 사이 새 요청 → 옛 결과 버림
            self.dropped.append((ev.order_id, ev.plan_version))
            return
        if isinstance(plan, Exception) or plan is None:
            if type(plan).__name__ == "PlanError":
                from .adapters import PlanFailWhy
                why = PlanFailWhy(str(plan), getattr(plan, "short", None))
            else:
                why = f"계획 오류: {plan!r}" if isinstance(plan, Exception) else "배치 없음"
            return _reply(self.bus, ev, Ev.PLAN_FAILED, why, self.clock())
        adopt = getattr(self.port, "adopt", None)
        if adopt is not None:
            adopt(plan)
        _reply(self.bus, ev, Ev.PLAN_READY, plan, self.clock())

    def _on_validate(self, ev: Event) -> None:
        ok = self.scene is not None and self.port.validate(ev.data["plan"], ev.data["from_idx"], self.scene)
        _reply(self.bus, ev, Ev.PLAN_VALID if ok else Ev.PLAN_INVALID, None, self.clock())


class MotionWorker:
    """모드 게이트를 들고 있고, tick 마다 게이트 출력을 속도 상한으로 동작 포트를 한 주기 진행.

    매 틱 검사 (하나라도 걸리면 속도 0): 안전 래치 · 모드 명령 없음/만료(ttl) · order_id/plan_version 다름 (gate.py)
      + 관측 나이: 인지 최신 장면이 obs_stale_s 보다 오래되면 정지 (감시 루프와 따로 한 번 더 — 감시가 늦어도)
        단, 집기 · 놓기 하강 뒤 구간(port.camera_blind)은 빼고 감시(judge 12-02 결정 '나')와 같게 자세 끊김만 본다
    단계가 없을 때도 port.idle 로 남은 속도를 0 까지 줄여 보낸다. 안전 정지는 port.halt (감속 없이 0)."""

    def __init__(self, bus: Bus, port: MotionPort, clock: Callable[[], float],
                 perception: PerceptionPort | None = None, obs_stale_s: float = 0.5):
        self.bus, self.port, self.clock = bus, port, clock
        self.perception, self.obs_stale_s = perception, obs_stale_s
        self.last_gate: GateOut | None = None
        self.gate = MotionGate()
        self.active: Event | None = None
        bus.subscribe(MODE_TOPIC, self.gate.update)
        bus.subscribe(Ev.EXEC_STEP, self._on_exec)
        bus.subscribe(Ev.STOP_MOTION, self._on_stop)
        bus.subscribe(Ev.SAFETY_STOP, self._on_safety)
        bus.subscribe(Ev.SAFETY_RELEASE, lambda ev: self.gate.release_safety())
        bus.subscribe(Ev.RELEASE_HELD, self._on_release)
        bus.subscribe(Ev.VERDICT, self._on_verdict)       # 감시 BOX_SUSPECT → 동작 쪽에 남김 (든 채 내려놓기 직전 확인이 씀)

    def _on_verdict(self, ev: Event) -> None:
        note = getattr(self.port, "note_box_suspect", None)
        if note is not None and getattr(ev.data, "code", "") == "BOX_SUSPECT":
            note()

    def _on_safety(self, ev: Event) -> None:
        self.gate.latch_safety()
        self.active = None
        getattr(self.port, "halt", self.port.stop)()

    def _on_exec(self, ev: Event) -> None:
        if self.active is not None:                    # 새 목표 · 계획: 지금 단계를 먼저 끊음 (속도는 다듬기가 이어 받음)
            self.port.stop()
        self.gate.set_plan(ev.order_id, ev.plan_version)
        self.active = ev
        self.port.start(ev.data)

    def _on_stop(self, ev: Event) -> None:
        if self.active is not None:
            self.port.stop()
            self.active = None

    def _on_release(self, ev: Event) -> None:
        fn = getattr(self.port, "release_held", None)
        if fn is not None:
            fn()

    def effective(self, now: float) -> GateOut:
        g = self.gate.effective(now)
        blind = getattr(self.port, "camera_blind", lambda: False)()    # 12-04 실물: 상자 바닥 가까이 '깊이 부족' 으로 프레임이
        if g.speed > 0 and self.perception is not None and not blind:    #  안 들어와 여기서 0 → 감시는 '내려가는 중' 이라 계속 → 교착
            sc = self.perception.latest(now)
            if sc is None or now - sc.t > self.obs_stale_s:
                return GateOut(Mode.PAUSE_AND_OBSERVE, 0.0, "관측 오래됨 (동작 쪽 검사)")
        return g

    def tick(self, dt: float) -> None:
        now = self.clock()
        if self.active is None:
            idle = getattr(self.port, "idle", None)
            if idle is not None:
                idle(now, dt)
            return
        req = self.active
        self.last_gate = g = self.effective(now)
        oc = self.port.step(now, dt, g)
        for kind, data in (getattr(self.port, "milestones", lambda: [])() or []):
            if kind == "picked" and self.active is req:
                _reply(self.bus, req, Ev.PICKED, {"step": req.data, **data}, now)   # 확인이 같은 틱에 멈출 수 있음
            elif kind == "descending" and self.active is req:
                _reply(self.bus, req, Ev.DESCENDING, {"step": req.data}, now)
        if oc is not None and self.active is req:
            self.active = None
            _reply(self.bus, req, Ev.STEP_DONE, oc, now)


class VerifyWorker:
    def __init__(self, bus: Bus, port: VerifierPort, perception: PerceptionPort, clock: Callable[[], float]):
        self.bus, self.port, self.perception, self.clock = bus, port, perception, clock
        bus.subscribe(Ev.VERIFY_REQ, self._on_req)
        bus.subscribe(Ev.PICKED, self._on_picked)

    def _on_req(self, ev: Event) -> None:
        step: PlanStep = ev.data
        ok = self.port.verify(step, self.perception.observe(self.clock()))
        _reply(self.bus, ev, Ev.VERIFY_OK if ok else Ev.VERIFY_BAD, step, self.clock())

    def _on_picked(self, ev: Event) -> None:
        """집기 직후 확인: 잡은 폭이 계획(그 물건의 잡는 폭)과 맞는가. 다시 시작하며 이미 든 것(resumed)은 건너뜀."""
        d = ev.data
        if d.get("resumed"):
            return
        scene = self.perception.observe(self.clock())
        ok, why = self.port.verify_grasp(d["step"], d.get("width"), d.get("expected"), scene)
        code = "" if ok else "WIDTH"
        lb = getattr(self.perception, "left_behind", None)
        if ok and lb is not None:                        # 들어 올린 뒤 집은 자리에 같은 물건이 그대로 → 못 잡음
            step = d["step"]
            tr = scene.get(step.track_id)
            prod = tr.product if tr is not None and tr.product else step.item_id.split("#")[0]
            n = lb(prod, step.pick_xyz[:2], window_s=0.8)
            if n:
                ok, code = False, "LEFT_BEHIND"
                why = f"집은 자리에 {prod} 가 그대로 보임 ({n} 프레임) → 못 잡음"
        _reply(self.bus, ev, Ev.GRASP_OK if ok else Ev.GRASP_BAD,
               {"step": d["step"], "why": why, "code": code, "width": d.get("width"), "expected": d.get("expected")},
               self.clock())


class PickCheckWorker:
    """다음 물체 집기 전 확인 (CHECK_REQ → CHECK_OK · CHECK_FAIL). 설계: 파지 ~ 놓임 확인 사이에는 부르지 않는다.

    매 tick perception.pick_status 로 판정 (고정 대기 없이 조건을 만족하면 바로 끝):
      ok      최근(fresh_age_s 안) 느릴 때 실제 검출 · 보임 · 존재 확률 · 작업 영역 · 위치 변화 허용 안 → CHECK_OK
      wait    판정할 새 정지 프레임이 아직 모자람 → 기다림 (frame_timeout_s 넘게 프레임이 없으면 고장 알림 한 번)
      suspect 위치 바뀜 · 안 보임 · 판단 불가 · 오래됨 → 그 물체만 시점을 옮겨 다시 봄 (motion.look_at)
    시점 이동: 물건당 max_looks_item 번, 주문당 max_looks_order 번. 이동 실패(검사 거부 = 그 시점이 안 됨)도 한 번으로 셈.
    이동 뒤에는 도착 + settle_s 뒤 찍힌 프레임만 씀. 다 써도 애매하면 CHECK_FAIL (보이지 않는다고 '없음'으로 단정 안 함).
    정지 · 취소 · 안전 정지 · 탐색 잠금이면 이동을 취소하고 요청을 버린다."""

    def __init__(self, bus: Bus, perception, motion, clock: Callable[[], float], cfg=None):
        from .system import PickCheckConfig
        self.bus, self.perc, self.motion, self.clock = bus, perception, motion, clock
        self.cfg = cfg or PickCheckConfig()
        self.req: Event | None = None
        self.looking = False
        self.looks_order = 0
        self.looks_item: dict[str, int] = {}
        self.locked = False
        self._token = None
        self.search: Event | None = None          # 가장자리 물체 보러 가기 요청 (계획 실패 뒤)
        self.search_info: dict = {}
        bus.subscribe(Ev.CHECK_REQ, self._on_req)
        bus.subscribe(Ev.SEARCH_REQ, self._on_search)
        bus.subscribe(Ev.ORDER, self._on_order)
        bus.subscribe(Ev.STOP_MOTION, lambda ev: self._drop("정지"))
        bus.subscribe(Ev.SAFETY_STOP, lambda ev: self._drop("안전 정지"))
        bus.subscribe(Ev.SEARCH_LOCK, self._on_lock)

    def _on_order(self, ev: Event) -> None:
        self._drop("새 주문")
        self.looks_order, self.looks_item = 0, {}

    def _on_lock(self, ev: Event) -> None:
        self.locked = bool(ev.data.get("locked"))
        if self.locked:
            self._drop("물체를 듦 — 탐색 잠금")

    def _drop(self, why: str) -> None:
        if self.looking:
            cancel = getattr(self.motion, "cancel_look", None)
            if cancel is not None:
                cancel(why)
        self.req, self.looking, self._token = None, False, None
        self.search = None

    # ---------------------------------------------------------------- 가장자리 물체 보러 가기
    def _on_search(self, ev: Event) -> None:
        """계획이 상품을 못 찾았을 때: 그 상품이 화면 가장자리 · 낮은 점수로 빠진 자리 한 곳을 카메라 가운데로 보고,
        멈춰서 정지 프레임 min_still_frames 장을 본 뒤 SEARCH_DONE(found). 후보가 없거나 상한이면 바로 found=False."""
        self._drop("가장자리 보러 가기")
        need = dict(ev.data.get("need") or {})
        cands_fn = getattr(self.perc, "edge_candidates", None)
        look = getattr(self.motion, "look_at", None)
        now = self.clock()
        if self.locked:
            return self._search_done(ev, False, "탐색 잠금 (물체를 듦)")
        if cands_fn is None or look is None:
            return self._search_done(ev, False, "가장자리 보러 가기 불가 (이 세계)")
        cands = cands_fn(need, now - self.cfg.fresh_age_s)
        what = "가장자리"
        if not cands:                                           # 12-04: 가장자리 검출이 없으면 그 물건을 마지막으로 본 자리
            last_fn = getattr(self.perc, "last_seen_candidates", None)
            cands = last_fn(need) if last_fn is not None else []
            what = "마지막으로 본 자리"
        if not cands:
            return self._search_done(ev, False, "가장자리에 걸린 그 물건 검출 없음 · 전에 본 자리도 없음")
        if self.looks_order >= self.cfg.max_looks_order:
            return self._search_done(ev, False, f"시점 이동 주문당 {self.cfg.max_looks_order}번 다 씀")
        product, x, y = cands[0]
        self.looks_order += 1
        self.search, self.looking = ev, True
        self.search_info = {"product": product, "xy": (round(x, 1), round(y, 1)), "what": what}
        token = self._token = object()
        _reply(self.bus, ev, Ev.CHECK_NOTE, f"{what} {product} 보러 감 ({x:.0f}, {y:.0f})", now)
        look((x, y), 0, lambda ok, w, token=token: self._search_looked(token, ok, w))

    def _search_looked(self, token, ok: bool, why: str) -> None:
        if token is not self._token or self.search is None:
            return
        self.looking = False
        if not ok:
            return self._search_done(self.search, False, f"보러 가지 못함 ({why})")
        self.t_frames = self.clock() + self.cfg.settle_s          # 도착 + 멈춘 뒤 프레임만
        self.noted = False

    def _search_tick(self) -> None:
        n = getattr(self.perc, "still_frames_since", lambda t: self.cfg.min_still_frames)(self.t_frames)
        if n >= self.cfg.min_still_frames:
            return self._search_done(self.search, True, f"정지 프레임 {n}장 봄")
        if not self.noted and self.clock() - self.t_frames > self.cfg.frame_timeout_s:
            self.noted = True
            _reply(self.bus, self.search, Ev.CHECK_NOTE, "새 프레임 기다리는 중 — 카메라 · 로봇 자세 연결 확인",
                   self.clock())

    def _search_done(self, ev: Event, found: bool, why: str) -> None:
        self.search, self.looking, self._token = None, False, None
        _reply(self.bus, ev, Ev.SEARCH_DONE, {"found": found, "why": why, **self.search_info}, self.clock())
        self.search_info = {}

    # ---------------------------------------------------------------- 집기 전 확인
    def _on_req(self, ev: Event) -> None:
        """CHECK_REQ data: step (+ 다시 찾기: product · lost(사유) · start(시작 단) · avoid(다른 단계 트랙))."""
        self._drop("새 확인 요청")
        now = self.clock()
        d = ev.data
        self.req = ev
        self.lost = d.get("lost")
        self.product = d.get("product") or d["step"].item_id.split("#")[0]
        self.avoid = set(d.get("avoid") or ())
        self.rung = int(d.get("start", 0))            # 다음에 밟을 단: 0 바로 위 · 1 작업대 전체 · 2 가장자리 · 3.. 다른 시점
        self.looked_rung = -1                         # 마지막으로 도착한 단
        self.alt_k = 1                                # 다른 손목 시점 번호 (look_at k)
        self.since = now if self.lost else now - self.cfg.fresh_age_s   # 다시 찾기: 멈추기 전 관측은 안 씀
        self.t_frames = now                           # '안 보임' 판정은 요청 뒤 찍힌 정지 프레임으로
        self.recheck = bool(self.lost)                # 다시 찾기: 위치 변화는 따지지 않음 (새 위치를 받아들임)
        self.noted = False
        self.last_why = ""
        self.tick()

    def tick(self) -> None:
        if self.search is not None and not self.looking:
            return self._search_tick()
        if self.req is None or self.looking:
            return
        step = self.req.data["step"]
        status = getattr(self.perc, "pick_status", None)
        if status is None:                            # 판정 못 하는 인지(가짜 등) → 이전처럼 바로 집기
            return self._reply(Ev.CHECK_OK, step, why="확인 기능 없음", xyz=None)
        now = self.clock()
        st, why, xy, xyz = status(step.track_id, step.pick_xyz, self.since, self.t_frames, self.recheck, self.cfg)
        if st == "ok":
            return self._reply(Ev.CHECK_OK, step, why=why, xyz=xyz)
        if st == "wait":
            if not self.noted and now - self.t_frames > self.cfg.frame_timeout_s:
                self.noted = True
                self._note(f"{step.item_id} 새 프레임 기다리는 중 ({why}) — 카메라 · 로봇 자세 연결 확인")
            return
        self.last_why = why                           # suspect
        if getattr(self.motion, "gripper_busy", lambda: False)():   # 그리퍼가 끝날 때까지 시점 이동 미룸 (횟수 안 셈)
            return
        relocate = getattr(self.perc, "relocate", None)
        if self.looked_rung >= 1 and relocate is not None:   # 작업대 전체 · 가장자리를 본 뒤: 같은 상품 다른 트랙
            got = relocate(self.product, self.since, self.avoid, self.cfg)
            if got is not None:
                tid, nxyz = got
                self._note(f"{step.item_id} 찾음 ({tid}) → 다시 잡으러 감")
                return self._reply(Ev.CHECK_OK, step, why=f"다시 찾음 ({tid})", xyz=nxyz, track_id=tid)
        k = self.looks_item.get(step.item_id, 0)
        if self.locked or k >= self.cfg.max_looks_item or self.looks_order >= self.cfg.max_looks_order:
            lim = "탐색 잠금" if self.locked else (f"물건당 {self.cfg.max_looks_item}번" if k >= self.cfg.max_looks_item
                                                 else f"주문당 {self.cfg.max_looks_order}번")
            return self._reply(Ev.CHECK_FAIL, step, why=f"{why} (재확인 {lim} 다 씀)")
        look = getattr(self.motion, "look_at", None)
        if look is None:
            return self._reply(Ev.CHECK_FAIL, step, why=f"{why} (시점 이동 불가)")
        go = self._next_rung(xy, look)
        if go is None:
            return self._reply(Ev.CHECK_FAIL, step, why=f"{why} (다시 찾기 단계 다 봄)")
        label, run = go
        self.looks_item[step.item_id] = k + 1
        self.looks_order += 1
        self.looking = True
        token = self._token = object()
        rung = self.rung - 1
        head = "다시 찾는 중" if self.lost else "다음 물체 위치 확인 중"
        self._note(f"{head} — {step.item_id} {label} {k + 1}/{self.cfg.max_looks_item} ({why})")
        run(lambda ok, w, token=token, rung=rung: self._looked(token, ok, w, rung))

    def _next_rung(self, xy, look):
        """다음 단의 (이름, 실행 함수(done)). 가장자리 후보가 없으면 그 단은 건너뜀. 더 없으면 None."""
        while True:
            r = self.rung
            self.rung += 1
            if r == 0:
                return "바로 위", lambda done: look(xy, 0, done)
            if r == 1:
                home = getattr(self.motion, "look_home", None)
                if home is not None:
                    return "작업대 전체", home
                return self._alt(xy, look)            # 관찰 자세가 없는 세계(시뮬): 다른 손목 시점
            if r == 2:
                cands_fn = getattr(self.perc, "edge_candidates", None)
                cands = cands_fn({self.product: 1}, self.clock() - self.cfg.fresh_age_s) if cands_fn else []
                if not cands:
                    continue
                _, cx, cy = cands[0]
                return f"가장자리 ({cx:.0f}, {cy:.0f})", lambda done: look((cx, cy), 0, done)
            return self._alt(xy, look)

    def _alt(self, xy, look):
        k = self.alt_k
        self.alt_k += 1
        return f"다른 시점 {k}", lambda done: look(xy, k, done)

    def _looked(self, token, ok: bool, why: str, rung: int = 0) -> None:
        if token is not self._token or self.req is None:
            return                                    # 취소 · 새 요청 뒤 늦게 온 결과
        self.looking = False
        step = self.req.data["step"]
        if not ok and getattr(self.motion, "look_cancelled", False):   # 정지 · 일시 정지로 취소: 다른 시점으로 다시 가지 않음
            return self._reply(Ev.CHECK_FAIL, step, why=f"시점 이동 취소 ({why})")
        if ok:
            now = self.clock()
            self.since = self.t_frames = now + self.cfg.settle_s   # 도착 + 멈춘 뒤 찍힌 프레임만
            self.recheck, self.noted = True, False
            self.looked_rung = max(self.looked_rung, rung)
            self._note(f"{step.item_id} 시점 이동 끝 → 멈춰서 다시 보는 중")
        else:                                         # 이 시점은 안 됨 (검사 거부 등): 남은 시점이 있으면 다음 tick 에
            self._note(f"{step.item_id} 시점 이동 못 함 ({why})")
            self.last_why = f"{self.last_why}; 이동 못 함: {why}"
        self.tick()

    def _reply(self, kind: str, step, why: str, xyz=None, track_id: str | None = None) -> None:
        req, self.req, self.looking, self._token = self.req, None, False, None
        _reply(self.bus, req, kind, {"step": step, "why": why, "xyz": xyz, "track_id": track_id,
                                     "lost": (req.data.get("lost") if req else None),
                                     "looks": self.looks_item.get(step.item_id, 0)}, self.clock())

    def _note(self, text: str) -> None:
        _reply(self.bus, self.req, Ev.CHECK_NOTE, text, self.clock())


class BoxCheckWorker:
    """상자 확인 (BOX_CHECK_REQ → BOX_RESULT). docs/2026-12-02-상자확인-설계.md 1단계 + 2026-12-03-상자찾기-설계.md A · B.

    상자 찾기(locate_cfg.enabled · 계획 있음 · 깊이 프레임 있음)가 켜져 있으면 먼저 상자를 잰다:
      대각선 두 꼭짓점 위로 시점 이동 → 정지 깊이 프레임 → box_locate.locator.locate → decide.
      mode start (주문 처음 빈 상자): 크기로 상자 종류 확인 → 맞으면 잰 자세를 BoxPose 로 · 다르면 wrong_box.
      mode place (넣을 때마다): follow 면 상자 안 트랙 강체 이동 + 계획기 BoxPose 갱신 + 남은 자리 도달 검사.
      too_far · not_found · wrong_box · tilted · out_of_reach → status "box" (지휘가 사람 호출).
    그다음 (place) 지금까지의 물건 확인: 빈손으로 믿는 자리(IN_BOX 트랙)들 가운데를 카메라가 보게 시점 이동 →
    도착 + settle 뒤 정지 프레임 min_frames 장 → box_check.measure · judge. 화면 밖 물건은 '모름'.
    안 보임이면 다음 시점(k+1)으로 max_looks 번까지. 조금 밀림(shift)이면 잰 자리로 믿는 자리를 고친 뒤 응답.
    카메라 없는 세계(가짜 인지 · 내부값 없음)는 바로 ok (확인 못 함을 멈춤으로 바꾸지 않음).
    정지 · 안전 정지 · 새 주문이면 시점 이동을 취소하고 요청을 버린다 (늦게 온 응답 없음)."""

    def __init__(self, bus: Bus, perception, motion, clock: Callable[[], float], cfg=None, locate_cfg=None,
                 planner=None, safety: dict | None = None, seed_boxes=(), log=None, points_fn=None):
        from .box_check import BoxCheckConfig
        from .box_locate.depth import depth_points
        from .box_locate.locator import BoxLocateConfig
        self.bus, self.perc, self.motion, self.clock = bus, perception, motion, clock
        self.cfg = cfg or BoxCheckConfig()
        self.lcfg = locate_cfg or BoxLocateConfig()
        self.planner, self.safety, self.seed_boxes, self.log = planner, safety, list(seed_boxes), log
        self.points_fn = points_fn or (lambda f, roi: depth_points(f, roi, min_depth_mm=self.lcfg.min_depth_mm))
        self.req: Event | None = None
        self.looking = False
        self.looks = 0
        self._token = None
        self.expects: list = []
        self.t_frames = self.t_end = 0.0
        self.phase = ""                              # "locate" (상자 찾기) | "items" (물건 확인)
        self.mode, self.remaining = "place", None
        self.box_info: dict | None = None
        self._rec: dict | None = None
        bus.subscribe(Ev.BOX_CHECK_REQ, self._on_req)
        bus.subscribe(Ev.ORDER, lambda ev: self._drop("새 주문"))
        bus.subscribe(Ev.STOP_MOTION, lambda ev: self._drop("정지"))
        bus.subscribe(Ev.SAFETY_STOP, lambda ev: self._drop("안전 정지"))

    def _drop(self, why: str) -> None:
        if self.looking:
            cancel = getattr(self.motion, "cancel_look", None)
            if cancel is not None:
                cancel(why)
        self.req, self.looking, self._token, self.phase = None, False, None, ""

    def _note(self, text: str) -> None:
        _reply(self.bus, self.req, Ev.CHECK_NOTE, text, self.clock())

    def _on_req(self, ev: Event) -> None:
        self._drop("새 상자 확인")
        d = ev.data or {}
        self.mode = d.get("mode", "place") or "place"
        self.remaining = d.get("remaining")
        self.box_info, self._rec, self.expects = None, None, []
        if (self.lcfg.enabled and self.planner is not None and getattr(self.planner, "cur", None) is not None
                and hasattr(self.perc, "depth_frames_since")):
            self.req = ev
            return self._start_locate()
        if self.mode == "start":                        # 상자 찾기 꺼짐: 빈 상자 확인은 할 일 없음
            self.req = ev
            return self._done("ok", "상자 찾기 꺼짐 → 빈 상자 확인 건너뜀", {})
        self._start_items(ev)

    # ---------------------------------------------------------------- 상자 찾기
    def _start_locate(self) -> None:
        from .box_locate.frame import to_base
        cur = self.planner.cur
        self.pose0 = self.planner.box_pose()
        self.inner = (float(cur.box_inner[0]), float(cur.box_inner[1]))
        self.wall_top = float(cur.box_origin[2]) + float(cur.box_inner[2])
        L, W = self.inner
        m = 50.0                                         # 꼭짓점에서 안쪽으로 (두 벽이 한 화면에)
        if self.lcfg.sweep:                              # 12-03: 관찰 높이 그대로 둘레를 훑음 (다른 대각선 재시도 없음)
            from .box_locate.locator import sweep_points
            self.views = [to_base(self.pose0, x, y) for x, y in sweep_points(self.inner, m, self.lcfg.sweep_step_mm)]
            self.alt_views, used_alt = [], True
        else:
            self.views = [to_base(self.pose0, m, m), to_base(self.pose0, L - m, W - m)]
            self.alt_views, used_alt = [to_base(self.pose0, L - m, m), to_base(self.pose0, m, W - m)], False
        self.used_alt, self.pts, self.view_i, self.phase = used_alt, [], 0, "locate"
        self._empty_views, self._no_cam = 0, False     # 새 깊이 프레임 0장인 시점이 이어지면 카메라 끊김 (12-04)
        self._dump_frames, self._dump_views = [], []        # 원자료 저장 (lcfg.dump_dir)
        self._look_box()

    def _look_box(self) -> None:
        if self.view_i >= len(self.views):
            return self._located()
        xy = self.views[self.view_i]
        look = getattr(self.motion, "look_at", None)
        if look is None:
            return self._box_arrived(True, "")
        self.looking = True
        token = self._token = object()
        self._note(f"상자 찾기 시점 {self.view_i + 1}/{len(self.views)} ({xy[0]:.0f}, {xy[1]:.0f})")
        cb = lambda ok, w, token=token: self._box_looked(token, ok, w)        # noqa: E731
        over = getattr(self.motion, "look_over", None) if self.lcfg.sweep else None
        if over is not None:
            return over(xy, self.lcfg.max_slide_mm, cb, wrists=tuple(float(w) for w in self.lcfg.sweep_wrist_deg))
        look(xy, 0, cb)

    def _box_looked(self, token, ok: bool, why: str) -> None:
        if token is not self._token or self.req is None:
            return
        self.looking = False
        self._box_arrived(ok, why)

    def _box_arrived(self, ok: bool, why: str) -> None:
        if not ok:
            self._note(f"상자 찾기 시점 가기 실패 ({why})")
            self.view_i += 1
            return self._look_box()
        self.t_frames = self.clock() + self.lcfg.settle_s
        self.t_end = self.t_frames + self.lcfg.timeout_s

    def _tick_locate(self) -> None:
        from .box_locate.frame import rect_aabb
        fr = self.perc.depth_frames_since(self.t_frames)
        if len(fr) < self.lcfg.min_frames:
            if self.clock() > self.t_end:
                self._note(f"상자 찾기: 새 깊이 프레임 없음 ({len(fr)}/{self.lcfg.min_frames})")
                self._empty_views = self._empty_views + 1 if not fr else 0
                self.view_i += 1
                if self._empty_views >= 2:             # 12-04 실물: 카메라가 끊긴 채 6 시점을 다 돌고 '깊이 점 없음'
                    self._no_cam = True                #   → 사람 재개마다 같은 헛걸음. 두 시점 연속 0장이면 멈추고 그대로 알림
                    self.view_i = len(self.views)
                self._look_box()
            return
        self._empty_views = 0
        roi = rect_aabb(self.pose0, self.inner, self.lcfg.max_follow_mm + 40.0)
        for f in fr[-self.lcfg.min_frames:]:
            self.pts.append(self.points_fn(f, roi))
            if self.lcfg.dump_dir:
                self._dump_frames.append(f)
                self._dump_views.append(self.view_i + 1 + (len(self.views) if self.used_alt and self.alt_views else 0))
        self.view_i += 1
        self._look_box()

    def _items_box(self) -> list:
        """넣은 물건 바닥 사각형 (상자 좌표, 돌아간 것은 감싸는 사각형)."""
        from .box_locate.locator import footprints_box
        return footprints_box(self.perc.box_expects(getattr(self.motion, "table_z", 0.0)), self.pose0)

    def _slots_box(self) -> list:
        cur = self.planner.cur
        items = self.remaining if self.remaining is not None else list(cur.placements)
        return [cur.slot_in_box(i)[:2] for i in items if i in cur.placements]

    def _located(self) -> None:
        import math
        import numpy as np
        from .box_locate.locator import SIDES, decide, identify, locate, reach_check
        pts = np.vstack(self.pts) if self.pts else np.zeros((0, 3))
        items_box = [] if self.mode == "start" else self._items_box()
        found = locate(pts, self.pose0, self.inner, self.wall_top, items_box, self.lcfg)
        if self.lcfg.dump_dir:
            from .box_locate.log import dump_locate
            path = dump_locate(self.lcfg.dump_dir, self._dump_frames, self._dump_views, pts, self.pose0, self.inner,
                               self.wall_top, self.wall_top - self.lcfg.wall_tol_mm, self.mode, found,
                               getattr(self.req, "order_id", "") or "")
            self._note(f"상자 찾기 원자료 저장: {path}" if path else "상자 찾기 원자료 저장 실패")
        if found.status != "ok":
            from .box_locate.locator import cloud_summary
            self._note(f"상자 찾기 점검: {cloud_summary(pts, self.wall_top - self.lcfg.wall_tol_mm)} · 변 {found.sides}")
        if getattr(self, "_no_cam", False) and not self.pts:
            found = replace(found, why="카메라 새 영상 없음 (두 시점 연속 0장) — 카메라 · 검출 상태 확인 ([카메라 감시] 로그)")
        if found.status == "not_found" and found.size is None and not self.used_alt and not getattr(self, "_no_cam", False):
            self.used_alt, self.views, self.view_i = True, self.alt_views, 0       # 다른 대각선으로 한 번 더
            self._note(f"상자 못 찾음 ({found.why}) → 다른 꼭짓점에서 다시 봄")
            return self._look_box()
        L, W = self.inner
        tol = self.lcfg.size_tol_mm
        cur = self.planner.cur
        dl = (0.0, 0.0, 0.0, 0.0)
        why = found.why
        if (found.size is not None and found.status == "not_found"
                and (abs(found.size[0] - L) > tol or abs(found.size[1] - W) > tol)):
            bid = identify(found.size, self.seed_boxes, tol)
            decision = "wrong_box" if self.mode == "start" else "not_found"
            why = (f"상자가 다름: 잰 안쪽 {found.size[0]:.0f} × {found.size[1]:.0f} mm (계획 {cur.box_id} {L:.0f} × {W:.0f})"
                   + (f" — {bid} 와 맞음" if bid else ""))
        elif self.mode == "start" and found.status == "ok" and not all(found.sides.get(k, 0) > 0 for k in SIDES):
            decision, why = "not_found", "마주 보는 변을 다 못 봐 상자 크기 확인 못 함"
        else:
            decision, dl = decide(self.pose0, found, self.lcfg)
            if decision == "too_far":
                why = f"상자가 크게 밀림 {dl[2]:.0f} mm · {dl[3]:.1f}°"
            elif decision in ("same", "follow"):
                why = f"상자 {'그대로' if decision == 'same' else '이동 따라감'} (Δ {dl[2]:.0f} mm · {dl[3]:.1f}°)"
        new = found.pose
        applied = decision == "follow" or (self.mode == "start" and decision == "same")
        if applied:
            if decision == "follow" and self.mode != "start":
                self.perc.move_in_box(self.pose0, new)
            self.planner.set_box_pose(new)
            if self.mode != "start" and self.safety:
                r = reach_check(new, self._slots_box(), self.safety)
                if r:
                    decision, why = "out_of_reach", r
        deg = lambda p: None if p is None else [round(p.x, 1), round(p.y, 1), round(math.degrees(p.yaw), 2)]  # noqa: E731
        self.box_info = {"decision": decision, "applied": applied, "from_pose": deg(self.pose0), "to_pose": deg(new),
                         "delta": [round(v, 1) for v in dl],
                         "measured": {"size": list(found.size) if found.size else None, "sides": dict(found.sides),
                                      "wall_z": {k: round(v, 1) for k, v in found.wall_z.items()}},
                         "box_id": cur.box_id, "why": why}
        self._rec = {"from": self.pose0, "to": new}
        if decision in ("too_far", "not_found", "wrong_box", "tilted", "out_of_reach"):
            return self._done("box", why, {})
        if self.mode == "start":
            return self._done("ok", why, {})
        self._start_items(self.req)

    # ---------------------------------------------------------------- 물건 확인
    def _start_items(self, ev: Event) -> None:
        self.req, self.phase = ev, "items"
        frames_fn = getattr(self.perc, "box_frames_since", None)
        if frames_fn is None or getattr(self.perc, "intr", None) is None:
            return self._done("ok", "카메라 없음 → 상자 확인 건너뜀", {})
        self.expects = self.perc.box_expects(getattr(self.motion, "table_z", 0.0))
        if not self.expects:
            return self._done("ok", "상자 안 물건 없음", {})
        self.looks = 0
        self._look()

    def _center(self):
        xs, ys = [e.x for e in self.expects], [e.y for e in self.expects]
        return (sum(xs) / len(xs), sum(ys) / len(ys))

    def _look(self) -> None:
        look = getattr(self.motion, "look_at", None)
        k = self.looks
        self.looks += 1
        if look is None:                               # 시점 이동이 없는 세계: 지금 자리에서 봄
            return self._arrived(True, "")
        self.looking = True
        token = self._token = object()
        xy = self._center()
        self._note(f"상자 안 다시 보기 {self.looks}/{self.cfg.max_looks} ({xy[0]:.0f}, {xy[1]:.0f})")
        look(xy, k, lambda ok, w, token=token: self._looked(token, ok, w))

    def _looked(self, token, ok: bool, why: str) -> None:
        if token is not self._token or self.req is None:
            return
        self.looking = False
        self._arrived(ok, why)

    def _arrived(self, ok: bool, why: str) -> None:
        if not ok:
            self._note(f"상자 보러 가기 실패 {self.looks}/{self.cfg.max_looks} ({why})")
            if self.looks < self.cfg.max_looks:
                return self._look()
            return self._done("bad", f"상자를 보러 가지 못함 ({why})", {})
        self.t_frames = self.clock() + self.cfg.settle_s       # 도착 + 멈춘 뒤 찍힌 프레임만
        self.t_end = self.t_frames + self.cfg.timeout_s

    def tick(self) -> None:
        if self.req is None or self.looking:
            return
        if self.phase == "locate":
            return self._tick_locate()
        from .box_check import judge, measure, occluded
        c = self.cfg
        frames = self.perc.box_frames_since(self.t_frames, c.v_still)
        if len(frames) < c.min_frames:
            if self.clock() > self.t_end:
                self._done("bad", f"상자 안 새 정지 프레임 없음 ({len(frames)}/{c.min_frames}) — 카메라 · 로봇 자세 확인", {})
            return
        frames = frames[-max(c.min_frames, 5):]
        last = frames[-1]
        intr = self.perc.intr
        tz = getattr(self.motion, "table_z", 0.0)
        unknown = set()
        if intr is not None and last.T_base_cam is not None:  # 화면 밖은 판정 못 함 (빈손이라 든 물건 가림 없음)
            unknown = {e.tid for e in self.expects if occluded(intr, last.T_base_cam, e, tz, None, 0.0)}
        v = judge(self.expects, measure(self.expects, frames, c), unknown, c)
        if len(unknown) == len(self.expects):
            v.status, v.why = "unseen", "상자 안 물건이 화면에 안 들어옴"
        if v.status == "unseen" and self.looks < c.max_looks:
            return self._look()
        if v.status in ("shift", "bad"):              # 잰 자리로 고쳐 둠 (shift: 재계획 잠금 · bad: 다시 집기 목표)
            for tid, it in v.items.items():
                if it.get("status") in ("shift", "bad") and tid in v.meas:
                    m = v.meas[tid]
                    self.perc.set_box_pose(tid, m[0], m[1], m[2])
        self._done(v.status, v.why, v.items)            # 물건별 가상 상자 차이 (corner · plan_box · meas_box · meas)

    def _done(self, status: str, why: str, items: dict) -> None:
        req, looks = self.req, self.looks
        self.req, self.looking, self._token, self.phase = None, False, None, ""
        if self.planner is not None and getattr(self.planner, "cur", None) is not None and items:
            from .box_locate.frame import to_box, wrap_pi
            bp = self.planner.box_pose()
            for it in items.values():                   # 상자 좌표 측정값 (지휘의 placed[].in_box 갱신용)
                m = it.get("meas")
                if m is not None:
                    xb, yb = to_box(bp, float(m[0]), float(m[1]))
                    it["meas_in_box"] = [round(xb, 1), round(yb, 1), round(wrap_pi(float(m[2]) - bp.yaw), 4)]
        data = {"status": status, "why": why, "items": items, "looks": looks}
        if self.box_info is not None:
            data["box"] = self.box_info
            if self.log is not None and self._rec is not None:
                n = len(self.expects) if self.mode != "start" else 0
                self.log.record(when="start" if self.mode == "start" else "box_check",
                                decision=self.box_info["decision"], from_pose=self._rec["from"], to_pose=self._rec["to"],
                                measured=self.box_info["measured"],
                                items={k: v.get("status") for k, v in items.items()}, step=n, items_in_box=n,
                                why=self.box_info["why"] if status != "ok" or not items else f"{self.box_info['why']} · {why}")
        _reply(self.bus, req, Ev.BOX_RESULT, data, self.clock())

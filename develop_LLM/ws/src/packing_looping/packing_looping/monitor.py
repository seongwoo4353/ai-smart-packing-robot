"""감시 루프 (설계 2장 파란 테두리). 주기 실행: 인지 최신값 → 상황판단 → 두 갈래로 내보냄.

  1) ModeCmd (상태): 매 주기 MODE_TOPIC 으로 다시 보냄. ttl 이 지나면 동작 게이트가 정지로 본다.
  2) VERDICT (사건): 감시 단계에서 판정 모드가 '바뀐' 순간만 지휘에 보냄.

작업 맥락(지금 단계 · 놓은 물건 · 알던 트랙)은 지휘가 내는 사건을 구독해서 모은다 → 지휘를 직접 부르지 않음.
단계별 하한: 실행 · 확인 · 인지 중에만 움직임을 허용하고, 나머지 단계는 판정과 무관하게 정지 모드를 보낸다.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Callable

from .bus import Bus
from .contracts import MODE_TOPIC, SEVERITY, Ev, Event, Mode, ModeCmd, Stage, Verdict
from .judge import WATCH, Judge, JudgeCtx
from .ports import PerceptionPort


@dataclass(frozen=True)
class MonitorConfig:
    period_s: float = 0.1     # 10 Hz 는 시작 예시일 뿐 (2장 '감시 주기' — 미정)
    ttl_s: float = 0.3        # 모드 명령 유효 시간 (미정)


MOVING = (Stage.EXECUTE, Stage.VERIFY, Stage.PERCEIVE)


def stage_floor(stage: Stage) -> Mode:
    if stage == Stage.SAFETY_STOP:
        return Mode.SAFETY_STOP
    return Mode.CONTINUE if stage in MOVING else Mode.PAUSE_AND_OBSERVE


class Monitor:
    def __init__(self, bus: Bus, perception: PerceptionPort, judge: Judge,
                 clock: Callable[[], float], cfg: MonitorConfig = MonitorConfig()):
        self.bus, self.perception, self.judge, self.clock, self.cfg = bus, perception, judge, clock, cfg
        self.ctx = JudgeCtx()
        self.pose_age: Callable[[], float | None] | None = None   # 실물: 로봇 자세 나이 (node 가 채움)
        # 동작이 '카메라가 못 보는 구간'(집기 · 놓기 하강 ~ 위로 빠지기)인가. 이때는 하강 중과 같이 카메라 판정 안 함
        # (12-04 실물: 놓기 하강 3 mm 앞 깊이 부족 → '관측 공백' 멈춤 → 재관측이 새 프레임을 끝없이 기다림)
        self.camera_blind: Callable[[], bool] | None = None
        self.order_id = ""
        self.plan_version = 0
        self._next = 0.0
        self._seq = 0
        self._sent: Mode | None = None        # 지휘에 마지막으로 보낸 판정 모드
        self.last: Verdict | None = None
        bus.subscribe(Ev.STAGE, self._on_stage)
        bus.subscribe(Ev.EXEC_STEP, self._on_exec)
        bus.subscribe(Ev.VERIFY_OK, self._on_verified)
        bus.subscribe(Ev.SCENE_READY, self._on_scene)
        bus.subscribe(Ev.PLAN_READY, self._on_plan)
        bus.subscribe(Ev.BOX_RESULT, self._on_box)                      # 상자 찾기가 잰 자세 (상자 좌표 비교)
        bus.subscribe(Ev.DESCENDING, lambda ev: self._set(descending=True))
        bus.subscribe(Ev.PICKED, lambda ev: self._set_held(True))        # 집어 듦 (다시 시작하며 이미 든 것 포함)
        bus.subscribe(Ev.RELEASE_HELD, lambda ev: self._set_held(False))
        bus.subscribe(Ev.STEP_DONE, lambda ev: ev.data.why == "DROPPED" and self._set_held(False))
        bus.subscribe(Ev.SEARCH_LOCK, lambda ev: ev.data.get("locked") or self._set_held(False))   # 놓임 확인 · 해제

    # ---------------------------------------------------------------- 맥락 (사건 구독)
    def _on_stage(self, ev: Event) -> None:
        to = Stage(ev.data["to"])
        if ev.order_id != self.order_id:                  # 새 주문
            self.ctx = JudgeCtx()
            self.order_id = ev.order_id
        self.plan_version = ev.plan_version
        self.ctx = replace(self.ctx, stage=to, descending=False)
        if to == Stage.VERIFY:                            # 놓은 직후: 대상은 더 이상 '집을 물건'이 아님
            self.ctx = replace(self.ctx, step=None)
        if to == Stage.EXECUTE:                           # 재개 · 다음 단계: 판정을 새로 보냄
            self.judge.reset()
            self._sent = None
            self._next = 0.0                              # 다음 tick 에서 바로 판정 (정지 모드로 기다리지 않게)

    def _on_exec(self, ev: Event) -> None:
        self.ctx = replace(self.ctx, step=ev.data, held=False, descending=False)

    def _set(self, **kw) -> None:
        self.ctx = replace(self.ctx, **kw)

    def _set_held(self, held: bool) -> None:
        self.ctx = replace(self.ctx, held=held)

    def _on_verified(self, ev: Event) -> None:
        self.ctx = replace(self.ctx, placed=(*self.ctx.placed, ev.data), step=None)

    def _on_plan(self, ev: Event) -> None:
        self.ctx = replace(self.ctx, placed=tuple(ev.data.fixed))

    def _on_box(self, ev: Event) -> None:
        """BOX_RESULT.box: 계획기에 새 자세를 넣었으면(applied) to_pose, 아니면 그 확인 때 믿던 from_pose (deg → rad)."""
        import math
        from .box_locate.frame import BoxPose
        box = (ev.data or {}).get("box") or {}
        p = box.get("to_pose") if box.get("applied") else box.get("from_pose")
        if p:
            self.ctx = replace(self.ctx, box_pose=BoxPose(float(p[0]), float(p[1]), math.radians(float(p[2]))))

    def _on_scene(self, ev: Event) -> None:
        self.ctx = replace(self.ctx, known=frozenset(tr.id for tr in ev.data.tracks))

    # ---------------------------------------------------------------- 주기
    def tick(self) -> None:
        now = self.clock()
        if now + 1e-9 < self._next:
            return
        self._next = now + self.cfg.period_s
        if self.pose_age is not None:
            self.ctx = replace(self.ctx, pose_age=self.pose_age())
        ctx = self.ctx
        if not ctx.descending and self.camera_blind is not None and self.camera_blind():
            ctx = replace(ctx, descending=True)           # 이 판정에만 (단계가 바뀌어도 다시 켜짐)
        v = self.judge.step(self.perception.latest(now), now, ctx)
        self.last = v
        floor = stage_floor(self.ctx.stage)
        mode = v.mode if SEVERITY[v.mode] >= SEVERITY[floor] else floor
        self._seq += 1
        self.bus.publish(MODE_TOPIC, ModeCmd(mode, v.max_speed if mode == Mode.SLOW else 1.0,
                                             self.order_id, self.plan_version, now, self.cfg.ttl_s,
                                             v.item_id, self._seq))
        if self.ctx.stage in WATCH and v.mode != self._sent:
            self._sent = v.mode
            self.bus.publish(Ev.VERDICT, Event(Ev.VERDICT, now, self.order_id, self.plan_version, v))

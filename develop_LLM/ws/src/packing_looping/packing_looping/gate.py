"""동작 쪽 모드 게이트 (데드맨). 동작 실행기는 매 주기 effective() 만 보고 속도 상한을 정한다.

  - 모드 명령이 없거나 만료(ttl)        → 정지  (감시 루프가 죽어도 로봇이 계속 가지 않게)
  - 명령의 order_id · plan_version 이 다름 → 정지  (옛 계획 기준 명령)
  - 안전 정지 래치                       → 정지  (SAFETY_RELEASE 사건으로만 풀림. 모드 명령으로는 못 풂)
  - CONTINUE → 1.0, SLOW → max_speed, 나머지 → 0
"""
from __future__ import annotations

from dataclasses import dataclass

from .contracts import Mode, ModeCmd


@dataclass(frozen=True)
class GateOut:
    mode: Mode
    speed: float           # 속도 상한 비율 0~1
    why: str = ""


class MotionGate:
    def __init__(self) -> None:
        self.cmd: ModeCmd | None = None
        self.order_id = ""
        self.plan_version = 0
        self.safety_latched = False

    def set_plan(self, order_id: str, plan_version: int) -> None:
        self.order_id, self.plan_version = order_id, plan_version

    def update(self, cmd: ModeCmd) -> None:
        if self.cmd is None or cmd.seq > self.cmd.seq or cmd.t > self.cmd.t:
            self.cmd = cmd                 # 안전 래치는 SAFETY_STOP 사건으로만 (주기 명령이 다시 걸면 해제 뒤에도 못 움직임)

    def latch_safety(self) -> None:
        self.safety_latched = True

    def release_safety(self) -> None:
        self.safety_latched = False

    def effective(self, now: float) -> GateOut:
        if self.safety_latched:
            return GateOut(Mode.SAFETY_STOP, 0.0, "안전 정지 래치")
        c = self.cmd
        if c is None:
            return GateOut(Mode.PAUSE_AND_OBSERVE, 0.0, "모드 명령 없음")
        if not c.alive(now):
            return GateOut(Mode.PAUSE_AND_OBSERVE, 0.0, "모드 명령 만료")
        if (c.order_id, c.plan_version) != (self.order_id, self.plan_version):
            return GateOut(Mode.PAUSE_AND_OBSERVE, 0.0, "옛 계획 기준 명령")
        if c.mode == Mode.CONTINUE:
            return GateOut(c.mode, 1.0)
        if c.mode == Mode.SLOW:
            return GateOut(c.mode, max(0.0, min(1.0, c.max_speed)))
        return GateOut(c.mode, 0.0)

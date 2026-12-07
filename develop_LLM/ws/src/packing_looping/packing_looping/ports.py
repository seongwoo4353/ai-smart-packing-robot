"""모듈 경계 (Protocol). 지휘 · 감시는 이 인터페이스만 안다.

지금은 fakes.py 가 구현한다. 실제 인지 · 계획 · 동작(기존 src 코드를 가져오거나 새로 작성)은
이 Protocol 을 만족하는 어댑터로 끼운다 → 위 층 코드는 바뀌지 않는다.
"""
from __future__ import annotations

from typing import Protocol

from .contracts import Outcome, Plan, PlanStep, Scene
from .gate import GateOut


class PerceptionPort(Protocol):
    def latest(self, now: float) -> Scene | None:
        """감시 루프용 최신 장면 (없으면 None). 빨라야 한다."""
    def observe(self, now: float) -> Scene:
        """지휘 요청용 장면 관측 (전체 스캔 · 재관측). 느려도 된다."""


class PlannerPort(Protocol):
    def plan(self, order_id: str, version: int, remaining: list[tuple[str, str]],
             fixed: list[PlanStep], scene: Scene) -> Plan | None:
        """remaining = [(item_id, product)], fixed = 이미 놓아 잠근 단계. 실패하면 None."""
    def validate(self, plan: Plan, from_idx: int, scene: Scene) -> bool:
        """재관측 장면에서 남은 단계(from_idx~)가 아직 유효한가."""


class MotionPort(Protocol):
    def start(self, step: PlanStep) -> None: ...
    def stop(self) -> None: ...
    def step(self, now: float, dt: float, gate: GateOut) -> Outcome | None:
        """한 주기 진행. gate.speed 를 속도 상한으로 지킨다. 단계가 끝나면 Outcome.
        잡은 물건을 운반 중 놓치면 (그리퍼가 알려 주면) Outcome(ok=False, why="DROPPED")."""
    # 선택 (없으면 건너뜀)
    #   milestones() -> list[(kind, dict)]   단계 중간 보고를 꺼냄. kind "picked": {width, expected, resumed}
    #   release_held() -> None                그리퍼를 열고 들고 있음을 잊음 (사람 확인 뒤)


class VerifierPort(Protocol):
    def verify(self, step: PlanStep, scene: Scene) -> bool: ...
    def verify_grasp(self, step: PlanStep, width: float | None, expected: float | None,
                     scene: Scene) -> tuple[bool, str]:
        """집기 직후 확인 (2장 '단계별 확인'). (통과, 이유)."""

"""가상 현장 (지휘 Conductor 의 Field): SimWorld + SimRobot 을 한 시계로 돌린다 (설계 6장 S5 · S6 mock).

advance(dt): 로봇 한 틱(speedl 감시 · 가속) → 고장 발동(시각 · 높이) → 시계 +dt.
observe(): 손목 카메라 가상 검출 (BASE Detection · 깊이 · T_base_cam). 로봇 코드는 진짜 장면을 모른다.
"""
from __future__ import annotations

from .robot import SimRobot
from .world import WRIST, SimWorld


class SimField:
    def __init__(self, world: SimWorld, robot: SimRobot | None = None):
        self.w = world
        self.robot = robot or SimRobot(world, tcp=(0.0, 0.0, world.truth.table_z + 300.0))
        self.table_z = world.truth.table_z
        self.intr = WRIST
        self.t = 0.0

    def now(self) -> float:
        return self.t

    def advance(self, dt: float) -> None:
        self.robot.step(dt)
        self.t += dt
        self.w.step(self.t, self.robot.tcp())

    def observe(self):
        return self.w.wrist_detect(self.robot.tcp())

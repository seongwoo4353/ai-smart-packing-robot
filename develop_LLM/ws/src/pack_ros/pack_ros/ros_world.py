"""지휘(Conductor)의 현장(Field) 실물 쪽 (설계 4장 RosWorld).

RosWorld     실물: 로봇 = RosRobot (speedl · TCP · 그리퍼), 관측 = observer_node 최신 영상 (없으면 None)
MirrorWorld  에뮬레이터 시험: 팔은 진짜(에뮬레이터)로 움직이고, 물건 · 손목 카메라 · 그리퍼는 가상 (pack_sim)
             → 카메라 · 물건 없이도 speedl 폐루프 · 노드 · UI 를 끝까지 돌려 본다 (설계 6장 S6)
시계         RealClock: 실제 시간에 맞춰 기다림 (dt 마다) · TickClock: 시험용 (기다리지 않고 hook(dt) 부름)
취소         cancel(threading.Event) 이 서면 advance 가 Cancelled 를 던진다 → 지휘가 멈추고 orchestrator 가 0 속도
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np


class Cancelled(Exception):
    """사용자 정지 · 취소 (/voice/command stop · /pack 취소)."""


class RealClock:
    def __init__(self):
        self.t0 = time.monotonic()
        self.next = 0.0

    def now(self) -> float:
        return time.monotonic() - self.t0

    def wait(self, dt: float) -> None:
        self.next = max(self.next + dt, self.now())        # 늦으면 따라잡지 않고 지금부터 (몰아서 보내지 않음)
        rest = self.next - self.now()
        if rest > 0:
            time.sleep(rest)


class TickClock:
    def __init__(self, hook: Optional[Callable[[float], None]] = None):
        self.t, self.hook = 0.0, hook

    def now(self) -> float:
        return self.t

    def wait(self, dt: float) -> None:
        if self.hook is not None:
            self.hook(dt)
        self.t += dt


class RosWorld:
    def __init__(self, robot, observer: Callable[[], Optional[tuple]], table_z: float, intr,
                 clock=None, cancel: Optional[threading.Event] = None):
        self.robot, self.observer, self.table_z, self.intr = robot, observer, float(table_z), intr
        self.clock = clock or RealClock()
        self.cancel = cancel or threading.Event()

    def now(self) -> float:
        return self.clock.now()

    def advance(self, dt: float) -> None:
        if self.cancel.is_set():
            raise Cancelled("사용자 정지")
        self.clock.wait(dt)

    def observe(self):
        return self.observer()


def _mirror_robot_cls():
    from pack_sim.robot import SimRobot

    class MirrorRobot(SimRobot):
        """손 위치 · 방향은 팔(에뮬레이터)에서 읽고, speedl 은 팔로 보낸다. 잡기 · 놓기 · 밀기는 가상 물건에."""

        def __init__(self, world, arm):
            super().__init__(world, tcp=arm.tcp(), yaw=arm.yaw())
            self.arm = arm

        def tcp(self) -> np.ndarray:
            return np.asarray(self.arm.tcp(), float)

        def yaw(self) -> float:
            return float(self.arm.yaw())

        def speedl(self, v, t: float) -> None:
            self.n_cmd += 1
            self.arm.speedl(np.asarray(v, float), t)

        def sync(self, dt: float) -> None:
            old = self.p.copy()
            self.p, self._yaw = self.tcp(), self.yaw()
            self.t += dt
            self.carry(old)

    return MirrorRobot


class MirrorWorld:
    def __init__(self, world, arm, clock=None, cancel: Optional[threading.Event] = None):
        from pack_sim.world import WRIST
        self.w = world
        self.robot = _mirror_robot_cls()(world, arm)
        self.table_z = world.truth.table_z
        self.intr = WRIST
        self.clock = clock or RealClock()
        self.cancel = cancel or threading.Event()

    def now(self) -> float:
        return self.clock.now()

    def advance(self, dt: float) -> None:
        if self.cancel.is_set():
            raise Cancelled("사용자 정지")
        self.clock.wait(dt)
        self.robot.sync(dt)
        self.w.step(self.now(), self.robot.tcp())

    def observe(self):
        return self.w.wrist_detect(self.robot.tcp())


@dataclass
class Shifted:
    """가상 상황을 실물 좌표(작업대 · 상자 자리)로 옮긴 것 (에뮬레이터 시험용)."""
    world: object
    catalog: dict
    order: dict
    boxes: list
    box_at: tuple
    pickup: tuple
    place_errors: list


def shifted(sc, dx: float, dy: float, table_z: float, pickup=None, box_at=None):
    """pack_sim.scenarios.Scenario 를 (dx, dy) 로 옮기고 작업대 높이를 table_z 로. ConductorConfig.pickup 도 같이.
    box_at: 상자 원점 (x, y, yaw) 따로 (실물은 상자가 물건과 다른 쪽, 팔이 닿는 곳). 없으면 같이 옮김."""
    from pack_core.orchestrator.conductor import ConductorConfig
    from pack_core.world.scene import Scene
    from pack_sim.world import SimWorld

    objs = [o.moved(dx, dy) for o in sc.world.truth.objects]
    world = SimWorld(Scene(float(table_z), objs), faults=sc.world.faults, seed=0)
    x0, x1, y0, y1 = pickup or ConductorConfig().pickup
    box = tuple(box_at) if box_at is not None else (sc.box_at[0] + dx, sc.box_at[1] + dy, sc.box_at[2])
    return Shifted(world, sc.catalog, sc.order, sc.boxes, box,
                   (x0 + dx, x1 + dx, y0 + dy, y1 + dy), list(sc.place_errors))

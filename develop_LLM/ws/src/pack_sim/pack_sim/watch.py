"""손목 카메라로 둘러보며 추적 · 수령 공간 격자 갱신 (설계 S2, 케이스 1 · A · 2 · 3 · 5 를 가상으로 재현).

카메라 경로(시각 → TCP) 를 따라 dt 마다: 고장 발동 → 가상 검출 → 믿음 렌더로 보임 판정 → 추적 갱신 → 격자 갱신.
로봇 코드 쪽(pack_core)은 진짜 장면을 모르고 검출 · 깊이 · 카메라 자세만 받는다.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Sequence

import numpy as np

from pack_core.world.grid import PickupGrid
from pack_core.world.track import Event, Tracker
from pack_core.world.track_view import render_visibility

from .world import WRIST, SimWorld

Path = Callable[[float], Sequence[float]]       # 시각 s → TCP (x, y, z) mm


@dataclass
class WatchResult:
    events: list[Event] = field(default_factory=list)
    frames: int = 0
    fired: list[str] = field(default_factory=list)

    def kinds(self, track: str | None = None) -> list[str]:
        return [e.kind for e in self.events if track is None or e.track == track]


def sweep(points: Sequence[Sequence[float]], seconds_per_leg: float) -> Path:
    """점들을 차례로 직선으로 잇는 경로 (끝에서 멈춤)."""
    pts = np.asarray(points, float)

    def at(t: float):
        k = min(int(t // seconds_per_leg), len(pts) - 2)
        a = min(max((t - k * seconds_per_leg) / seconds_per_leg, 0.0), 1.0)
        return pts[k] + a * (pts[k + 1] - pts[k])
    return at


def hold(p: Sequence[float]) -> Path:
    return lambda t: np.asarray(p, float)


def watch(world: SimWorld, tracker: Tracker, path: Path, t0: float, t1: float, dt: float = 0.1,
          grid: PickupGrid | None = None, render=None) -> WatchResult:
    out = WatchResult()
    t = t0
    prev = np.asarray(path(t0), float)
    while t <= t1 + 1e-9:
        tcp = np.asarray(path(t), float)
        speed = float(np.linalg.norm(tcp - prev) / dt) if t > t0 else 0.0     # 시뮬레이터가 아는 명령 속도
        prev = tcp
        world.step(t, tcp)
        dets, depth, pose = world.wrist_detect(tcp)
        vis = render_visibility(tracker, WRIST, pose, world.truth.table_z, render=render,
                                meas=depth, noise=world.noise)
        out.events += tracker.step(t, dets, vis, cam_speed=speed)
        if grid is not None:
            grid.integrate(depth, WRIST, pose)
        out.frames += 1
        t += dt
    out.fired = list(world.fired)
    return out

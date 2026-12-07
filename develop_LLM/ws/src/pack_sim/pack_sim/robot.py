"""가상 로봇 (설계 S4 · S6 의 mock): speedl 감시 · 가속 한도 · RG2 잡힘 · 든 물건 · 밀기.

speedl(v, t): v 를 t 초 동안 유지하고, 다시 안 오면 스스로 0 으로 (실물 speedl 의 time 인자와 같은 감시).
가속 한도 a_max 로 명령 속도를 따라간다 (실물 지연 · 감속 흉내).
gripper_close(): TCP 근처 진짜 물건을 SimWorld.grasp_ok 로 판정 → 잡히면 그 물건이 TCP 를 따라 움직임.
gripper_open(): 든 물건을 그 자리 아래 받침(작업대 · 다른 물건 윗면) 위에 내려놓음. 고장 place_error 가 있으면 어긋나게.
밀기: TCP 가 물건 옆면(손가락 반폭 포함) 안으로 들어가면 그 물건을 TCP 이동만큼 민다.
"""
from __future__ import annotations

import math

import numpy as np

from pack_core.world.scene import Obj

from .world import SimWorld


class SimRobot:
    def __init__(self, world: SimWorld, tcp=(0.0, 0.0, 300.0), yaw: float = 0.0, a_max: float = 800.0,
                 grasp_depth: float = 20.0, finger_r: float = 8.0):
        self.w = world
        self.p = np.asarray(tcp, float)
        self._yaw = yaw
        self.v = np.zeros(4)
        self.cmd = np.zeros(4)
        self.cmd_until = 0.0
        self.t = 0.0
        self.a_max = a_max
        self.grasp_depth = grasp_depth
        self.finger_r = finger_r
        self.open_mm = 100.0
        self.held: str | None = None
        self._held_off = np.zeros(2)
        self._held_dz = 0.0
        self.place_errors: list[tuple[float, float, float]] = []   # 다음 놓기들에 더할 (dx, dy, dyaw)
        self.n_cmd = 0

    # ---------------------------------------------------------------- Robot 함수
    def tcp(self) -> np.ndarray:
        return self.p.copy()

    def yaw(self) -> float:
        return self._yaw

    def speedl(self, v, t: float) -> None:
        self.cmd = np.asarray(v, float)
        self.cmd_until = self.t + t
        self.n_cmd += 1

    def gripper_open(self, width_mm: float) -> None:
        self.open_mm = width_mm
        if self.held is not None:
            self._release()

    def gripper_close(self) -> tuple[bool, float]:
        ob = self._nearest()
        if ob is None:
            return False, 0.0
        ok, _ = self.w.grasp_ok(self.p, self._yaw, ob.id, max(self.open_mm, ob.dims[1] + 1.0))
        top = self.w.truth.table_z + ob.z + ob.dims[2]
        if not ok or not (top - ob.dims[2] <= self.p[2] <= top):
            return False, 0.0
        self.held = ob.id
        self._held_off = np.array([ob.x, ob.y]) - self.p[:2]
        self._held_dz = (self.w.truth.table_z + ob.z) - self.p[2]
        self._held_dyaw = ob.yaw - self._yaw
        self._held_yaw0 = self._yaw
        return True, float(ob.dims[1])

    # ---------------------------------------------------------------- 시뮬레이션
    def step(self, dt: float) -> None:
        want = self.cmd if self.t < self.cmd_until else np.zeros(4)
        dv = want[:3] - self.v[:3]
        lim = self.a_max * dt
        n = float(np.linalg.norm(dv))
        self.v[:3] += dv if n <= lim else dv * (lim / n)
        self.v[3] = want[3]
        old = self.p.copy()
        self.p = self.p + self.v[:3] * dt
        self._yaw += self.v[3] * dt
        self.t += dt
        self.carry(old)

    def carry(self, old: np.ndarray) -> None:
        """손이 old → self.p 로 움직인 뒤: 든 물건은 따라오고, 안 들었으면 손가락에 닿은 물건을 민다."""
        if self.held is not None:
            ob = self.w.truth.get(self.held)
            r = self._yaw - self._held_yaw0                      # 잡은 뒤 돈 만큼 물건 · 잡은 점 어긋남도 돔
            c, s = math.cos(r), math.sin(r)
            off = np.array([c * self._held_off[0] - s * self._held_off[1], s * self._held_off[0] + c * self._held_off[1]])
            self.w.truth = self.w.truth.with_obj(Obj(ob.id, ob.dims, self.p[0] + off[0], self.p[1] + off[1],
                                                     self._yaw + self._held_dyaw,
                                                     self.p[2] + self._held_dz - self.w.truth.table_z))
        else:
            self._push(old)

    def _nearest(self) -> Obj | None:
        best, bd = None, 1e9
        for ob in self.w.truth.objects:
            if ob.id.startswith("hand"):
                continue
            d = math.hypot(ob.x - self.p[0], ob.y - self.p[1])
            if d < bd and d < max(ob.dims[:2]) / 2:
                best, bd = ob, d
        return best

    def _release(self) -> None:
        ob = self.w.truth.get(self.held)
        self.held = None
        dx, dy, dyaw = self.place_errors.pop(0) if self.place_errors else (0.0, 0.0, 0.0)
        nx, ny = ob.x + dx, ob.y + dy
        bottom = ob.z
        support = 0.0
        moved = Obj(ob.id, ob.dims, nx, ny, ob.yaw + dyaw, 0.0)
        poly = moved.corners_xy()
        for q in self.w.truth.objects:
            if q.id == ob.id or q.id.startswith("hand"):
                continue
            top = q.z + q.dims[2]
            if top <= bottom + 1.0 and _overlap(poly, q.corners_xy()):
                support = max(support, top)
        self.w.truth = self.w.truth.with_obj(Obj(ob.id, ob.dims, nx, ny, ob.yaw + dyaw, support))

    def _push(self, old: np.ndarray) -> None:
        d = self.p[:2] - old[:2]
        if float(np.hypot(*d)) < 1e-6:
            return
        for ob in list(self.w.truth.objects):
            if ob.id.startswith("hand"):
                continue
            z0 = self.w.truth.table_z + ob.z
            if not (z0 <= self.p[2] <= z0 + ob.dims[2]):
                continue
            c, s = math.cos(ob.yaw), math.sin(ob.yaw)
            rel = self.p[:2] - (ob.x, ob.y)
            lx, ly = rel[0] * c + rel[1] * s, -rel[0] * s + rel[1] * c
            if abs(lx) <= ob.dims[0] / 2 + self.finger_r and abs(ly) <= ob.dims[1] / 2 + self.finger_r:
                self.w.truth = self.w.truth.with_obj(ob.moved(float(d[0]), float(d[1])))


def _overlap(a: np.ndarray, b: np.ndarray) -> bool:
    """볼록 사각형 둘 겹침 (분리축)."""
    for poly in (a, b):
        for i in range(4):
            e = poly[(i + 1) % 4] - poly[i]
            n = np.array([-e[1], e[0]])
            pa, pb = a @ n, b @ n
            if pa.max() <= pb.min() + 1e-6 or pb.max() <= pa.min() + 1e-6:
                return False
    return True

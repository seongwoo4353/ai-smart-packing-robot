"""스킬 실행기 (설계 1장 ⑤ 동작, 케이스 0 · 1 · 4 · 9, 6장 S4). ROS 무관 — 매 틱 속도 명령만 계산한다.

스킬 = 구간(segment) 몇 개. 구간마다 설정 속도 v_seg (구간 설정 값), 실제 속도 = v_seg · s_lidar · s_ui.
  이동: 목표 쪽으로 일정 속도, 끝에서만 감속 v = min(v_seg, √(2 a d)) · û
  방향 고침: 목표가 움직이면 û 를 바꾸되 한 틱에 ω_max · dt 만큼만 돈다 (멈추지 않음)
  커밋: 하강 중 남은 거리 d ≤ d_commit 이면 목표를 얼리고 끝까지 (손목 카메라가 윗면을 못 봄)
명령 = (vx, vy, vz, wz) mm/s · rad/s. 실물은 speedl(v, a, time=0.1 s) 를 20 ms 마다 다시 보낸다 (끊기면 스스로 멈춤).
계획 버전 (케이스 9): offer(new) — 지금 스킬이 새 계획에도 그대로면 끝까지 하고 스킬 경계에서 갈아탐,
  아니면 바로 대기 자세(위로 빼기) 뒤 새 계획 첫 스킬.
스킬 결과: ok · GRASP_FAILED · TARGET_GONE · ABORTED (상위 = 지휘가 사건 사다리로 처리).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Protocol

import numpy as np

from ..planning.plan import Plan, Skill


@dataclass(frozen=True)
class SegmentSpeeds:
    """구간 설정 값 (mm/s). 조정 값 저장소(store.py)의 motion.seg.* 로 바꿀 수 있게 이름을 맞춤."""
    transit: float = 150.0
    approach: float = 60.0
    commit: float = 25.0
    lift: float = 120.0
    place: float = 40.0
    push: float = 15.0
    retreat: float = 120.0
    look: float = 150.0


@dataclass(frozen=True)
class SkillConfig:
    speeds: SegmentSpeeds = SegmentSpeeds()
    a_max: float = 300.0             # mm/s² 끝 감속
    omega_max: float = math.radians(90.0)   # rad/s 이동 방향 회전 한도
    yaw_rate: float = math.radians(90.0)
    yaw_gain: float = 4.0            # 1/s 손목 각 비례 이득 (dy/dt 로 바로 맞추면 명령 지연에 넘쳐 흔들림, 12-01)
    yaw_tol: float = math.radians(0.5)   # 이 안이면 각도 맞음
    safe_h: float = 250.0            # 작업대 위 이동 높이 (TCP)
    d_commit: float = 40.0
    grasp_depth: float = 20.0
    drop_gap: float = 2.0            # 놓을 때 바닥에서 띄우는 높이
    arrive: float = 1.0
    finger_r: float = 8.0            # 밀 때 손가락 반폭
    look_h: float = 300.0
    look_dwell_s: float = 0.4
    gripper_s: float = 0.3


class Robot(Protocol):
    def tcp(self) -> np.ndarray: ...                     # (x, y, z) mm
    def yaw(self) -> float: ...
    def speedl(self, v: np.ndarray, t: float) -> None: ...   # v = (vx, vy, vz, wz)
    def gripper_close(self) -> tuple[bool, float]: ...   # (잡힘 비트, 폭)
    def gripper_open(self, width_mm: float) -> None: ...


Target = Callable[[str], "tuple | None"]   # 트랙 id → (x, y, 윗면 z, yaw[, 바닥 높이]) · 잃으면 None


@dataclass
class Outcome:
    skill: Skill
    result: str                      # ok · GRASP_FAILED · TARGET_GONE · ABORTED
    t: float
    data: dict = field(default_factory=dict)


def _sat(v: np.ndarray, vmax: float) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v if n <= vmax or n == 0 else v * (vmax / n)


class SkillExecutor:
    def __init__(self, robot: Robot, table_z: float, cfg: SkillConfig | None = None):
        self.r = robot
        self.table_z = table_z
        self.cfg = cfg or SkillConfig()
        self.plan: Plan | None = None
        self.pending: Plan | None = None
        self._pending_skills: list[Skill] = []
        self.queue: list[Skill] = []
        self.done: list[str] = []            # 끝난 (스킬 종류, 물건) — 버전 갈아탈 때 남은 것 계산
        self.cur: Skill | None = None
        self.seg = ""
        self.seg_t = 0.0
        self.goal: np.ndarray | None = None
        self.dir = np.zeros(3)
        self.held: str | None = None
        self.held_h = 0.0
        self.held_gd = 0.0
        self.scale = 1.0                     # s_lidar · s_ui
        self.target: Target = lambda tid: None
        self.outcomes: list[Outcome] = []
        self.log: list[tuple[float, str, str]] = []
        self.t = 0.0
        self._ctx: dict = {}

    # ---------------------------------------------------------------- 계획
    def load(self, plan: Plan, skills: list[Skill] | None = None) -> None:
        self.plan = plan
        self.queue = list(skills if skills is not None else plan.skills)

    def push_front(self, skills: list[Skill]) -> None:
        """지휘가 끼워 넣는 스킬 (고치기 · 보러 가기 · 임시 자리)."""
        self.queue = list(skills) + self.queue

    def offer(self, new: Plan, remaining: list[Skill]) -> str:
        """케이스 9. remaining = 새 계획에서 아직 안 한 스킬 (지금 스킬 포함).
        반환: switch (쉬고 있어 바로) · keep (지금 스킬 유효 → 끝까지, 경계에서) · now (무효 → 대기 자세)."""
        self.pending, self._pending_skills = new, list(remaining)
        if self.cur is None:
            self._switch()
            return "switch"
        if remaining and remaining[0].kind == self.cur.kind and remaining[0].item == self.cur.item:
            self._pending_skills = list(remaining[1:])
            return "keep"
        self._abort("새 계획에서 지금 스킬 무효")
        return "now"

    def _switch(self) -> None:
        if self.pending is not None:
            self.plan, self.queue = self.pending, list(self._pending_skills)
            self.pending = None
            self.log.append((self.t, "plan", f"v{self.plan.version} 로 갈아탐"))

    # ---------------------------------------------------------------- 틱
    @property
    def busy(self) -> bool:
        return self.cur is not None or bool(self.queue)

    def tick(self, t: float, dt: float) -> np.ndarray:
        self.t = t
        if self.cur is None:
            self._switch()
            if not self.queue:
                return self._send(np.zeros(4))
            self.cur = self.queue.pop(0)
            self._start(self.cur)
        v = self._step(dt)
        return self._send(v)

    def _send(self, v: np.ndarray) -> np.ndarray:
        v = np.asarray(v, float)
        out = np.r_[v[:3] * self.scale, v[3] if len(v) > 3 else 0.0]
        self.r.speedl(out, 0.1)
        return out

    def _set(self, seg: str, goal=None) -> None:
        self.seg, self.seg_t = seg, self.t
        if goal is not None:
            self.goal = np.asarray(goal, float)
        self.log.append((self.t, self.cur.kind if self.cur else "-", seg))

    def _finish(self, result: str, **data) -> None:
        self.outcomes.append(Outcome(self.cur, result, self.t, data))
        if result == "ok":
            self.done.append(f"{self.cur.kind}:{self.cur.item}")
        self.cur, self.seg = None, ""

    def _abort(self, why: str) -> None:
        """대기 자세: 커밋 중이어도 위로 빼기. 끝나면 ABORTED."""
        if self.cur is None:
            return
        p = self.r.tcp()
        self._ctx["abort_why"] = why
        self._set("WAIT", (p[0], p[1], self.table_z + self.cfg.safe_h))

    # ---------------------------------------------------------------- 이동 기본
    def _goto(self, dt: float, vseg: float, yaw_goal: float | None = None) -> tuple[np.ndarray, bool]:
        c = self.cfg
        p = self.r.tcp()
        e = self.goal - p
        d = float(np.linalg.norm(e))
        wz = 0.0
        if yaw_goal is not None:
            dy = (yaw_goal - self.r.yaw() + math.pi / 2) % math.pi - math.pi / 2     # 그리퍼는 180° 대칭
            wz = 0.0 if abs(dy) <= c.yaw_tol else float(np.clip(c.yaw_gain * dy, -c.yaw_rate, c.yaw_rate))
        if d <= c.arrive:
            self.dir = np.zeros(3)
            return np.r_[np.zeros(3), wz], wz == 0.0 or yaw_goal is None
        want = e / d
        if np.linalg.norm(self.dir) > 0:                   # 방향 회전 한도 (멈추지 않고 돌기)
            ang = math.acos(float(np.clip(self.dir @ want, -1.0, 1.0)))
            lim = c.omega_max * dt
            if ang > lim:
                axis = want - (self.dir @ want) * self.dir
                n = np.linalg.norm(axis)
                want = self.dir * math.cos(lim) + (axis / n) * math.sin(lim) if n > 1e-9 else want
        self.dir = want
        speed = min(vseg, math.sqrt(2 * c.a_max * d), d / max(dt, 1e-3))
        return np.r_[want * speed, wz], False

    # ---------------------------------------------------------------- 스킬
    def _start(self, s: Skill) -> None:
        c = self.cfg
        self._ctx = {}
        self.dir = np.zeros(3)
        safe = self.table_z + c.safe_h
        p = self.r.tcp()
        if p[2] < safe - 5:                                # 낮으면 먼저 위로
            self._ctx["after_rise"] = True
            self._set("RISE", (p[0], p[1], safe))
            return
        self._begin(s)

    def _begin(self, s: Skill) -> None:
        c = self.cfg
        safe = self.table_z + c.safe_h
        if s.kind in ("pick",):
            tg = self.target(s.data.get("track", s.item))
            if tg is None:
                self._finish("TARGET_GONE")
                return
            self.r.gripper_open(s.data.get("open_mm", 100.0))
            self._set("TRANSIT", (tg[0], tg[1], safe))
        elif s.kind in ("place", "stash"):
            x, y, z, yaw = self._place_goal(s)
            self._ctx["place"] = (x, y, z, yaw)
            self._set("TRANSIT", (x, y, safe))
        elif s.kind == "push":
            a, b = self._push_line(s)
            self._ctx["push"] = (a, b)
            self._set("TRANSIT", (a[0], a[1], safe))
            self.r.gripper_open(0.0)
        elif s.kind == "look":
            x, y = s.data["xy"]
            self._set("TRANSIT", (x, y, self.table_z + s.data.get("h", c.look_h)))
        else:
            raise ValueError(s.kind)

    def _place_goal(self, s: Skill):
        c = self.cfg
        if s.kind == "stash":
            x, y = s.data["xy"]
            yaw, bottom = s.data.get("yaw", 0.0), self.table_z
        else:
            x, y, bottom = self.plan.slot_center(s.item)
            yaw = self.plan.slot_yaw(s.item)
            off = s.data.get("offset_mm", 0.0)
            if off:
                if s.data.get("offset_axis", 0) == 0:
                    x += off
                else:
                    y += off
        z = bottom + self.held_h - self.held_gd + c.drop_gap
        return x, y, z, yaw

    def _grasp_depth(self, tg) -> float:
        """잡는 깊이: 낮은 물건은 높이의 60% 까지만 (작업대 · 아래 물건에 손가락이 닿지 않게)."""
        h = tg[2] - self.table_z - (tg[4] if len(tg) > 4 else 0.0)
        return min(self.cfg.grasp_depth, 0.6 * max(h, 1.0))

    def _push_line(self, s: Skill):
        """미는 선: 물건 (원점 반대쪽 옆면 + 손가락 반폭) → 자리까지 dist."""
        c = self.cfg
        p = self.plan.placements[s.item]
        x, y, bottom = self.plan.slot_center(s.item)
        ax, dist = s.data["axis"], s.data["dist_mm"]
        half = p.size_mm[ax] / 2 + c.finger_r
        h = bottom + min(p.size_mm[2] * 0.5, p.size_mm[2] - 5.0)
        u = np.array([1.0, 0.0]) if ax == 0 else np.array([0.0, 1.0])
        u = u * -float(s.data.get("sign", -1.0))          # sign = 미는 방향 (기본 −: 원점 쪽). u = 손가락이 서는 쪽
        start = np.array([x, y]) + u * (dist + half + 2.0)
        end = np.array([x, y]) + u * half
        return (start[0], start[1], h), (end[0], end[1], h)

    def _step(self, dt: float) -> np.ndarray:
        c, s, S = self.cfg, self.cur, self.cfg.speeds
        safe = self.table_z + c.safe_h
        if self.seg == "WAIT":
            v, ok = self._goto(dt, S.retreat)
            if ok:
                self._finish("ABORTED", why=self._ctx.get("abort_why", ""))
            return v
        if self.seg == "RISE":
            v, ok = self._goto(dt, S.lift)
            if ok:
                self._begin(s)
            return v
        if s.kind == "pick":
            tid = s.data.get("track", s.item)
            if self.seg in ("TRANSIT", "DESCEND"):
                tg = self.target(tid)
                if tg is None:
                    self._ctx["gone"] = True
                    self._abort("목표 트랙 잃음")
                    self._ctx["abort_why"] = "TARGET_GONE"
                    return np.zeros(4)
                self._ctx["tg"] = tg
                if self.seg == "TRANSIT":
                    self.goal = np.array([tg[0], tg[1], safe])
                    v, ok = self._goto(dt, S.transit, tg[3])
                    if ok:
                        self._set("DESCEND")
                    return v
                gd = self._grasp_depth(tg)
                self.goal = np.array([tg[0], tg[1], tg[2] - gd])
                if float(np.linalg.norm(self.goal - self.r.tcp())) <= c.d_commit:
                    self._set("COMMIT")
                v, _ = self._goto(dt, S.approach, tg[3])
                return v
            if self.seg == "COMMIT":
                v, ok = self._goto(dt, S.commit)
                if ok:
                    self._set("CLOSE")
                return v
            if self.seg == "CLOSE":
                if self.t - self.seg_t >= c.gripper_s:
                    grasped, width = self.r.gripper_close()
                    if not grasped:
                        self.r.gripper_open(s.data.get("open_mm", 100.0))
                        self._ctx["fail"] = True
                        self._set("LIFT", (*self.r.tcp()[:2], safe))
                        return np.zeros(4)
                    self.held = s.item
                    tg = self._ctx.get("tg")
                    self.held_h = (tg[2] - self.table_z) if tg else 50.0
                    self.held_gd = self._grasp_depth(tg) if tg else c.grasp_depth
                    self._ctx["width"] = width
                    self._set("LIFT", (*self.r.tcp()[:2], safe))
                return np.zeros(4)
            if self.seg == "LIFT":
                v, ok = self._goto(dt, S.lift)
                if ok:
                    if self._ctx.get("fail"):
                        self._finish("GRASP_FAILED")
                    else:
                        self._finish("ok", width=self._ctx.get("width"))
                return v
        if s.kind in ("place", "stash"):
            x, y, z, yaw = self._ctx["place"]
            if self.seg == "TRANSIT":
                v, ok = self._goto(dt, S.transit, yaw)
                if ok:
                    self._set("DESCEND", (x, y, z))
                return v
            if self.seg == "DESCEND":
                v, ok = self._goto(dt, S.place)
                if ok:
                    self._set("OPEN")
                return v
            if self.seg == "OPEN":
                if self.t - self.seg_t >= c.gripper_s:
                    self.r.gripper_open(s.data.get("open_mm", 100.0))
                    self.held = None
                    self._set("RETREAT", (x, y, safe))
                return np.zeros(4)
            if self.seg == "RETREAT":
                v, ok = self._goto(dt, S.retreat)
                if ok:
                    self._finish("ok", xy=(x, y))
                return v
        if s.kind == "push":
            a, b = self._ctx["push"]
            if self.seg == "TRANSIT":
                v, ok = self._goto(dt, S.transit)
                if ok:
                    self._set("DESCEND", a)
                return v
            if self.seg == "DESCEND":
                v, ok = self._goto(dt, S.place)
                if ok:
                    self._set("PUSH", b)
                return v
            if self.seg == "PUSH":
                v, ok = self._goto(dt, S.push)
                if ok:
                    self._set("RETREAT", (b[0], b[1], safe))
                return v
            if self.seg == "RETREAT":
                v, ok = self._goto(dt, S.retreat)
                if ok:
                    self._finish("ok")
                return v
        if s.kind == "look":
            if self.seg == "TRANSIT":
                v, ok = self._goto(dt, S.look)
                if ok:
                    self._set("DWELL")
                return v
            if self.seg == "DWELL":
                if self.t - self.seg_t >= c.look_dwell_s:
                    self._finish("ok")
                return np.zeros(4)
        raise RuntimeError(f"{s.kind} {self.seg}")

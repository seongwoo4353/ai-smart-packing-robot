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
    wait_timeout_s: float = 10.0     # 대기 자세(중단 뒤 위로 빼기)를 이 안에 못 맞추면 그 자리에서 멈추고 WAIT_TIMEOUT [튜닝]
    k_pos: float = 4.0               # 1/s 위치 비례 이득: 속도 벡터 = 남은 차이 × k_pos (가까울수록 작게, yaw_gain 과 같은 값) [튜닝]
    yaw_rate: float = math.radians(90.0)
    yaw_gain: float = 4.0            # 1/s 손목 각 비례 이득 (dy/dt 로 바로 맞추면 명령 지연에 넘쳐 흔들림, 12-01)
    yaw_tol: float = math.radians(0.5)   # 이 안이면 각도 맞음
    yaw_relatch: float = math.radians(15.0)   # 집으러 갈 때 손목 목표 각은 고정, 트랙 yaw 가 이만큼 넘게 바뀔 때만 갱신 [튜닝]
    yaw_relatch_max: int = 2         # 한 번 집는 동안 손목 목표 각을 다시 잡는 최대 횟수 [튜닝]
    xy_relatch_mm: float = 10.0      # 접근점(TRANSIT) xy 도 고정: 트랙이 이만큼 넘게 옮겨질 때만 갱신 (측정 흔들림 쫓지 않음) [튜닝]
    transit_timeout_s: float = 20.0  # 접근점(집기 TRANSIT)에 이 안에 못 맞추면 중단 → 재관측 · 재계획 (빙글빙글 방지) [튜닝]
    commit_timeout_s: float = 4.0    # 집기 마지막 하강(COMMIT)이 이 안에 안 끝나면 (바닥 한계 · 막힘) 멈춰 기다리지 않음 [튜닝]
    stall_s: float = 3.0             # 밀기 하강 · 밀기 · 놓기 하강에서 이 시간 동안 stall_mm 도 못 가까워지면 '막힘' (12-03 실물: 밀기 하강이
                                     #  손끝 45.6 에서 막혀 목표 42 까지 3.7 mm 남긴 채 1 분 넘게 아래로 누름) [튜닝]
    stall_mm: float = 1.0
    commit_close_mm: float = 4.0     # 그때 목표와 이 안이면 그 자리에서 쥠, 아니면 중단 (12-02 실물: 1.9 mm 위에서 무한 대기) [튜닝]
    safe_h: float = 250.0            # 작업대 위 이동 높이 (TCP)
    carry_floor_h: float = 0.0       # 든 채 이동할 때 든 물건 바닥이 작업대 위 이 높이 이상 (0 = 끔, 실물은 node 가 상자 벽 + 여유로 정함)
                                     #  12-03 실물: 초코비(129)를 safe_h 250 으로 옮기다 상자 벽에 걸림 → 든 물건 길이만큼 더 올림
    d_commit: float = 40.0
    grasp_depth: float = 20.0
    drop_gap: float = 2.0            # 놓을 때 바닥에서 띄우는 높이
    arrive: float = 1.0
    finger_r: float = 8.0            # 밀 때 손가락 반폭
    look_h: float = 300.0
    look_dwell_s: float = 0.4
    gripper_s: float = 0.3
    # 집기 직전 확인 (12-01): 접근점에서 멈춤 → settle → 그 뒤에 찍힌 (느릴 때) 새 관측으로 목표 확인. 실물만 켬.
    precheck: bool = False
    precheck_settle_s: float = 0.4   # [미정: 실측] 멈춘 뒤 흔들림 · 영상 지연이 가라앉는 시간
    precheck_timeout_s: float = 2.0  # 이 안에 새 관측이 없으면 집지 않음
    precheck_no_frame_go: bool = True   # 접근점에서 새 관측이 없어도 대상 트랙이 살아 있으면(확인된 위치) 그대로 내려감
                                        #  (12-02 실물: 접근점에서는 카메라 옆 오프셋 때문에 물체가 화면 끝에 걸려 못 잼 →
                                        #   다시 찾기 ↔ 접근 왕복). 새 관측이 '움직였다'고 하면 여전히 멈춤 (PRECHECK_MOVED)
    precheck_max_shift_mm: float = 25.0   # 새 위치가 이전 목표에서 이보다 멀면 집지 않고 재관측 · 재계획
    # 내려놓기 직전 확인 (12-02, docs/2026-12-02-상자확인-설계.md 2단계): 상자 위 안전 높이에서 멈춤 → settle →
    # 새 관측으로 상자 안 물건 확인 (든 물건이 가린 곳은 뺌). 실물만 켬.
    # 놓을 때 벌림 (12-04): 집을 때 읽은 폭 + 계획 여유. 최소 여유 · 최대 벌림
    open_min_extra_mm: float = 6.0   # 한쪽 3 mm (GripperSpec.release_min_mm × 2) [튜닝]
    max_open_mm: float = 110.0
    hover_check: bool = False
    hover_settle_s: float = 0.4
    hover_timeout_s: float = 3.0     # 이 안에 판정 못 하면 '확인 못 함' 기록 후 놓음 (직전 상자 확인을 믿음)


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
        self.held_w: float | None = None     # 집을 때 실제로 읽은 쥔 폭 (놓을 때 이보다 넓게 열어야 놓임, 12-04)
        self.scale = 1.0                     # s_lidar · s_ui
        self.target: Target = lambda tid: None
        # 집기 직전 확인용: (트랙 id, 이 시각 뒤 관측) → 새 목표 (x, y, 윗면 z, yaw[, 바닥]) 또는 None. 없으면 확인 생략
        self.fresh: "Callable[[str, float], tuple | None] | None" = None
        # 내려놓기 직전 확인: (물건, 이 시각 뒤 관측, 옆으로 옮겨 봤나) → None(기다림) · (상태, 이유[, xy]).
        # 상태 ok · view(그 xy 로 옮겨 다시 봄) · shift · bad. 없으면 확인 생략
        self.hover: "Callable[[str, float, bool], tuple | None] | None" = None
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

    def _release_width(self, s: Skill) -> float:
        """놓을 때 벌림 폭. 계획 open_mm 은 계획 쥐는 폭 기준인데 실물이 읽는 폭은 그보다 넓을 수 있음
        (12-04 실물: 계획 50 · 읽은 59 → 틈 맞춘 56 으로 '열기' 가 오히려 닫음 → 물건을 든 채 올라감).
        → 집을 때 읽은 폭 + 계획 벌림 여유(open_extra_mm, 최소 open_min_extra_mm). 계획 값보다 좁게는 안 함."""
        c = self.cfg
        plan_open = float(s.data.get("open_mm", 100.0))
        if not self.held_w:
            return plan_open
        extra = max(float(s.data.get("open_extra_mm", c.open_min_extra_mm)), c.open_min_extra_mm)
        return min(max(plan_open, self.held_w + extra), c.max_open_mm)

    def _gripper_busy(self) -> bool:
        f = getattr(self.r, "gripper_busy", None)
        return bool(f()) if f is not None else False

    def _send(self, v: np.ndarray) -> np.ndarray:
        v = np.asarray(v, float)
        out = np.r_[v[:3] * self.scale, (v[3] if len(v) > 3 else 0.0) * self.scale]   # 회전도 게이트를 따름 (12-01: 정지 중 손목이 돌던 것)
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

    def _hover_go(self, x, y, z, safe) -> None:
        """내려놓기 직전 확인 끝 → 놓기. 옆으로 옮겨 봤으면 자리 위로 돌아와서 (TRANSIT) 내려감."""
        self._ctx["hovered"] = True
        if self._ctx.get("hover_moved"):
            self._set("TRANSIT", (x, y, safe))
        else:
            self._set("DESCEND", (x, y, z))

    def _safe(self) -> float:
        """이동 높이 (TCP z). 빈손이면 작업대 + safe_h, 들고 있으면 든 물건 바닥이 작업대 + carry_floor_h 이상이 되게 더 올림."""
        c = self.cfg
        z = self.table_z + c.safe_h
        if self.held is not None and c.carry_floor_h > 0:
            z = max(z, self.table_z + c.carry_floor_h + self.held_h - self.held_gd)
        return z

    def _abort(self, why: str) -> None:
        """대기 자세: 커밋 중이어도 위로 빼기. 끝나면 ABORTED."""
        if self.cur is None:
            return
        p = self.r.tcp()
        self._ctx["abort_why"] = why
        self._set("WAIT", (p[0], p[1], self._safe()))

    # ---------------------------------------------------------------- 이동 기본
    def _goto(self, dt: float, vseg: float, yaw_goal: float | None = None,
              period: float = math.pi) -> tuple[np.ndarray, bool]:
        c = self.cfg
        ceil = getattr(self.r, "tip_ceiling", None)          # 실물: 그 자리에서 팔이 올릴 수 있는 손끝 높이 (reach.py)
        if ceil is not None:
            top = float(ceil(float(self.goal[0]), float(self.goal[1])))
            if self.goal[2] > top:
                self.goal = np.array([self.goal[0], self.goal[1], top])
        p = self.r.tcp()
        e = self.goal - p
        d = float(np.linalg.norm(e))
        wz = 0.0
        if yaw_goal is not None:
            dy = (yaw_goal - self.r.yaw() + period / 2) % period - period / 2   # 그리퍼 180° · 정사각 물건 90° 대칭
            wz = 0.0 if abs(dy) <= c.yaw_tol else float(np.clip(c.yaw_gain * dy, -c.yaw_rate, c.yaw_rate))
        if d <= c.arrive:
            self.dir = np.zeros(3)
            return np.r_[np.zeros(3), wz], wz == 0.0 or yaw_goal is None
        # 속도 벡터는 늘 목표 쪽, 크기는 남은 거리에 비례 (12-02 실물: 예전 '방향 회전 한도'는 꺾는 동안 속도를 안 줄여
        # 회전 반경이 남은 거리보다 커져 목표 주위를 원으로 돌았음). 가감속 · 급변은 VelocityShaper 가 다듬는다.
        want = e / d
        self.dir = want
        speed = min(vseg, math.sqrt(2 * c.a_max * d), c.k_pos * d, d / max(dt, 1e-3))
        return np.r_[want * speed, wz], False

    def _pick_yaw(self, tg) -> tuple[float, float]:
        """집을 때 손목 목표 각 (고정) · 대칭 주기. 트랙 yaw 를 매 틱 쫓지 않는다 — 정사각 · 원통 물건은 측정 긴 변이
        프레임마다 바뀌고, 손목이 돌면 카메라도 돌아 측정이 또 흔들림 → 0.5° 를 못 맞춰 계속 돎 (12-02 실물 다이제).
        처음 본 각으로 고정하고, 대칭 주기로 접은 차이가 yaw_relatch 를 넘을 때만 갱신."""
        per = float(tg[5]) if len(tg) > 5 else math.pi
        y = float(tg[3])
        lat = self._ctx.get("yaw_latch")
        n = self._ctx.get("yaw_relatches", 0)
        if lat is None:
            self._ctx["yaw_latch"] = lat = y
        elif abs((y - lat + per / 2) % per - per / 2) > self.cfg.yaw_relatch and n < self.cfg.yaw_relatch_max:
            self._ctx["yaw_latch"], self._ctx["yaw_relatches"] = y, n + 1     # 원통처럼 yaw 가 무의미한 것도 끝이 있게
            lat = y
        return lat, per

    # ---------------------------------------------------------------- 스킬
    def _start(self, s: Skill) -> None:
        c = self.cfg
        self._ctx = {}
        self.dir = np.zeros(3)
        safe = self._safe()
        p = self.r.tcp()
        if p[2] < safe - 5:                                # 낮으면 먼저 위로
            self._ctx["after_rise"] = True
            self._set("RISE", (p[0], p[1], safe))
            return
        self._begin(s)

    def _begin(self, s: Skill) -> None:
        c = self.cfg
        safe = self._safe()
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

    def _stalled(self) -> bool:
        """지금 구간에서 목표까지 남은 거리가 stall_s 동안 stall_mm 도 안 줄었으면 True (무언가에 막힘)."""
        c = self.cfg
        d = float(np.linalg.norm(self.goal - self.r.tcp()))
        key = "stall_" + self.seg
        best, t0 = self._ctx.get(key, (None, self.t))
        if best is None or d < best - c.stall_mm:
            self._ctx[key] = (d, self.t)
            return False
        return self.t - t0 > c.stall_s

    def _push_line(self, s: Skill):
        """미는 선: 물건 (원점 반대쪽 옆면 + 손가락 반폭) → 자리까지 dist."""
        c = self.cfg
        p = self.plan.placements[s.item]
        x, y, bottom = self.plan.slot_center(s.item)
        ax, dist = s.data["axis"], s.data["dist_mm"]
        half = p.size_mm[ax] / 2 + c.finger_r
        h = bottom + min(p.size_mm[2] * 0.5, p.size_mm[2] - 5.0)
        h = max(h, self.plan.box_origin[2] + float(s.data.get("min_h_mm", 0.0)))   # 계획이 정한 최소 높이 (손가락 아래 물건 · 벽)
        u = np.array([1.0, 0.0]) if ax == 0 else np.array([0.0, 1.0])
        u = u * -float(s.data.get("sign", -1.0))          # sign = 미는 방향 (기본 −: 원점 쪽). u = 손가락이 서는 쪽
        start = np.array([x, y]) + u * (dist + half + 2.0)
        end = np.array([x, y]) + u * half
        return (start[0], start[1], h), (end[0], end[1], h)

    def _step(self, dt: float) -> np.ndarray:
        c, s, S = self.cfg, self.cur, self.cfg.speeds
        safe = self._safe()
        if self.seg == "WAIT":
            if self.t - self.seg_t > c.wait_timeout_s:          # 12-02 실물: 대기 자세에서 끝없이 돎 → 멈추고 사람 확인
                self._finish("ABORTED", why="WAIT_TIMEOUT")
                return np.zeros(4)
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
                yaw, per = self._pick_yaw(tg)
                if self.seg == "TRANSIT":
                    if self.t - self.seg_t > c.transit_timeout_s:      # 목표 각 · 자리에 못 맞춤 → 돌지 말고 중단
                        self._abort(f"접근점 {c.transit_timeout_s:.0f} s 안에 못 맞춤")
                        self._ctx["abort_why"] = "TRANSIT_TIMEOUT"
                        return np.zeros(4)
                    gx = self._ctx.get("xy_latch")
                    if gx is None or math.hypot(tg[0] - gx[0], tg[1] - gx[1]) > c.xy_relatch_mm:
                        self._ctx["xy_latch"] = gx = (float(tg[0]), float(tg[1]))
                    self.goal = np.array([gx[0], gx[1], safe])
                    v, ok = self._goto(dt, S.transit, yaw, per)
                    if ok and not self._gripper_busy():          # 실물: 벌리기가 끝난 뒤 내려감 (12-01)
                        if c.precheck and self.fresh is not None:
                            self._ctx["tg_before"] = tg
                            self._set("CHECK")
                            return np.zeros(4)
                        self._set("DESCEND")
                    return v
                gd = self._grasp_depth(tg)
                self.goal = np.array([tg[0], tg[1], tg[2] - gd])
                if float(np.linalg.norm(self.goal - self.r.tcp())) <= c.d_commit:
                    self._set("COMMIT")
                v, _ = self._goto(dt, S.approach, yaw, per)
                return v
            if self.seg == "CHECK":                              # 접근점에서 멈춰 새 관측 기다림 (속도 0)
                waited = self.t - self.seg_t
                if waited < c.precheck_settle_s:
                    return np.zeros(4)
                ft = self.fresh(tid, self.seg_t + c.precheck_settle_s)   # settle 뒤에 찍힌 관측만 (옛 값 재사용 안 함)
                if ft is None:
                    if waited >= c.precheck_settle_s + c.precheck_timeout_s:
                        if c.precheck_no_frame_go and self.target(tid) is not None:   # 정한 물체를 그대로 집음
                            self._ctx["precheck"] = "no_frame_go"
                            self._set("DESCEND")
                            return np.zeros(4)
                        self._abort("집기 직전 새 관측 없음")
                        self._ctx["abort_why"] = "PRECHECK_NO_FRAME"
                    return np.zeros(4)
                b = self._ctx.get("tg_before") or ft
                shift = math.hypot(ft[0] - b[0], ft[1] - b[1])
                self._ctx["precheck_shift_mm"] = shift
                if shift > c.precheck_max_shift_mm:
                    self._abort(f"집기 직전 위치가 {shift:.0f} mm 달라짐")
                    self._ctx["abort_why"] = "PRECHECK_MOVED"
                    return np.zeros(4)
                self._ctx["tg"] = ft
                self._set("DESCEND")
                return np.zeros(4)
            if self.seg == "COMMIT":
                v, ok = self._goto(dt, S.commit)
                if ok:
                    self._set("CLOSE")
                elif self.t - self.seg_t > c.commit_timeout_s:
                    d = float(np.linalg.norm(self.goal - self.r.tcp()))
                    self._ctx["commit_short_mm"] = round(d, 1)
                    if d <= c.commit_close_mm:                    # 거의 닿음 → 그 자리에서 쥠 (기록에 남음)
                        self._set("CLOSE")
                        return np.zeros(4)
                    self._abort(f"집기 하강 {c.commit_timeout_s:.0f} s 안에 못 끝냄 (목표와 {d:.0f} mm)")
                    self._ctx["abort_why"] = "COMMIT_STALL"
                    return np.zeros(4)
                return v
            if self.seg == "CLOSE":
                if self.t - self.seg_t >= c.gripper_s:
                    if hasattr(self.r, "grip_begin"):            # 실물: 닫기는 그리퍼 스레드에서, 끝날 때까지 0 속도로 기다림
                        if not self._ctx.get("grip_started"):
                            self._ctx["grip_started"] = True
                            self.r.grip_begin()
                            return np.zeros(4)
                        res = self.r.grip_result()
                        if res is None:
                            return np.zeros(4)
                        grasped, width = res
                    else:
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
                    self.held_w = float(width) if width else None
                    self._set("LIFT", (*self.r.tcp()[:2], self._safe()))   # 쥔 뒤라 든 물건 기준 높이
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
                    if s.kind == "place" and c.hover_check and self.hover is not None and not self._ctx.get("hovered"):
                        self._set("HOVER_CHECK")
                    else:
                        self._set("DESCEND", (x, y, z))
                return v
            if self.seg == "HOVER_CHECK":                         # 상자 위에서 멈춰 상자 안을 봄 (속도 0)
                waited = self.t - self.seg_t
                if waited < c.hover_settle_s:
                    return np.zeros(4)
                r = self.hover(s.item, self.seg_t + c.hover_settle_s, bool(self._ctx.get("hover_moved")))
                if r is None:
                    if waited >= c.hover_settle_s + c.hover_timeout_s:
                        self._ctx["hover"] = "판정 못 함 (새 관측 없음) → 직전 상자 확인을 믿고 놓음"
                        self._hover_go(x, y, z, safe)
                    return np.zeros(4)
                st, why = r[0], r[1]
                self._ctx["hover"] = f"{st}: {why}"
                if st == "view" and not self._ctx.get("hover_moved"):
                    vx, vy = r[2]
                    self._ctx["hover_moved"] = True
                    self._set("HOVER_MOVE", (vx, vy, float(self.r.tcp()[2])))
                elif st == "shift":
                    self._abort(f"내려놓기 전 상자 안 밀림: {why}")
                    self._ctx["abort_why"] = "PLACE_CHECK_SHIFT"
                elif st == "bad":
                    self._abort(f"내려놓기 전 상자 안이 다름: {why}")
                    self._ctx["abort_why"] = "PLACE_CHECK_BAD"
                else:                                             # ok · (옮겨 봤는데 또 view) → 놓음
                    self._hover_go(x, y, z, safe)
                return np.zeros(4)
            if self.seg == "HOVER_MOVE":                          # 카메라가 놓을 자리를 보도록 옆으로 (한 번만)
                v, ok = self._goto(dt, S.transit, yaw)
                if ok:
                    self._set("HOVER_CHECK")
                return v
            if self.seg == "DESCEND":
                v, ok = self._goto(dt, S.place)
                if ok:
                    self._set("OPEN")
                elif self.scale <= 0.0:                           # 게이트가 멈춘 동안은 막힘으로 세지 않음
                    self._ctx.pop("stall_DESCEND", None)
                elif self._stalled():                             # 12-04: 놓기 하강이 목표 위에서 안 줄어듦 (바닥 · 물건에 닿음)
                    d = float(np.linalg.norm(self.goal - self.r.tcp()))
                    self._ctx["place_short_mm"] = round(d, 1)
                    if d <= c.commit_close_mm:                    # 거의 닿음 → 그 자리에서 놓음 (기록에 남음)
                        self._set("OPEN")
                        return np.zeros(4)
                    p = self.r.tcp()
                    self._abort(f"놓기 하강 막힘 (손끝 {p[2]:.0f}, 목표 {self.goal[2]:.0f})")
                    self._ctx["abort_why"] = "PLACE_STALL"
                    return np.zeros(4)
                return v
            if self.seg == "OPEN":
                if self.t - self.seg_t >= c.gripper_s and not self._ctx.get("opened"):
                    self._ctx["opened"] = True
                    self.r.gripper_open(self._release_width(s))
                if self._ctx.get("opened") and not self._gripper_busy():   # 실물: 다 열린 뒤 올라감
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
                elif self._stalled():                             # 손가락이 물건 · 벽 위에 얹힘 → 누르지 말고 빼기
                    p = self.r.tcp()
                    self._abort(f"밀기 하강 막힘 (손끝 {p[2]:.0f}, 목표 {a[2]:.0f})")
                    return np.zeros(4)
                return v
            if self.seg == "PUSH":
                v, ok = self._goto(dt, S.push)
                if ok or self._stalled():                         # 막힘 = 물건이 벽 · 옆 물건에 닿음 → 더 밀지 않고 빼기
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

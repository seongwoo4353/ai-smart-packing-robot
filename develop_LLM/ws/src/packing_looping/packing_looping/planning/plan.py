"""계획 → 물건별 허용치 · 스킬 순서 · 버전 (설계 1장 ④ L6 · L7 · 히스테리시스, 케이스 0 · 9).

허용치 (물건마다, 받아들임 / 고침 / 다시 판정에 씀):
  τ_xy = clip(가장 좁은 이웃 · 벽 틈 + base − m, τ_min, τ_max) × f(속성)   (파손 · 귀중품 f = 0.7)
  τ_ψ  = max(ψ_min, atan(2 τ_xy / 긴 변)),  τ_z = tau_z_mm (위에 받칠 물건이면 절반)
스킬: pick(물건) → place(상자 자리, 손가락 틈만큼 띄움) → [push(원점 쪽으로 그 틈만큼)].
  손가락이 놓을 자리 원점 쪽에 들어갈 틈이 없으면 손가락 폭만큼 바깥으로 띄워 놓고 밀어서 붙인다 (중력 방향 = 미는 방향).
  밀기 최소 높이 (12-03 실물: 벽에 붙은 마이쮸를 벽 쪽에서 밀다 손가락이 얹혀 1 분 넘게 누름):
    미는 손가락이 내려갈 자리 아래에 먼저 놓인 물건 · 상자 벽이 있으면 그 윗면 + PUSH_CLEAR_MM 아래로는 안 내려감 (min_h_mm).
    그 높이로는 물건 옆면에 PUSH_CONTACT_MM 도 안 닿으면 밀기를 빼고 띄워 놓은 그대로 둔다 (notes 에 남김).
계획 버전: 새 계획 비용이 h 이상 좋아지거나 지금 계획이 막혔을 때만 버전을 올린다 (왔다 갔다 방지).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable

from .bin_packing import GripperSpec, Placement
from .gravity import GravityResult


@dataclass(frozen=True)
class Tolerance:
    xy_mm: float
    yaw_rad: float
    z_mm: float


@dataclass(frozen=True)
class ToleranceConfig:
    base_mm: float = 6.0          # 틈이 0 이어도 이만큼은 받아들임 (밀어서 붙이면 생기는 오차)
    margin_mm: float = 2.0
    tau_min_mm: float = 3.0
    tau_max_mm: float = 15.0
    tau_z_mm: float = 6.0
    fragile_factor: float = 0.7
    yaw_min_rad: float = math.radians(5.0)   # 측정 yaw 잡음(≈2°)보다 넉넉히


@dataclass(frozen=True)
class Skill:
    kind: str                     # pick · place · push · stash · repick_place · look
    item: str
    data: dict = field(default_factory=dict)


@dataclass
class Plan:
    version: int
    box_id: str
    box_inner: tuple[float, float, float]
    box_origin: tuple[float, float, float]     # BASE 의 상자 안쪽 모서리 (x 낮음 · y 낮음 · 바닥)
    placements: dict[str, Placement]
    order: list[str]
    tolerances: dict[str, Tolerance]
    skills: list[Skill]
    cost: float
    method: str
    trace: list[str] = field(default_factory=list)
    box_yaw: float = 0.0                       # 상자 x 축이 BASE X 와 이루는 각 rad (상자 찾기가 고침, 2026-12-03)

    def slot_in_box(self, item: str) -> tuple[float, float, float]:
        """놓을 자리 상자 좌표 (칸 중심 x, y, 상자 기준 yaw)."""
        p = self.placements[item]
        return (p.pos_mm[0] + p.size_mm[0] / 2, p.pos_mm[1] + p.size_mm[1] / 2, 0.0 if p.axes[0] == 0 else math.pi / 2)

    def slot_center(self, item: str) -> tuple[float, float, float]:
        """놓을 자리 BASE 중심 (바닥 높이)."""
        from ..box_locate.frame import BoxPose, to_base
        p = self.placements[item]
        o = self.box_origin
        xb, yb, _ = self.slot_in_box(item)
        x, y = to_base(BoxPose(o[0], o[1], self.box_yaw), xb, yb)
        return (x, y, o[2] + p.pos_mm[2])

    def slot_yaw(self, item: str) -> float:
        return self.slot_in_box(item)[2] + self.box_yaw

    def remaining(self, done: Iterable[str]) -> list[Skill]:
        d = set(done)
        return [s for s in self.skills if s.item not in d]


def _gaps(p: Placement, others: list[Placement], inner) -> list[float]:
    """수평 4방향 (x−, x+, y−, y+) 틈 (같은 높이대에 겹치는 이웃 · 벽)."""
    lo = [p.pos_mm[0], inner[0] - p.hi(0), p.pos_mm[1], inner[1] - p.hi(1)]
    for q in others:
        if q is p or q.top <= p.pos_mm[2] + 0.5 or p.top <= q.pos_mm[2] + 0.5:
            continue
        ov_y = min(p.hi(1), q.hi(1)) - max(p.pos_mm[1], q.pos_mm[1]) > 0
        ov_x = min(p.hi(0), q.hi(0)) - max(p.pos_mm[0], q.pos_mm[0]) > 0
        if ov_y:
            if q.hi(0) <= p.pos_mm[0] + 0.5:
                lo[0] = min(lo[0], p.pos_mm[0] - q.hi(0))
            if q.pos_mm[0] >= p.hi(0) - 0.5:
                lo[1] = min(lo[1], q.pos_mm[0] - p.hi(0))
        if ov_x:
            if q.hi(1) <= p.pos_mm[1] + 0.5:
                lo[2] = min(lo[2], p.pos_mm[1] - q.hi(1))
            if q.pos_mm[1] >= p.hi(1) - 0.5:
                lo[3] = min(lo[3], q.pos_mm[1] - p.hi(1))
    return [max(0.0, g) for g in lo]


def tolerance_for(p: Placement, others: list[Placement], inner, cfg: ToleranceConfig) -> Tolerance:
    g = min(_gaps(p, others, inner))
    f = cfg.fragile_factor if (p.item.is_valuable or p.item.fragility >= 0.7) else 1.0
    xy = min(cfg.tau_max_mm, max(cfg.tau_min_mm, g + cfg.base_mm - cfg.margin_mm)) * f
    supports = any(q is not p and q.pos_mm[2] >= p.top - 0.5 for q in others)
    yaw = max(cfg.yaw_min_rad, math.atan2(2 * xy, max(p.size_mm[0], 1.0)))
    return Tolerance(round(xy, 2), round(yaw, 4),
                     cfg.tau_z_mm / 2 if supports else cfg.tau_z_mm)


# 미는 손가락 자리 (motion/skills.py _push_line 과 같은 값: 시작점 = 물건 끝 + 2 mm, 손가락 두께 = 2 × finger_r 8)
PUSH_GAP_MM = 2.0
PUSH_FINGER_MM = 16.0
PUSH_CLEAR_MM = 5.0       # 손가락 아래 장애물 윗면에서 이만큼 위까지만 내려감 [튜닝]
PUSH_CONTACT_MM = 3.0     # 물건 윗면에서 이만큼은 아래를 밀어야 '민다' 고 봄 [튜닝]


def push_min_h_mm(p: Placement, dist_mm: float, ax: int, below: list[Placement], inner,
                  finger_width_mm: float) -> tuple[float, str]:
    """원점 쪽으로 밀 때 손가락이 내려갈 자리(물건 먼 쪽 옆) 아래 장애물의 가장 높은 윗면 (상자 바닥 기준 mm) · 무엇인지.
    below: 밀 때 이미 상자 안에 있는 물건. 손가락이 상자 안쪽 벽을 넘으면 벽 (= 상자 내부 높이)."""
    a0 = p.hi(ax) + dist_mm + PUSH_GAP_MM
    a1 = a0 + PUSH_FINGER_MM
    o = 1 - ax
    mid = p.pos_mm[o] + p.size_mm[o] / 2
    b0, b1 = mid - finger_width_mm / 2, mid + finger_width_mm / 2
    top, what = 0.0, ""
    if a1 > inner[ax]:
        top, what = float(inner[2]), "상자 벽"
    for q in below:
        if q is p:
            continue
        if min(a1, q.hi(ax)) - max(a0, q.pos_mm[ax]) > 0 and min(b1, q.hi(o)) - max(b0, q.pos_mm[o]) > 0 \
                and q.top > top:
            top, what = q.top, q.item.instance_id
    return top, what


def skills_for(order: list[str], placements: dict[str, Placement], inner, grip: GripperSpec,
               tracks: dict[str, str], notes: list[str] | None = None) -> list[Skill]:
    """tracks: 계획 물건 id → 추적 트랙 id (pick 대상). notes: 밀기를 뺀 까닭 등을 덧붙임."""
    out: list[Skill] = []
    allp = list(placements.values())
    need = grip.finger_need_mm
    in_box = [q for k, q in placements.items() if k not in set(order)]   # 이미 놓인 것 (부분 재계획 fixed)
    for iid in order:
        p = placements[iid]
        gaps = _gaps(p, allp, inner)
        ax = p.grip_axis_box                          # 손가락이 닫히는 상자 축 (0 = x, 1 = y)
        lo_gap = gaps[0] if ax == 0 else gaps[2]
        offset = 0.0 if lo_gap >= need else need      # 원점 쪽에 손가락 들어갈 틈이 없으면 띄워 놓고 민다
        out.append(Skill("pick", iid, {"track": tracks.get(iid, iid), "grip_width_mm": p.grip_width_mm}))
        lo_g, hi_g = (gaps[0], gaps[1]) if ax == 0 else (gaps[2], gaps[3])
        side_gap = min(lo_g + offset, hi_g - offset)          # 띄워 놓으면 원점 쪽 틈이 늘고 반대쪽이 줆
        open_mm = grip.release_open_mm(p.grip_width_mm, side_gap)
        out.append(Skill("place", iid, {"offset_axis": ax, "offset_mm": offset, "open_mm": open_mm,
                                        "open_extra_mm": open_mm - p.grip_width_mm}))   # 실행기: 읽은 폭 + 이만큼
        if offset > 0:
            top, what = push_min_h_mm(p, offset, ax, in_box, inner, grip.finger_width_mm)
            min_h = top + PUSH_CLEAR_MM if top > 0 else 0.0
            if min_h > p.top - PUSH_CONTACT_MM:
                if notes is not None:
                    notes.append(f"{iid}: 밀기 뺌 — 미는 손가락 자리에 {what} (윗면 {top:.0f} mm), "
                                 f"물건 윗면 {p.top:.0f} mm 라 밀 높이 없음 → {offset:.0f} mm 띄운 채 둠")
            else:
                out.append(Skill("push", iid, {"axis": ax, "dist_mm": offset, "toward": "origin",
                                               "min_h_mm": min_h}))
        in_box.append(p)
    return out


def make_plan(result: GravityResult, version: int, box_origin, grip: GripperSpec,
              tracks: dict[str, str] | None = None, tcfg: ToleranceConfig | None = None,
              n_fixed: int = 0, box_yaw: float = 0.0) -> Plan:
    tcfg = tcfg or ToleranceConfig()
    inner = result.box.inner_mm
    pl = {p.item.instance_id: p for p in result.placements}
    allp = list(result.placements)
    tol = {k: tolerance_for(p, allp, inner, tcfg) for k, p in pl.items()}
    order = result.order
    notes: list[str] = []
    sk = skills_for(order, pl, inner, grip, tracks or {}, notes)
    return Plan(version, result.box.box_id, tuple(inner), tuple(box_origin), pl, order, tol, sk,
                result.energy, result.method, list(result.trace) + notes, box_yaw=box_yaw)


@dataclass(frozen=True)
class VersionConfig:
    hysteresis: float = 0.05      # 비용이 이만큼(비율) 넘게 좋아져야 바꿈


def should_switch(cur: Plan | None, new: Plan, blocked: bool, cfg: VersionConfig = VersionConfig()) -> bool:
    """케이스 9 '바꿀 만큼 다른가?'."""
    if cur is None or blocked:
        return True
    if new.box_id != cur.box_id or set(new.order) != set(cur.order):
        return True
    return new.cost < cur.cost * (1 - cfg.hysteresis) - 1e-9


# ---------------------------------------------------------------- 배치 고르기 (2026-12-01 사용자 결정)
# 기본 = 기존 배치 알고리즘 (EMS 9가지 시도, packing_planner 복사본). 속성 중력 배치는 구성만 해 두고 method="gravity" 로 켬.
DEFAULT_METHOD = "ems"


def pack(items, boxes, grip: GripperSpec, cfg, method: str = DEFAULT_METHOD, fixed=(), box=None,
         gcfg=None) -> GravityResult | None:
    """반환 = 배치 결과 (GravityResult 모양으로 통일). box 를 주면 그 상자만 (부분 재계획: fixed = 이미 놓인 것)."""
    from .ems_packing import ems_pack_best, select_box_ems
    from .gravity import _norm, gravity_pack, select_box_gravity

    def wrap(r, name, trace):
        if r is None or not r.complete:
            return None
        placed = r.placements[len(fixed):] if fixed else r.placements
        return GravityResult(r.box, r.placements, [], [p.item.instance_id for p in placed], 0.0, name, trace)

    if method == "gravity":
        if box is not None:
            r = gravity_pack(items, _norm(box), grip, cfg, gcfg, fixed)
            return r if r.complete else None
        return select_box_gravity(items, boxes, grip, cfg, gcfg)
    if method != "ems":
        raise ValueError(method)
    if box is not None:
        r = ems_pack_best(items, _norm(box), grip, cfg, fixed=fixed)
        return wrap(r, "ems", [f"{r.box.box_id}: 부분 재계획 ({r.order_name})"])
    r, trace = select_box_ems(items, boxes, grip, cfg)
    return wrap(r, "ems", trace)

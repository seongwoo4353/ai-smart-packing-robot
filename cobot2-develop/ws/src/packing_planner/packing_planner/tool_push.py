"""도구로 밀어 넣기 (2026-11-27 계획): 손가락 여유를 배치 제약에서 뺐으므로, 놓을 자리 옆에 손가락이 들어갈
공간이 없으면 손가락이 들어가는 자리에 먼저 내려놓고 도구(단단한 판 · 자 등)를 잡아 원래 자리로 민다.

  계획이 정하는 것 (ToolPush)
    release_pos_mm : 먼저 내려놓을 자리의 최소 모서리 (상자 좌표계). 손가락 양쪽이 finger_need_mm 이상 비어 있음
    axis, sign     : 미는 축(0 = 상자 x, 1 = 상자 y)과 방향(+1 / −1). 최종 자리 = release + sign × dist
    dist_mm        : 미는 거리
  제어가 정하는 것: 도구 잡는 자리 · 미는 높이 · 속도 (pack_control_sim/tcp_motion.py _plan_tool_push 가 참고 구현)

검사: 내려놓을 자리와 미는 길(내려놓을 자리 ~ 최종 자리를 합친 직육면체)이 앞서 놓은 물건과 겹치지 않고 상자 안,
     위층이면 내려놓을 자리에서도 받침이 있어야 하고, 미는 쪽 반대편(도구가 들어갈 자리)에 tool_gap_mm 이상 비어 있어야 한다.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

from .bin_packing import EPS, TOUCH_MM, Box, GripperSpec, PackingConfig, Placement, _hit, supporters


@dataclass(frozen=True)
class ToolPush:
    release_pos_mm: tuple[float, float, float]
    axis: int            # 0 = 상자 x, 1 = 상자 y
    sign: int            # +1: 축 + 방향으로 민다, −1: − 방향
    dist_mm: float

    @property
    def axis_name(self) -> str:
        return "xy"[self.axis]


def finger_sides(pos, size, a: int, box: Box, placed: Sequence[Placement], grip: GripperSpec) -> tuple[float, float]:
    """그리퍼가 닫히는 축 a 의 양쪽(−, +) 빈 폭. 손가락이 내려가는 높이(윗면 − 쥐는 깊이)보다 낮은 물건은 안 막는다."""
    b = 1 - a
    cb = pos[b] + size[b] / 2.0
    b1, b2 = cb - grip.finger_width_mm / 2.0, cb + grip.finger_width_mm / 2.0
    z_lo = pos[2] + size[2] - grip.grasp_depth_for(size[2])
    lo, hi = pos[a], box.inner_mm[a] - (pos[a] + size[a])
    for p in placed:
        if p.top <= z_lo + EPS or not _hit(b1, b2, p.pos_mm[b], p.hi(b)):
            continue
        if p.hi(a) <= pos[a] + EPS:
            lo = min(lo, pos[a] - p.hi(a))
        elif p.pos_mm[a] >= pos[a] + size[a] - EPS:
            hi = min(hi, p.pos_mm[a] - (pos[a] + size[a]))
        else:
            return -1.0, -1.0
    return lo, hi


def needs_tool_push(pl: Placement, box: Box, placed: Sequence[Placement], grip: GripperSpec) -> bool:
    if pl.item.push_down or pl.grip_axis_box not in (0, 1):
        return False
    lo, hi = finger_sides(pl.pos_mm, pl.size_mm, pl.grip_axis_box, box, placed, grip)
    return min(lo, hi) < grip.finger_need_mm - EPS


def _collides(pos, size, placed: Sequence[Placement]) -> bool:
    hi = (pos[0] + size[0], pos[1] + size[1], pos[2] + size[2])
    for p in placed:
        if (_hit(pos[0], hi[0], p.pos_mm[0], p.hi(0)) and _hit(pos[1], hi[1], p.pos_mm[1], p.hi(1))
                and _hit(pos[2], hi[2], p.pos_mm[2], p.top)):
            return True
    return False


def _side_free(pos, size, a: int, sign: int, box: Box, placed: Sequence[Placement]) -> float:
    """물건의 a 축 '−sign 쪽'(도구가 들어갈 쪽) 빈 폭."""
    b = 1 - a
    if sign > 0:
        free = pos[a]
    else:
        free = box.inner_mm[a] - (pos[a] + size[a])
    for p in placed:
        if not (_hit(pos[b], pos[b] + size[b], p.pos_mm[b], p.hi(b)) and _hit(pos[2], pos[2] + size[2], p.pos_mm[2], p.top)):
            continue
        if sign > 0 and p.hi(a) <= pos[a] + EPS:
            free = min(free, pos[a] - p.hi(a))
        if sign < 0 and p.pos_mm[a] >= pos[a] + size[a] - EPS:
            free = min(free, p.pos_mm[a] - (pos[a] + size[a]))
    return free


def plan_tool_push(pl: Placement, box: Box, placed: Sequence[Placement], grip: GripperSpec, cfg: PackingConfig,
                   step_mm: float = 2.0) -> ToolPush | None:
    """손가락이 들어가는 가장 가까운 '내려놓을 자리'를 4방향(±x, ±y)으로 찾는다. 없으면 None."""
    pos, size, a_grip = pl.pos_mm, pl.size_mm, pl.grip_axis_box
    W, D, _ = box.inner_mm
    best: ToolPush | None = None
    for a in (0, 1):
        for sign in (+1, -1):
            L = (W, D)[a]
            d = step_mm
            while d <= L + EPS:
                if best is not None and d >= best.dist_mm - EPS:
                    break
                rel = list(pos)
                rel[a] = pos[a] - sign * d
                rel = tuple(round(v, 3) for v in rel)
                if rel[a] < -EPS or rel[a] + size[a] > L + EPS:
                    break                                         # 상자 밖 → 이 방향 끝
                sweep_lo = min(rel[a], pos[a])
                sweep = list(rel)
                sweep[a] = sweep_lo
                sweep_size = list(size)
                sweep_size[a] = size[a] + d
                if _collides(sweep, sweep_size, placed):
                    break                                         # 미는 길이 막힘 → 더 멀리 가도 막힘
                ok = True
                if rel[2] >= TOUCH_MM:
                    sup = sum(ar for _, ar in supporters(rel, size, placed))
                    ok = sup / (size[0] * size[1]) >= cfg.min_support_ratio - EPS
                if ok:
                    lo, hi = finger_sides(rel, size, a_grip, box, placed, grip)
                    ok = min(lo, hi) >= grip.finger_need_mm - EPS
                if ok:
                    ok = _side_free(rel, size, a, sign, box, placed) >= grip.tool_gap_mm - EPS
                if ok:
                    best = ToolPush(rel, a, sign, round(d, 3))
                    break
                d += step_mm
    return best


def assign_tool_push(placements: Sequence[Placement], box: Box, grip: GripperSpec, cfg: PackingConfig,
                     fixed: Sequence[Placement] = ()) -> tuple[list[ToolPush | None], list[str]]:
    """넣는 순서대로 물건마다 도구 밀기가 필요한지 보고 내려놓을 자리를 정한다.
    반환: (물건별 ToolPush 또는 None, 오류 목록). 오류가 있으면 이 배치는 실행할 수 없다."""
    out: list[ToolPush | None] = []
    errors: list[str] = []
    placed = list(fixed)
    for pl in placements:
        tp = None
        if needs_tool_push(pl, box, placed, grip):
            tp = plan_tool_push(pl, box, placed, grip, cfg)
            if tp is None:
                errors.append(f"{pl.item.instance_id}: 손가락 자리도, 도구로 밀어 넣을 길도 없음")
        out.append(tp)
        placed.append(pl)
    return out, errors

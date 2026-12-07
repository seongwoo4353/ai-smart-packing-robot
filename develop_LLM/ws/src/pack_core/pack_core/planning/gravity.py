"""속성 중력 배치 (설계 1장 ④ L2 · L4 '적재 알고리즘', 2026-12-01 사용자 결정).

온톨로지 속성이 자리를 정한다: 온도 = x 축, 무게 = z 축, y 축 = 미정 (기본: 쓰지 않음, 선택: 로봇 접근 순서).
(0,0,0) 에 중력을 줘서 모은다. 귀중품은 마지막에 맨 위. 최소 · 최대 상자만 주면 맞는 가장 작은 상자를 고른다.

물리 시뮬레이션 대신 EMS(빈 최대 공간) 후보 점 중 에너지가 가장 낮은 곳에 하나씩 놓는다 (같은 입력 → 같은 답):
  U_i(p) = w_z (m_i / m_max) ẑ + k_T (x̂ − x*(T_i))² + k_y (ŷ − y*_i)² + ε (x̂ + ŷ + ẑ)
  x̂ = 물건 중심 x / W, ŷ = y / D, ẑ = 바닥 z / H (상자 크기로 나눔), x*(T) = 온도 순위 / 3 (냉동 0 · 냉장 ⅓ · 상온 ⅔ · 뜨거움 1)
하드 제약(겹침 · 지지율 · 위 적재 금지 · 온도 간격 · 그리퍼 폭)은 check_placement 그대로 (복사본 bin_packing).
놓는 순서: 무거운 것 먼저 → 위 적재 금지(파손) → 귀중품 맨 끝 (위에 아무것도 안 옴).
상자: ① 큰 상자에서 쌓아 더미 크기 → 그 더미가 들어가는 가장 작은 상자 b* ② 부피 하한 이상 ~ b* 까지 작은 상자부터
      다시 쌓아 처음 다 들어가는 상자 (큰 상자에서는 넓고 낮게 쌓여 작은 상자를 놓칠 수 있음).
다 안 되면 fastpack 자리(EMS 9가지, select_box_ems)로 대체.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from .bin_packing import TEMP_RANK, Box, GripperSpec, Item, PackingConfig, Placement, check_placement, orientations
from .ems_packing import EPS, Space, initial_spaces, prune, select_box_ems, split_space


@dataclass(frozen=True)
class GravityConfig:
    w_z: float = 4.0
    k_t: float = 2.0
    k_y: float = 0.0               # y 축 미정 (설계 7장 1) → 기본 0
    y_mode: str = "none"           # none · approach (먼 쪽 먼저 = 놓는 순서대로 ŷ* 0 → 1)
    eps: float = 0.05
    m_floor_g: float = 1.0


@dataclass
class GravityResult:
    box: Box
    placements: list[Placement]
    unplaced: list[Item]
    order: list[str]
    energy: float
    method: str = "gravity"
    trace: list[str] = field(default_factory=list)

    @property
    def complete(self) -> bool:
        return not self.unplaced

    @property
    def pile(self) -> tuple[float, float, float]:
        if not self.placements:
            return (0.0, 0.0, 0.0)
        return (max(p.hi(0) for p in self.placements), max(p.hi(1) for p in self.placements),
                max(p.top for p in self.placements))


def temp_target(item: Item) -> float:
    return TEMP_RANK.get(item.temperature, TEMP_RANK["room"]) / 3.0


def gravity_order(items: list[Item], cfg: PackingConfig) -> list[Item]:
    """무거운 것 먼저 (같으면 부피 큰 것). 위 적재 금지 물건은 그 뒤, 귀중품은 맨 끝."""
    def key(it: Item):
        no_stack = it.fragility >= cfg.fragile_threshold
        return (it.is_valuable, no_stack, -it.weight_g, -it.volume, it.instance_id)
    return sorted(items, key=key)


def energy(it: Item, pos, size, box: Box, m_max: float, gcfg: GravityConfig, y_target: float = 0.0) -> float:
    W, D, H = box.inner_mm
    xh = (pos[0] + size[0] / 2) / W
    yh = (pos[1] + size[1] / 2) / D
    zh = pos[2] / H
    m = max(it.weight_g, gcfg.m_floor_g) / max(m_max, gcfg.m_floor_g)
    return (gcfg.w_z * m * zh + gcfg.k_t * (xh - temp_target(it)) ** 2 + gcfg.k_y * (yh - y_target) ** 2
            + gcfg.eps * (xh + yh + zh))


def gravity_pack(items: list[Item], box: Box, grip: GripperSpec, cfg: PackingConfig,
                 gcfg: GravityConfig | None = None, fixed=()) -> GravityResult:
    gcfg = gcfg or GravityConfig()
    order = gravity_order(items, cfg)
    m_max = max([it.weight_g for it in items] + [p.item.weight_g for p in fixed] + [1.0])
    spaces = initial_spaces(box, cfg, fixed)
    placed: list[Placement] = list(fixed)
    unplaced: list[Item] = []
    total = 0.0
    tol, fc = cfg.tolerance_mm, grip.finger_clearance_mm
    W, D, _ = box.inner_mm
    for idx, it in enumerate(order):
        y_t = idx / max(1, len(order) - 1) if gcfg.y_mode == "approach" else 0.0
        best = None
        for axes in orientations(it, cfg):
            size = tuple(float(it.dims_mm[a]) for a in axes)
            for g in (0, 1, 2):
                gb = axes.index(g)
                if gb == 2:
                    continue
                width = it.grip_width(g)
                if width < grip.min_grip_mm or width + grip.open_margin_mm > grip.max_open_mm:
                    continue
                pad = [fc if gb == 0 else 0.0, fc if gb == 1 else 0.0]
                env = (size[0] + 2 * pad[0] + tol, size[1] + 2 * pad[1] + tol, size[2])
                for s in spaces:
                    sdx, sdy, sdz = s.dims
                    need_x = env[0] - (tol if s.x2 >= W - tol - EPS else 0.0)
                    need_y = env[1] - (tol if s.y2 >= D - tol - EPS else 0.0)
                    if need_x > sdx + EPS or need_y > sdy + EPS or env[2] > sdz + EPS:
                        continue
                    pos = (s.x1 + pad[0], s.y1 + pad[1], s.z1)
                    free = check_placement(pos, size, gb, box, placed, grip, cfg, it)
                    if free is None:
                        continue
                    u = energy(it, pos, size, box, m_max, gcfg, y_t)
                    key = (round(u, 9), pos[2], pos[1], pos[0], axes)
                    if best is None or key < best[0]:
                        best = (key, u, Placement(it, tuple(round(v, 3) for v in pos), size, axes, g, gb, width, free),
                                Space(s.x1, s.y1, s.z1, s.x1 + env[0], s.y1 + env[1], s.z1 + env[2]))
        if best is None:
            unplaced.append(it)
            continue
        _, u, pl, occ = best
        total += u
        placed.append(pl)
        nxt: list[Space] = []
        for s in spaces:
            nxt.extend(split_space(s, occ))
        rest = order[idx + 1:]
        spaces = prune(nxt, min((min(r.dims_mm) for r in rest), default=0.0))
    return GravityResult(box, placed, unplaced, [p.item.instance_id for p in placed[len(fixed):]], total)


def _norm(b: Box) -> Box:
    return Box(b.box_id, (max(b.inner_mm[:2]), min(b.inner_mm[:2]), b.inner_mm[2]))


def _pile_fits(pile, b: Box) -> bool:
    W, D, H = b.inner_mm
    px, py, pz = pile
    return pz <= H + EPS and ((px <= W + EPS and py <= D + EPS) or (py <= W + EPS and px <= D + EPS))


def boxes_from_range(min_mm, max_mm, step_mm: float = 20.0) -> list[Box]:
    """최소 · 최대 상자만 줄 때 (설계 7장 2 '연속 크기' 안): 세 변을 같은 비율로 키운 후보들."""
    out, k = [], 0
    lo, hi = [float(v) for v in min_mm], [float(v) for v in max_mm]
    n = max(1, int(max(h - l for l, h in zip(lo, hi)) // step_mm))
    for k in range(n + 1):
        a = k / n
        out.append(Box(f"R{k:02d}", tuple(round(l + a * (h - l), 1) for l, h in zip(lo, hi))))
    return out


def select_box_gravity(items: list[Item], boxes: list[Box], grip: GripperSpec, cfg: PackingConfig,
                       gcfg: GravityConfig | None = None) -> GravityResult | None:
    boxes = sorted((_norm(b) for b in boxes), key=lambda b: b.volume)
    trace: list[str] = []
    big = boxes[-1]
    r = gravity_pack(items, big, grip, cfg, gcfg)
    if not r.complete:
        trace.append(f"{big.box_id}(가장 큰 상자): {len(r.unplaced)}개 못 넣음 → fastpack 대체")
        fp, tr = select_box_ems(items, boxes, grip, cfg)
        if fp is None:
            trace += tr
            return None
        out = GravityResult(fp.box, fp.placements, [], [p.item.instance_id for p in fp.placements], 0.0, "fastpack",
                            trace + tr)
        return out
    pile = r.pile
    b_star = next(b for b in boxes if _pile_fits(pile, b))
    trace.append(f"{big.box_id} 에서 쌓은 더미 {pile[0]:.0f}×{pile[1]:.0f}×{pile[2]:.0f} → b* = {b_star.box_id}")
    vol_lb = sum(it.volume for it in items)
    for b in boxes:
        if b.volume < vol_lb - EPS:
            continue
        if b.volume > b_star.volume + EPS:
            break
        rb = r if b == big else gravity_pack(items, b, grip, cfg, gcfg)
        if rb.complete:
            trace.append(f"{b.box_id}: 다 들어감 → 선택")
            rb.trace = trace
            return rb
        trace.append(f"{b.box_id}: {len(rb.unplaced)}개 못 넣음")
    r.trace = trace
    return r

# 복사본 (2026-12-01): 원본 packing_planner/packing_planner/ems_packing.py — 설계 4장 '그대로' 재사용. 원본을 고치면 여기도 맞춘다.
"""[4단계] 큰 것부터 + EMS(Empty Maximal Space, 빈 최대 공간) 최적 맞춤 — 빠른 첫 답 (흐름도 D4).

Phase 1 기본 모드(exact)에서는 이 결과를 [5단계] 분기 한정의 첫 기준선으로 쓴다 (exact_packing.py).
적용 모델링: Parreño 외(2008) maximal-space 알고리즘 계열 + LAFF/FFD 식 '큰 것부터' 정렬.

팀 결정(2026-11-26 16:44): 물건마다 잰 크기(x, y, z)로, 크기가 가장 큰 물건부터 상자에 채우고
남은 공간에 나머지 물건을 빈틈이 적게 끼워 넣는다.

알고리즘
  1) 정렬: 부피 큰 순 (같으면 긴 변 긴 순). 단 위 적재 금지 물건(취급주의·귀중품·비평탄)은 맨 뒤
  2) 빈 공간 목록 EMS 시작값 = 상자 내부 전체 (벽 간격 tol 만큼 안쪽)
  3) 물건마다 모든 (빈 공간 × 회전 0°/90° × 파지 방향) 조합 중
     - 들어가는 것만 (물건 + RG2 손가락 공간 + 간격)
     - 실제 제약 통과(check_placement: 지지율, 위 적재 금지, 온도 층, 겹침)
     - 점수: 낮은 z → 가장 꽉 맞는 공간(남는 여유가 가장 작은 쪽) → 안쪽 모서리
  4) 놓은 물건과 겹치는 빈 공간을 최대 6개 조각(왼·오른·앞·뒤·아래·위)으로 쪼개고,
     다른 공간에 완전히 포함되는 공간과 남은 물건 어느 것도 못 들어가는 작은 공간은 버린다
  5) 정렬 기준(부피 / 바닥 면적 / 높이) × 배치 기준(최적 맞춤 / 긴 변 정렬 / 안쪽 모서리) 9가지를 돌려
     모두 넣었으면서 높이가 가장 낮은 결과 선택 (물건이 같으면 이용률도 같으므로 높이로 비교)

참고 문헌 (알고리즘 계열)
  - Lai & Chan (1997), Developing a simulated annealing algorithm for the cutting stock problem,
    Computers & Industrial Engineering — 빈 최대 공간(maximal space) 개념
  - Parreño, Alvarez-Valdes, Oliveira, Tamarit (2008), A maximal-space algorithm for the container
    loading problem, INFORMS Journal on Computing 20(3) — 최대 공간 + 최적 맞춤 구성
  - Crainic, Perboli, Tadei (2008), Extreme point-based heuristics for three-dimensional bin packing,
    INFORMS Journal on Computing 20(3) — Extreme Point (흐름도 D4의 다른 축)

한계: 3D 상자 채우기는 NP-hard 라 '빈 공간 0'을 보장하는 빠른 방법은 없다. RG2 로 위에서 집으려면
파지 방향 양쪽으로 손가락 공간(기본 12mm)이 반드시 남는다.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from .bin_packing import Box, GripperSpec, Item, PackingConfig, Placement, check_placement, orientations

EPS = 1e-6


@dataclass(frozen=True)
class Space:
    x1: float
    y1: float
    z1: float
    x2: float
    y2: float
    z2: float

    @property
    def dims(self) -> tuple[float, float, float]:
        return (self.x2 - self.x1, self.y2 - self.y1, self.z2 - self.z1)

    @property
    def volume(self) -> float:
        dx, dy, dz = self.dims
        return max(dx, 0) * max(dy, 0) * max(dz, 0)

    def contains(self, o: "Space") -> bool:
        return (self.x1 <= o.x1 + EPS and self.y1 <= o.y1 + EPS and self.z1 <= o.z1 + EPS
                and o.x2 <= self.x2 + EPS and o.y2 <= self.y2 + EPS and o.z2 <= self.z2 + EPS)

    def intersects(self, o: "Space") -> bool:
        return (self.x1 < o.x2 - EPS and o.x1 < self.x2 - EPS and self.y1 < o.y2 - EPS
                and o.y1 < self.y2 - EPS and self.z1 < o.z2 - EPS and o.z1 < self.z2 - EPS)


# ---- (4-4) 공간 쪼개기: 놓은 물건과 겹치는 빈 공간을 6조각으로 ------------------------------
def split_space(s: Space, e: Space) -> list[Space]:
    """빈 공간 s 에서 점유 공간 e 를 뺀 나머지를 최대 6개의 '최대 공간'으로 (서로 겹칠 수 있음)."""
    if not s.intersects(e):
        return [s]
    parts = [
        Space(s.x1, s.y1, s.z1, e.x1, s.y2, s.z2),   # 왼쪽 (x 작은 쪽)
        Space(e.x2, s.y1, s.z1, s.x2, s.y2, s.z2),   # 오른쪽
        Space(s.x1, s.y1, s.z1, s.x2, e.y1, s.z2),   # 앞
        Space(s.x1, e.y2, s.z1, s.x2, s.y2, s.z2),   # 뒤
        Space(s.x1, s.y1, s.z1, s.x2, s.y2, e.z1),   # 아래
        Space(s.x1, s.y1, e.z2, s.x2, s.y2, s.z2),   # 위
    ]
    return [p for p in parts if min(p.dims) > EPS]


# ---- (4-5) 공간 정리: 다른 공간에 포함되거나 남은 물건이 못 들어가는 공간 제거 -------------------
def prune(spaces: list[Space], min_dim: float) -> list[Space]:
    """다른 공간에 포함되거나, 가장 작은 남은 물건도 못 들어가는 공간 제거."""
    cand = [s for s in spaces if min(s.dims) >= min_dim - EPS]
    cand.sort(key=lambda s: -s.volume)
    kept: list[Space] = []
    for s in cand:
        if not any(k.contains(s) for k in kept):
            kept.append(s)
    return kept


@dataclass
class EmsResult:
    box: Box
    placements: list[Placement]
    unplaced: list[Item]
    spaces: list[Space]                    # 끝나고 남은 빈 최대 공간
    utilization: float                     # 물건 부피 합 / 상자 내부 부피
    order_name: str
    log: list[str] = field(default_factory=list)

    @property
    def complete(self) -> bool:
        return not self.unplaced

    @property
    def height_used(self) -> float:
        return max((p.top for p in self.placements), default=0.0)


# ---- (부분 재계획) 이미 상자에 놓인 물건으로 시작 빈 공간을 만든다 ---------------------------------
def initial_spaces(box: Box, cfg: PackingConfig, fixed=()) -> list[Space]:
    """상자 내부 전체(벽 간격·높이 여유 제외)에서 이미 놓인 물건이 차지한 자리를 뺀 빈 최대 공간 목록.

    놓인 물건의 점유 영역 = 물건 + 높은 쪽 간격 tol. (새 물건의 점유 크기도 높은 쪽에만 tol 을 붙이므로
    둘이 만나는 면에서 간격 6mm 가 유지된다.) 손가락 여유는 새로 놓는 물건 쪽 점유 크기에 들어 있다.
    놓인 물건 위쪽은 빈 공간으로 남으므로, 그 위에 쌓을 수 있는지는 check_placement(지지율·위 적재 금지)가 판단한다.
    """
    W, D, H = box.inner_mm
    tol = cfg.tolerance_mm
    spaces = [Space(tol, tol, 0.0, W - tol, D - tol, H - cfg.height_margin_mm)]
    for p in fixed:
        occ = Space(p.pos_mm[0], p.pos_mm[1], p.pos_mm[2],
                    min(p.hi(0) + tol, W), min(p.hi(1) + tol, D), p.top)
        nxt: list[Space] = []
        for sp in spaces:
            nxt.extend(split_space(sp, occ))
        spaces = prune(nxt, 0.0)
    return spaces


# ---- (4-1) 정렬: 큰 것부터 (부피 / 바닥 면적 / 높이 3가지 기준) ----------------------------------
def size_order(items: list[Item], cfg: PackingConfig, by: str = "volume", group: bool = False) -> list[Item]:
    """큰 것부터. 위 적재 금지 물건은 맨 뒤 (위에 아무것도 안 올라오게).
    group=True(같은 물체끼리)면 같은 product_id 를 연달아 놓아 옆자리에 모이게 한다."""
    keys = {
        "volume": lambda it: (-it.volume, -max(it.dims_mm)),
        "footprint": lambda it: (-(it.dims_mm[0] * it.dims_mm[1]), -it.volume),
        "height": lambda it: (-it.dims_mm[2], -it.volume),
    }
    k = keys[by]
    ordered = sorted(items, key=lambda it: (bool(it.no_stack_reason(cfg)), *k(it)))
    if not group:
        return ordered
    out, seen = [], set()
    for it in ordered:
        if it.product_id not in seen:
            seen.add(it.product_id)
            out.extend(x for x in ordered if x.product_id == it.product_id)
    return out


FITS = ("tight", "aligned", "corner")


def ems_pack(items: list[Item], box: Box, grip: GripperSpec, cfg: PackingConfig,
             order_name: str = "volume", fit: str = "tight", fixed=()) -> EmsResult:
    """정렬된 순서대로 EMS 배치.

    fit (같은 높이 후보끼리 고르는 기준)
      tight   : 남는 여유가 가장 작은 공간 (최적 맞춤)
      aligned : 물건 긴 변을 상자 긴 변 방향으로 우선 (같은 물건 여러 개를 격자로 채울 때 유리)
      corner  : 안쪽 모서리에 가까운 곳 우선 (Deepest-Bottom-Left)
    """
    W, D, H = box.inner_mm
    tol, fc = cfg.tolerance_mm, grip.finger_clearance_mm
    # ---- (4-2) 빈 공간 시작값: 상자 내부 전체, 벽 간격·높이 여유(측정 오차 6mm)만큼 안쪽 ----------
    #       부분 재계획이면 이미 놓인 물건(fixed)을 뺀 공간에서 시작하고, 제약 검사에도 fixed 를 넣는다
    spaces = initial_spaces(box, cfg, fixed)
    placed: list[Placement] = list(fixed)
    unplaced: list[Item] = []
    log: list[str] = []

    for idx, it in enumerate(items):
        # ---- (4-3) 자리 찾기: 빈 공간 × 회전 × 파지 방향 중 들어가고 제약을 통과하는 곳, 점수 최소 ----
        best = None
        for axes in orientations(it, cfg):
            size = tuple(float(it.dims_mm[a]) for a in axes)
            for g in (0, 1, 2):   # 2 = 눕힌 경우 원래 높이 축이 수평이 됨
                gb = axes.index(g)
                if gb == 2:
                    continue
                width = it.grip_width(g)
                if width < grip.min_grip_mm or width + grip.open_margin_mm > grip.max_open_mm:
                    continue
                pad = [fc if gb == 0 else 0.0, fc if gb == 1 else 0.0]
                env = (size[0] + 2 * pad[0] + tol, size[1] + 2 * pad[1] + tol, size[2])   # 점유 크기
                for s in spaces:
                    sdx, sdy, sdz = s.dims
                    # 벽에 붙는 쪽은 간격 tol 이 이미 공간 밖에 있으므로 끝 간격을 빼고 비교
                    need_x = env[0] - (tol if s.x2 >= W - tol - EPS else 0.0)
                    need_y = env[1] - (tol if s.y2 >= D - tol - EPS else 0.0)
                    if need_x > sdx + EPS or need_y > sdy + EPS or env[2] > sdz + EPS:
                        continue
                    pos = (s.x1 + pad[0], s.y1 + pad[1], s.z1)
                    free = check_placement(pos, size, gb, box, placed, grip, cfg, it)
                    if free is None:
                        continue
                    mx, my, mz = sdx - need_x, sdy - need_y, sdz - env[2]
                    tight = (round(min(mx, my), 3), round(mx + my + mz, 3))
                    if fit == "aligned":
                        key = (round(s.z1, 3), axes != (0, 1, 2), s.y1 + s.x1, *tight)
                    elif fit == "corner":
                        key = (round(s.z1, 3), s.y1 + s.x1, *tight)
                    else:
                        key = (round(s.z1, 3), *tight, s.y1, s.x1)
                    if best is None or key < best[0]:
                        best = (key, Placement(it, tuple(round(v, 3) for v in pos), size, axes, g, gb, width, free),
                                Space(s.x1, s.y1, s.z1, s.x1 + env[0], s.y1 + env[1], s.z1 + env[2]))
        if best is None:
            unplaced.append(it)
            log.append(f"{it.instance_id}: 남은 빈 공간에 들어갈 자리 없음")
            continue
        _, pl, occ = best
        placed.append(pl)
        new_spaces: list[Space] = []
        for s in spaces:
            new_spaces.extend(split_space(s, occ))
        rest = items[idx + 1:]
        min_dim = min((min(r.dims_mm) for r in rest), default=0.0)
        spaces = prune(new_spaces, min_dim)

    vol = sum(p.item.volume for p in placed)
    return EmsResult(box, placed, unplaced, spaces, vol / box.volume, f"{order_name}/{fit}", log)


# ---- (4-6) 여러 번 시도: 정렬 3가지 × 고르는 기준 3가지 = 9번, 최선 선택 ---------------------------
def ems_pack_best(items: list[Item], box: Box, grip: GripperSpec, cfg: PackingConfig,
                  group: bool = False, fixed=()) -> EmsResult:
    """정렬 기준 3가지 × 배치 기준 3가지 = 9번 돌려 가장 좋은 결과: 전부 넣음 → 이용률 → 높이 낮음.
    fixed: 부분 재계획 시 이미 상자에 놓인 물건 (결과 placements 앞쪽에 그대로 포함)."""
    results = [ems_pack(size_order(items, cfg, by, group), box, grip, cfg, by, fit, fixed)
               for by in ("volume", "footprint", "height") for fit in FITS]
    return max(results, key=lambda r: (r.complete, len(r.placements), r.utilization, -r.height_used,
                                       -len(r.spaces)))


def select_box_ems(items: list[Item], boxes: list[Box], grip: GripperSpec, cfg: PackingConfig,
                   preferred_box_id: str = "", group: bool = False) -> tuple[EmsResult | None, list[str]]:
    """원하는 상자(주문 JSON box)부터, 나머지는 작은 상자(부피)부터 시도해 처음 다 들어가는 상자."""
    order = sorted(boxes, key=lambda b: (b.box_id != preferred_box_id, b.volume))
    traces: list[str] = []
    for b in order:
        bx = Box(b.box_id, (max(b.inner_mm[:2]), min(b.inner_mm[:2]), b.inner_mm[2]))
        r = ems_pack_best(items, bx, grip, cfg, group)
        if r.complete:
            traces.append(f"{b.box_id}: 선택 (정렬 {r.order_name}, 이용률 {r.utilization:.0%}, "
                          f"높이 {r.height_used:.0f}mm, 남은 빈 공간 {len(r.spaces)}개)")
            return r, traces
        traces.append(f"{b.box_id}: {len(r.unplaced)}개 못 넣음 ({', '.join(i.instance_id for i in r.unplaced)})")
    return None, traces

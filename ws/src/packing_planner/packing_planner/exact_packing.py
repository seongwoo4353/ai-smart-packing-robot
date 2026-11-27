"""Phase 1 크기 기준 적재 — [3]·[5]·[6]단계: 빠른 탈락 검사 → 분기 한정 정확 탐색 → 상자 결정.

전체 7단계 중 이 파일이 맡는 부분
  [1] 크기 검출 (x,y,z + 쿼터니언)        box_selector.measure_from_pose
  [2] 측정 오차 반영 (간격 6mm, 높이 6mm)  bin_packing.PackingConfig / check_placement
  [3] 빠른 탈락 검사                      ▶ 이 파일 quick_reject()
  [4] 큰 것부터 + EMS 로 첫 답             ems_packing.ems_pack_best
  [5] 분기 한정으로 더 나은 답 확인         ▶ 이 파일 exact_pack()
  [6] 상자 결정 (1→2→2-1호 부피 순, 처음 다 들어가는 상자) ▶ 이 파일 select_box_exact()
  [7] 실행 순서(아래층 → 큰 것부터)·검사   planner.create_plan / validator.validate_plan

적용한 모델링
  - 목적함수: 3D-ODRPP(3D open-dimension rectangular packing problem)의 '모두 넣으면서 감싸는 부피 최소'.
    상자가 1 · 2 · 2-1호로 정해져 있으므로 ① 다 들어가는 가장 작은 상자(= 채움률 최대) ② 그 안에서 감싸는 부피 최소
    ③ 같으면 높이 낮은 것, 순서로 비교한다.
  - 후보 위치: 빈 최대 공간(EMS)의 안쪽 모서리 (Parreño 외 2008, Lai·Chan 1997).
    Extreme Point(Crainic·Perboli·Tadei 2008)처럼 '물건을 놓을 만한 점'만 후보로 둬서 탐색량을 줄인다.
  - 풀이: CP-SAT 대신 분기 한정(Branch & Bound). 이 환경에 OR-Tools 를 설치할 수 없어서 직접 구현.
    → '후보 위치 범위 안에서' 최적이다. 연속 좌표 전체에서의 최적을 증명하지는 않는다.

한계: 물건이 많아지면 경우의 수가 급격히 늘어난다. max_items(기본 5)를 넘거나 시간 상한(기본 2초)을
넘기면 그때까지 찾은 최선을 쓰고 optimal=False 로 표시한다.
"""
from __future__ import annotations

import time
from dataclasses import dataclass

from .bin_packing import Box, GripperSpec, Item, PackingConfig, Placement, check_placement, orientations
from .ems_packing import EmsResult, Space, ems_pack_best, initial_spaces, prune, split_space

EPS = 1e-6


@dataclass
class ExactResult:
    box: Box
    placements: list[Placement]
    bounding_volume: float       # 물건 전체를 감싸는 직육면체 부피 (mm³)
    height: float                # 쌓은 높이 (mm)
    utilization: float           # 물건 부피 합 / 상자 내부 부피
    optimal: bool                # 시간 안에 탐색을 끝냈으면 True (후보 위치 범위 안 최적)
    explored: int                # 탐색한 노드 수
    source: str                  # "ems"(첫 답이 최선) | "bnb"(분기 한정이 더 좋은 답을 찾음)
    spaces: list[Space]          # 끝나고 남은 빈 공간 (UI 표시용)

    @property
    def complete(self) -> bool:
        return True


# =============================================================================================
# [3단계] 빠른 탈락 검사 — 정확 탐색 전에 안 될 게 확실한 상자를 거른다
#   ① 물건 부피 합 > 상자 부피 (측정 오차 간격을 뺀 유효 공간 기준)
#   ② 물건 하나라도 긴 변·짧은 변·높이가 상자보다 큼 (0°/90° 회전만 허용)
# =============================================================================================
def quick_reject(items: list[Item], box: Box, cfg: PackingConfig) -> str:
    W, D, H = box.inner_mm
    t = cfg.tolerance_mm
    eff = (W - 2 * t, D - 2 * t, H - cfg.height_margin_mm)
    if sum(i.volume for i in items) > eff[0] * eff[1] * eff[2] + EPS:
        return "부피 합 초과"
    BL, BW = max(eff[:2]), min(eff[:2])
    for it in items:
        # 허용된 방향 중 하나라도 들어가면 통과 (기본: 세운 그대로 / 눕히기 허용 시: 6방향)
        ok = False
        for axes in orientations(it, cfg):
            l, w, h = (it.dims_mm[a] for a in axes)
            if max(l, w) <= BL + EPS and min(l, w) <= BW + EPS and h <= eff[2] + EPS:
                ok = True
                break
        if not ok:
            return f"{it.instance_id} 크기 초과"
    return ""


def bounding(placed: list[Placement]) -> tuple[float, float]:
    """감싸는 직육면체 부피와 높이. 기준점은 물건들의 최소 좌표."""
    if not placed:
        return 0.0, 0.0
    x0 = min(p.pos_mm[0] for p in placed)
    y0 = min(p.pos_mm[1] for p in placed)
    x1 = max(p.hi(0) for p in placed)
    y1 = max(p.hi(1) for p in placed)
    z1 = max(p.top for p in placed)
    return (x1 - x0) * (y1 - y0) * z1, z1


def _kind(it: Item) -> tuple:
    """크기·속성이 같은 물건은 서로 바꿔도 결과가 같다 → 한 번만 시도 (대칭 제거)."""
    return (it.product_id, it.dims_mm, it.temperature, it.is_valuable, round(it.fragility, 3), it.shape)


# =============================================================================================
# [5단계] 분기 한정 (Branch & Bound) — 첫 답보다 꽉 찬 배치가 있는지 끝까지 확인
#   분기(Branch): 남은 물건 중 하나 × 회전(0°/90°) × 빈 공간 안쪽 모서리 를 골라 놓아 본다
#   한정(Bound) : 지금까지 놓은 물건의 감싸는 부피가 이미 최선 답 이상이면 그 가지를 버린다
#                 (물건을 더 놓으면 감싸는 부피는 줄지 않으므로 안전한 가지치기)
#   중복 제거   : 같은 배치에 다른 순서로 도착한 상태는 한 번만 본다
#   시간 상한   : time_budget_s 를 넘기면 그때까지 최선을 반환 (optimal=False)
# =============================================================================================
def exact_pack(items: list[Item], box: Box, grip: GripperSpec, cfg: PackingConfig,
               incumbent: EmsResult | None = None, time_budget_s: float = 2.0,
               fixed: list[Placement] = ()) -> ExactResult | None:
    """fixed: 부분 재계획 시 이미 상자에 놓인 물건. 옮기지 않는 장애물로 탐색 시작 상태에 넣고,
    결과 placements 앞쪽에 그대로 포함한다 (뒤쪽이 새로 놓을 물건)."""
    W, D, H = box.inner_mm
    fixed = list(fixed)
    tol = cfg.tolerance_mm
    deadline = time.monotonic() + time_budget_s
    explored = 0
    timed_out = False
    seen: set = set()

    best_pls: list[Placement] | None = None
    best_key = (float("inf"), float("inf"))
    best_spaces: list[Space] = []
    source = "bnb"
    if incumbent is not None and incumbent.complete:            # [4단계] EMS 답을 첫 기준선으로
        best_pls = list(incumbent.placements)
        best_key = bounding(best_pls)
        best_spaces = list(incumbent.spaces)
        source = "ems"

    def candidates(it: Item, placed: list[Placement], spaces: list[Space]):
        out = []
        for axes in orientations(it, cfg):
            size = tuple(float(it.dims_mm[a]) for a in axes)
            for g in (0, 1, 2):   # 2 = 눕힌 경우 원래 높이 축이 수평이 됨
                gb = axes.index(g)
                if gb == 2:
                    continue
                width = it.grip_width(g)
                if width < grip.min_grip_mm or width + grip.open_margin_mm > grip.max_open_mm:
                    continue
                pad = (grip.finger_clearance_mm if gb == 0 else 0.0, grip.finger_clearance_mm if gb == 1 else 0.0)
                env = (size[0] + 2 * pad[0] + tol, size[1] + 2 * pad[1] + tol, size[2])
                for s in spaces:
                    sdx, sdy, sdz = s.dims
                    need_x = env[0] - (tol if s.x2 >= W - tol - EPS else 0.0)
                    need_y = env[1] - (tol if s.y2 >= D - tol - EPS else 0.0)
                    if need_x > sdx + EPS or need_y > sdy + EPS or env[2] > sdz + EPS:
                        continue
                    pos = (round(s.x1 + pad[0], 3), round(s.y1 + pad[1], 3), round(s.z1, 3))
                    free = check_placement(pos, size, gb, box, placed, grip, cfg, it)
                    if free is None:
                        continue
                    occ = Space(s.x1, s.y1, s.z1, s.x1 + env[0], s.y1 + env[1], s.z1 + env[2])
                    out.append((Placement(it, pos, size, axes, g, gb, width, free), occ))
            # 같은 위치·크기 중복 제거
        uniq = {}
        for pl, occ in out:
            uniq.setdefault((pl.pos_mm, pl.size_mm), (pl, occ))
        # 좋은 답을 빨리 찾도록 낮은 곳·안쪽 모서리부터 시도 → 기준선이 빨리 내려가 가지치기가 잘 된다
        return sorted(uniq.values(), key=lambda c: (c[0].pos_mm[2], c[0].pos_mm[0] + c[0].pos_mm[1]))

    def dfs(placed: list[Placement], spaces: list[Space], remaining: list[Item]) -> None:
        nonlocal explored, timed_out, best_pls, best_key, best_spaces, source
        if time.monotonic() > deadline:
            timed_out = True
            return
        explored += 1
        key_now = bounding(placed)
        if key_now >= best_key:                                   # 한정(Bound)
            return
        if not remaining:
            best_pls, best_key, best_spaces, source = list(placed), key_now, list(spaces), "bnb"
            return
        state = frozenset((p.item.instance_id, p.pos_mm, p.size_mm) for p in placed)
        if state in seen:                                         # 중복 제거
            return
        seen.add(state)
        tried_kinds = set()
        for idx, it in enumerate(remaining):                      # 분기(Branch): 어떤 물건을
            k = _kind(it)
            if k in tried_kinds:                                  # 대칭 제거
                continue
            tried_kinds.add(k)
            rest = remaining[:idx] + remaining[idx + 1:]
            min_dim = min((min(r.dims_mm) for r in rest), default=0.0)
            for pl, occ in candidates(it, placed, spaces):        # 분기: 어디에·어떤 회전으로
                new_spaces = []
                for s in spaces:
                    new_spaces.extend(split_space(s, occ))
                dfs(placed + [pl], prune(new_spaces, min_dim), rest)
                if timed_out:
                    return

    start = initial_spaces(box, cfg, fixed)
    # 큰 것부터 시도해야 초반에 좋은 답이 나온다 ([4단계]와 같은 정렬)
    dfs(list(fixed), start, sorted(items, key=lambda i: (-i.volume, -max(i.dims_mm))))
    if best_pls is None:
        return None
    vol = sum(p.item.volume for p in best_pls)
    return ExactResult(box, best_pls, best_key[0], best_key[1], vol / box.volume, not timed_out, explored,
                       source, best_spaces)


# =============================================================================================
# [6단계] 상자 결정 — 1호 → 2호 → 2-1호 (부피 순), 주문 JSON box 가 있으면 그 상자 먼저
#   상자가 정해져 있으므로 '처음 다 들어가는 상자' = '채움률이 가장 높은 상자'
#   상자마다: [3] 빠른 탈락 → [4] EMS 첫 답 → [5] 분기 한정
#   EMS 가 못 넣은 상자도 분기 한정은 끝까지 찾아본다 (그리디가 놓친 배치를 찾을 수 있음)
# =============================================================================================
def select_box_exact(items: list[Item], boxes: list[Box], grip: GripperSpec, cfg: PackingConfig,
                     preferred_box_id: str = "", time_budget_s: float = 2.0
                     ) -> tuple[ExactResult | None, list[str]]:
    traces: list[str] = []
    for b in sorted(boxes, key=lambda b: (b.box_id != preferred_box_id, b.volume)):
        bx = Box(b.box_id, (max(b.inner_mm[:2]), min(b.inner_mm[:2]), b.inner_mm[2]))
        why = quick_reject(items, bx, cfg)                                    # [3]
        if why:
            traces.append(f"{b.box_id}: 빠른 탈락 ({why})")
            continue
        ems = ems_pack_best(items, bx, grip, cfg)                             # [4]
        r = exact_pack(items, bx, grip, cfg, ems if ems.complete else None, time_budget_s)   # [5]
        if r is None:
            traces.append(f"{b.box_id}: 배치 없음 (EMS 실패, 분기 한정으로도 못 찾음)")
            continue
        fill = sum(p.item.volume for p in r.placements) / max(r.bounding_volume, EPS)
        traces.append(f"{b.box_id}: 선택 — 채움률(상자) {r.utilization:.0%}, 감싸는 부피 {r.bounding_volume / 1e6:.2f}L "
                      f"(그 안 채움 {fill:.0%}), 높이 {r.height:.0f}mm, "
                      f"{'최적 확인' if r.optimal else '시간 상한 도달'}, 탐색 {r.explored}회, 답 출처 {r.source}")
        return r, traces
    return None, traces

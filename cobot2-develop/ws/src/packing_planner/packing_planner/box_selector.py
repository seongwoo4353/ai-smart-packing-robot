"""규칙 기반 상자 선택 + 층(layer) 적재 (팀 규칙 2~4, 2026-11-26).

규칙
  1) 크기 검출: 인지가 준 물건 치수 (x, y, z) + 쿼터니언으로, 실제로 세워진 축을 높이로 판단
  2) 상자 1호 211×180×90, 2호 260×170×150, 2-1호 340×245×100 (내부, mm) 중 가장 적합한 상자 선택
  3) 먼저 상자 바닥(가로×세로)에 모든 물건이 들어가는지, 그다음 높이로 결정
  4) 물건은 가장 긴 면 기준. 같은 층에서 '앞 물건의 가장 긴 면 + 다음 물건의 가장 짧은 면'이
     상자의 가장 긴 면을 넘으면 다음 물건을 2층으로 올림
  5) 사진처럼 쌓이게 하는 온톨로지 순서: 냉장·냉동품 아래층, 바닥 면적이 큰 물건(몽쉘 상자)을 1층에,
     작은 물건(오레오·빼빼로)을 그 위 2층에. 위 적재 금지 물건은 마지막(맨 위)

규칙대로 만든 배치는 bin_packing.check_placement 로 한 번 더 검사한다(지지율, 손가락 여유, 위 적재 금지).
규칙이 물리적으로 안 되는 배치를 내면 그 상자는 탈락하고 이유를 trace 에 남긴다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .bin_packing import Box, GripperSpec, Item, PackingConfig, Placement, check_placement
from .transforms import quat_to_matrix


# =============================================================================================
# [1단계] 크기 검출 — 인지가 준 상품 좌표계 치수(x, y, z) + 자세 쿼터니언 → 긴 변·짧은 변·높이
#   x·y·z 는 상품 자체 기준이라 어떻게 놓였는지 모른다. 쿼터니언을 회전행렬 R 로 바꾸면
#   R 의 각 열 = 선반 좌표계에서 본 상품의 x·y·z 축. 그중 선반 z축과 가장 나란한 축의 치수가 높이.
#   예) 오레오(200×50×50)를 세워 두면 높이 200 → 1·3호(높이 90·100) 탈락
# =============================================================================================
def measure_from_pose(dims_m: tuple[float, float, float],
                      quat: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    """물건 좌표계 치수(x,y,z, m) + 자세 쿼터니언 -> (긴 변, 짧은 변, 높이) mm, 긴 변 방향 yaw(rad).

    회전행렬의 각 열(물건의 x·y·z축) 중 선반 z축과 가장 나란한 축의 치수를 높이로 본다.
    """
    R = quat_to_matrix(quat)
    dims = np.array(dims_m, dtype=float) * 1000.0
    k = int(np.argmax(np.abs(R[2, :])))           # 위를 향한 물건 축
    i, j = [a for a in range(3) if a != k]
    if dims[i] < dims[j]:
        i, j = j, i                                 # i = 긴 변 축
    v = R[:, i]
    return float(dims[i]), float(dims[j]), float(dims[k]), math.atan2(v[1], v[0])


# --------------------------------------------------------------------------- 결과 기록
@dataclass
class BoxTrace:
    """상자 하나를 검토한 기록 (분석·UI 표시용)."""
    box_id: str
    footprint_ok: bool = False
    footprint_fail: list[str] = field(default_factory=list)
    layers: list[list[str]] = field(default_factory=list)   # 층별 instance_id
    height_used_mm: float = 0.0
    height_ok: bool = False
    physics_fail: list[str] = field(default_factory=list)   # 규칙 배치가 물리 검사에 걸린 이유
    selected: bool = False

    def summary(self) -> str:
        if not self.footprint_ok:
            return f"{self.box_id}: 바닥 면적 탈락 ({', '.join(self.footprint_fail)})"
        layers = " / ".join(f"{n}층[{', '.join(ids)}]" for n, ids in enumerate(self.layers, 1))
        if not self.height_ok:
            return f"{self.box_id}: 높이 탈락 ({self.height_used_mm:.0f}mm 필요) {layers}"
        if self.physics_fail:
            return f"{self.box_id}: 배치 검사 탈락 ({'; '.join(self.physics_fail[:2])}) {layers}"
        return f"{self.box_id}: 선택 {layers}, 높이 {self.height_used_mm:.0f}mm"


@dataclass(frozen=True)
class RuleConfig:
    overflow: str = "layer"     # layer: 규칙 4 그대로(넘치면 2층) / row_then_layer: 같은 층 옆줄 먼저, 그래도 넘치면 2층
    center_rows: bool = True    # 줄을 상자 세로 방향 가운데에 둔다 (양쪽 손가락 여유 확보)


# --------------------------------------------------------------------------- 5) 온톨로지 순서
def stacking_order(items: list[Item], pcfg: PackingConfig, group_same_kind: bool = False) -> list[Item]:
    """D2 적재 우선순위 (층 쌓기 순서 = 아래층부터).

    1) 냉동 → 냉장 → 상온 (온도 층 규칙: 차가운 것이 아래층)
    2) 위에 쌓을 수 있는 물건 먼저 (위 적재 금지 물건은 맨 위)
    3) 바닥 면적 큰 것 → 무거운 것 → 높은 것 (사진 방식: 큰 상자 1층, 작은 상자 2층)
    같은 물체끼리 모으기가 켜져 있으면 같은 product_id 를 연달아 놓는다.
    """
    from .bin_packing import TEMP_RANK
    key = lambda it: (TEMP_RANK.get(it.temperature, 2), bool(it.no_stack_reason(pcfg)),
                      -(it.dims_mm[0] * it.dims_mm[1]), -it.weight_g, -it.dims_mm[2])
    ordered = sorted(items, key=key)
    if not group_same_kind:
        return ordered
    out, seen = [], set()
    for it in ordered:
        if it.product_id in seen:
            continue
        seen.add(it.product_id)
        out.extend(x for x in ordered if x.product_id == it.product_id)
    return out


# --------------------------------------------------------------------------- 3) 바닥 면적 검사
def footprint_fits(item: Item, box: Box, pcfg: PackingConfig) -> bool:
    """물건 긴 변 ≤ 상자 긴 변, 짧은 변 ≤ 상자 짧은 변 (벽 간격 포함). 90° 회전만 허용."""
    L, W = item.dims_mm[0], item.dims_mm[1]
    BL, BW = max(box.inner_mm[:2]), min(box.inner_mm[:2])
    t = 2 * pcfg.tolerance_mm
    return L <= BL - t and W <= BW - t


# --------------------------------------------------------------------------- 4) 층 쌓기
def _grip_axis(item: Item, axes: tuple[int, int, int], grip: GripperSpec) -> tuple[int, int] | None:
    """(로컬 파지 축, 상자 파지 축). 상자 세로(y) 방향으로 잡을 수 있으면 우선."""
    options = []
    for g in (0, 1):
        w = item.grip_width(g)
        if grip.min_grip_mm <= w and w + grip.open_margin_mm <= grip.max_open_mm:
            options.append((g, axes.index(g)))
    options.sort(key=lambda o: o[1] != 1)  # 상자 y축 파지 우선
    return options[0] if options else None


def build_layers(items: list[Item], box: Box, grip: GripperSpec, pcfg: PackingConfig,
                 rcfg: RuleConfig) -> tuple[list[Placement], list[list[str]], list[str]]:
    """규칙 4로 층을 만든다. 상자 x축 = 상자 가장 긴 면.

    반환: (배치 목록, 층별 instance_id, 규칙상 못 놓은 이유)
    """
    BL, BW, BH = box.inner_mm
    tol, fc = pcfg.tolerance_mm, grip.finger_clearance_mm
    placements: list[Placement] = []
    layers: list[list[str]] = [[]]
    errors: list[str] = []

    z0 = 0.0                # 현재 층 바닥 높이
    layer_top = 0.0         # 현재 층에서 가장 높은 윗면
    x_used = 0.0            # 현재 줄에서 쓴 길이 (상자 긴 면 방향)
    row_y = tol             # 현재 줄 시작 y (row_then_layer)
    row_depth = 0.0
    first_in_row = True

    for it in items:
        L, W, H = it.dims_mm
        # 규칙 4: 줄의 첫 물건은 가장 긴 면을 상자 긴 면 방향으로, 다음 물건은 가장 짧은 면을 긴 면 방향으로
        # (단 짧은 면 방향으로 돌리면 긴 변이 상자 짧은 면에 들어가야 함)
        def orient(first: bool):
            if not first and L <= BW - 2 * tol:
                return (1, 0, 2), W, L       # axes, 차지 길이(x), 깊이(y)
            return (0, 1, 2), L, W

        placed = False
        for _ in range(3):  # 현재 줄 → (옆줄) → 새 층
            axes, occ_x, dep_y = orient(first_in_row)
            ga = _grip_axis(it, axes, grip)
            if ga is None:
                errors.append(f"{it.instance_id}: RG2로 잡을 수 있는 방향 없음")
                placed = True
                break
            g_local, g_box = ga
            pad_x = fc if g_box == 0 else 0.0        # x 방향으로 잡으면 앞뒤 손가락 공간
            x = (tol if first_in_row else x_used + tol) + pad_x
            fits_x = x + occ_x + pad_x <= BL - tol + 1e-6
            pad_y = fc if g_box == 1 else 0.0        # y 방향으로 잡으면 양옆 손가락 공간
            if fits_x:
                if rcfg.overflow == "layer" and rcfg.center_rows:
                    y = max(tol, (BW - dep_y) / 2.0)
                else:
                    y = row_y + pad_y
                if y + dep_y + (0.0 if rcfg.overflow == "layer" else pad_y) > BW - tol + 1e-6:
                    fits_x = False
            if fits_x:
                pos = (round(x, 3), round(y, 3), round(z0, 3))
                size = tuple(float(it.dims_mm[a]) for a in axes)
                placements.append(Placement(it, pos, size, axes, g_local, g_box, it.grip_width(g_local), 0.0))
                layers[-1].append(it.instance_id)
                x_used = x + occ_x + pad_x
                row_depth = max(row_depth, dep_y + 2 * pad_y)
                layer_top = max(layer_top, z0 + H)
                first_in_row = False
                placed = True
                break
            # 넘침
            if (rcfg.overflow == "row_then_layer" and not first_in_row
                    and row_y + row_depth + tol + min(L, W) <= BW - tol):
                row_y = row_y + row_depth + tol       # 같은 층 옆줄
                row_depth, x_used, first_in_row = 0.0, 0.0, True
                continue
            if first_in_row and not layers[-1]:
                errors.append(f"{it.instance_id}: 빈 층에도 들어가지 않음")
                placed = True
                break
            # 규칙 4: 2층(다음 층)으로
            z0, layer_top = layer_top, layer_top
            layers.append([])
            x_used, row_y, row_depth, first_in_row = 0.0, tol, 0.0, True
        if not placed:
            errors.append(f"{it.instance_id}: 배치 실패")
    return placements, [l for l in layers if l], errors


# --------------------------------------------------------------------------- 2) 상자 선택
def select_box(items: list[Item], boxes: list[Box], grip: GripperSpec, pcfg: PackingConfig,
               rcfg: RuleConfig = RuleConfig(), group_same_kind: bool = False
               ) -> tuple[Box | None, list[Placement], list[BoxTrace]]:
    """작은 상자(부피)부터: 바닥 면적 → 층 쌓기·높이 → 물리 검사. 처음 통과한 상자 선택."""
    order = stacking_order(items, pcfg, group_same_kind)
    traces: list[BoxTrace] = []
    for box in sorted(boxes, key=lambda b: b.volume):
        # 상자 x축을 가장 긴 면으로 맞춘다
        bx = Box(box.box_id, (max(box.inner_mm[:2]), min(box.inner_mm[:2]), box.inner_mm[2]))
        tr = BoxTrace(box.box_id)
        traces.append(tr)
        tr.footprint_fail = [it.instance_id for it in order if not footprint_fits(it, bx, pcfg)]
        tr.footprint_ok = not tr.footprint_fail
        if not tr.footprint_ok:
            continue
        pls, layers, errs = build_layers(order, bx, grip, pcfg, rcfg)
        tr.layers = layers
        tr.height_used_mm = max((p.top for p in pls), default=0.0)
        tr.height_ok = not errs and tr.height_used_mm <= bx.inner_mm[2] - pcfg.height_margin_mm + 1e-6
        if errs:
            tr.physics_fail.extend(errs)
        if not tr.height_ok:
            continue
        # 물리 검사: 지지율, 위 적재 금지, 손가락 여유, 온도 분리
        checked: list[Placement] = []
        for p in pls:
            free = check_placement(p.pos_mm, p.size_mm, p.grip_axis_box, bx, checked, grip, pcfg, p.item)
            if free is None:
                tr.physics_fail.append(_why(p, checked, bx, grip, pcfg))
                break
            checked.append(Placement(p.item, p.pos_mm, p.size_mm, p.axes, p.grip_axis_local,
                                     p.grip_axis_box, p.grip_width_mm, free))
        if tr.physics_fail:
            continue
        tr.selected = True
        return bx, checked, traces
    return None, [], traces


def _why(p: Placement, placed: list[Placement], box: Box, grip: GripperSpec, pcfg: PackingConfig) -> str:
    """check_placement 실패 이유를 사람이 읽을 수 있게 추정."""
    from .bin_packing import supporters, _finger_side_free
    if p.pos_mm[2] > 0.5:
        sup = supporters(p.pos_mm, p.size_mm, placed)
        ratio = sum(a for _, a in sup) / (p.size_mm[0] * p.size_mm[1])
        bad = [s.item.instance_id for s, _ in sup if s.item.no_stack_reason(pcfg)]
        if bad:
            return f"{p.item.instance_id}: 위 적재 금지 물건({', '.join(bad)}) 위"
        if ratio < pcfg.min_support_ratio:
            return f"{p.item.instance_id}: 아래 지지 {ratio:.0%} < {pcfg.min_support_ratio:.0%}"
    free = _finger_side_free(p.pos_mm, p.size_mm, p.grip_axis_box, box, placed, grip)
    if free < grip.finger_clearance_mm:
        return f"{p.item.instance_id}: 손가락 여유 {max(free, 0):.0f}mm < {grip.finger_clearance_mm:.0f}mm"
    return f"{p.item.instance_id}: 겹침·온도 분리·경계 위반"

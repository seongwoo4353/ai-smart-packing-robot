"""포장 조건(온톨로지 포장 규칙) 판정. 계획(목표 자리)과 실제로 놓인 자리 모두에 쓴다.

  same_temperature : 같은 온도 물건끼리 한 구역. 같은 온도 물건들을 감싸는 3D 범위 안에 다른 온도 물건이 끼면 위반
                     (냉장품을 상온 물건 위에 올리지 않는 '온도 층'은 배치 코어 check_placement 가 이미 막음)
  heavy_bottom     : 무거운 것 아래. 어떤 물건 바로 위 · 그 위(바닥 면이 겹치고 더 높이 있음)에 더 무거운 물건이 있으면 위반
  valuable_top     : 귀중품은 위로. 귀중품 위에 다른 물건이 있으면 위반 + 귀중품보다 늦게 놓는 일반 물건이 있으면 위반
                     (= 귀중품은 마지막 순서, 위가 비어 있음)
  cold_bottom      : 차가운 것은 아래로. 냉장 · 냉동품은 상자 바닥에 놓거나 다른 차가운 물건 위에만 (상온 물건 위면 위반)
  same_attributes  : 같은 속성끼리 모으기 (2026-11-27 사용자). 속성 = 온도 + 무게 구간 + 귀중품 여부, same_temperature 와 같은 판정
                     무게 구간 경계 rules["weight_bands_g"] (기본 [100, 250] → 가벼움 · 보통 · 무거움)
  same_kind        : 같은 상품끼리 (product_id 기준, same_temperature 와 같은 판정). 기본 off
"""
from __future__ import annotations

from core.bin_packing import Placement

EPS = 1.0   # mm, 맞닿은 것은 겹침으로 보지 않음

RULE_NAMES = {"same_temperature": "같은 온도끼리", "heavy_bottom": "무거운 것 아래", "cold_bottom": "차가운 것 아래",
              "valuable_top": "귀중품 위로", "same_attributes": "같은 속성끼리", "same_kind": "같은 상품끼리"}
WEIGHT_BAND_NAMES = ("가벼움", "보통", "무거움")


def attr_key(p: Placement, bands=(100.0, 250.0)) -> str:
    """같은 속성 판단 키: 온도 / 무게 구간 / 귀중품."""
    w = p.item.weight_g
    band = sum(w >= b for b in bands)
    name = WEIGHT_BAND_NAMES[band] if band < len(WEIGHT_BAND_NAMES) else f"구간{band}"
    return f"{p.item.temperature}/{name}" + ("/귀중품" if p.item.is_valuable else "")


def _ov(a1, a2, b1, b2) -> float:
    return min(a2, b2) - max(a1, b1)


def _xy_overlap(a: Placement, b: Placement) -> bool:
    return (_ov(a.pos_mm[0], a.hi(0), b.pos_mm[0], b.hi(0)) > EPS
            and _ov(a.pos_mm[1], a.hi(1), b.pos_mm[1], b.hi(1)) > EPS)


def above(a: Placement, b: Placement) -> bool:
    """a 가 b 위쪽(바닥 면이 겹치고 a 바닥이 b 윗면 이상)에 있는가."""
    return _xy_overlap(a, b) and a.pos_mm[2] >= b.top - EPS


def _group_violations(pls: list[Placement], key, label: str, name_of) -> list[str]:
    out = []
    groups: dict[str, list[Placement]] = {}
    for p in pls:
        groups.setdefault(key(p), []).append(p)
    for g, mem in groups.items():
        if len(mem) < 2:
            continue
        lo = [min(p.pos_mm[i] for p in mem) for i in range(3)]
        hi = [max(p.hi(i) for p in mem) for i in range(3)]
        for o in pls:
            if key(o) == g:
                continue
            if all(_ov(lo[i], hi[i], o.pos_mm[i], o.hi(i)) > EPS for i in range(3)):
                out.append(f"{label}: {name_of(o)}({key(o)}) 이 {g} 구역 사이에 있음")
    return out


def check_rules(placements: list[Placement], rules: dict, name_of=lambda p: p.item.instance_id) -> list[str]:
    """위반 목록 (비면 통과). placements 순서 = 놓는 순서."""
    pls = [p for p in placements if not p.item.is_icepack]
    out: list[str] = []
    if rules.get("same_temperature"):
        out += _group_violations(pls, lambda p: p.item.temperature, RULE_NAMES["same_temperature"], name_of)
    if rules.get("same_attributes"):
        bands = tuple(rules.get("weight_bands_g", (100.0, 250.0)))
        out += _group_violations(pls, lambda p: attr_key(p, bands), RULE_NAMES["same_attributes"], name_of)
    if rules.get("same_kind"):
        out += _group_violations(pls, lambda p: p.item.product_id, RULE_NAMES["same_kind"], name_of)
    if rules.get("cold_bottom"):
        for a in pls:
            if not a.item.is_cold:
                continue
            for b in pls:
                if b is not a and above(a, b) and not b.item.is_cold:
                    out.append(f"{RULE_NAMES['cold_bottom']}: 차가운 {name_of(a)} 이 상온 {name_of(b)} 위에 있음")
    if rules.get("heavy_bottom"):
        for a in pls:
            for b in pls:
                if a is not b and above(a, b) and a.item.weight_g > b.item.weight_g:
                    out.append(f"{RULE_NAMES['heavy_bottom']}: {name_of(a)}({a.item.weight_g:.0f}g) 이 "
                               f"{name_of(b)}({b.item.weight_g:.0f}g) 위에 있음")
    if rules.get("valuable_top"):
        for k, v in enumerate(pls):
            if not v.item.is_valuable:
                continue
            for o in pls:
                if o is not v and above(o, v):
                    out.append(f"{RULE_NAMES['valuable_top']}: 귀중품 {name_of(v)} 위에 {name_of(o)} 이 있음")
            late = [name_of(o) for o in pls[k + 1:] if not o.item.is_valuable]
            if late:
                out.append(f"{RULE_NAMES['valuable_top']}: 귀중품 {name_of(v)} 을 {', '.join(late)} 보다 먼저 놓음")
    return out


def floor_fill(placements: list[Placement], box_inner_mm) -> float:
    """선호 '아래 부분이 꽉 차 있으면 좋다': 상자 바닥에 닿은 물건 바닥 면적 합 / 상자 바닥 면적 (0~1).
    원통 · 육각기둥은 실제 바닥 면적 비율(fill_factor)을 곱한다."""
    W, D = box_inner_mm[0], box_inner_mm[1]
    area = sum(p.size_mm[0] * p.size_mm[1] * (p.item.fill_factor or 1.0)
               for p in placements if p.pos_mm[2] < EPS)
    return area / (W * D) if W * D > 0 else 0.0

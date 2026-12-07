"""② 상자 하나: 빠른 첫 답 (EMS 여러 순서) → 분기 한정 (§10.5).

plan-agents rule_search 와 다른 점 (같은 결과를 더 적은 계산으로)
  - 지연 후보: 후보 자리를 모두 검사 · 정렬하지 않고, 우선순위(높이 → 같은 묶음 거리 → 구석) 순으로 꺼내며
    검사를 통과한 것이 branch 개 모이면 멈춘다. (plan-agents: 전부 검사 → 정렬 → 앞 10 개)
  - 그리퍼 여유 없음: 쥐는 방향별로 같은 자리를 2 번 검사하던 것과 손가락 자리 계산을 뺀다.
  - 조건 즉시 가지치기를 '새 물건 하나 vs 놓인 물건' O(n) 으로 (plan-agents: 매번 전체 check_rules O(n²)).
  - 순서 순열을 처음부터 다시 도는 대신, 매 단계 '남은 물건 종류' 로 가지를 치고 같은 부분 배치는
    한 번만 본다 (전치표). 같은 상품끼리 순서만 다른 가지는 저절로 하나가 된다.
  - 한도: 확인 노드 수 + 시간. 한도에 걸리거나 가지를 잘랐으면 '모름', 끝까지 다 봤으면 '안 들어감 (후보 자리 안에서)'.
최종 배치는 core.check_placement(그리퍼 여유 없음) + rules.check_rules 로 다시 검사한다 (verify).
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

from core.bin_packing import (EPS, TEMP_RANK, TOUCH_MM, Box, Item, PackingConfig, Placement, check_placement,
                               temperature_conflict)
from core.ems_packing import FITS, ems_pack, size_order

from agent.rules import WEIGHT_BAND_NAMES, check_rules

from .common import NOGRIP, oris


@dataclass
class BoxResult:
    box_id: str
    status: str                       # fit | no_fit | unknown
    placements: list[Placement] = field(default_factory=list)
    method: str = ""                  # bound | ems | bnb | bnb-exhausted | budget
    reasons: list[str] = field(default_factory=list)
    nodes: int = 0
    checks: int = 0
    seconds: float = 0.0
    tipping: bool = False


# ------------------------------------------------------------------ 검사 (core.check_placement 에서 손가락 검사만 뺀 것)
def place_ok(pos, size, it: Item, box: Box, placed: list[Placement], pcfg: PackingConfig) -> bool:
    tol = pcfg.tolerance_mm
    W, D, H = box.inner_mm
    x1, y1, z1 = pos
    x2, y2, z2 = x1 + size[0], y1 + size[1], z1 + size[2]
    if x1 < tol - EPS or y1 < tol - EPS or z1 < -EPS or x2 > W - tol + EPS or y2 > D - tol + EPS \
            or z2 > H - pcfg.height_margin_mm + EPS:
        return False
    sup_area = 0.0
    sups = []
    for p in placed:
        px1, py1, pz1 = p.pos_mm
        px2, py2, pz2 = px1 + p.size_mm[0], py1 + p.size_mm[1], pz1 + p.size_mm[2]
        if (x1 < px2 + tol - EPS and px1 < x2 + tol - EPS and y1 < py2 + tol - EPS and py1 < y2 + tol - EPS
                and z1 < pz2 - EPS and pz1 < z2 - EPS):
            return False
        ox = min(x2, px2) - max(x1, px1)
        oy = min(y2, py2) - max(y1, py1)
        if ox > EPS and oy > EPS and pz1 >= z2 - EPS:
            return False                                  # 목표 자리 위에 이미 물건 (위에서 못 내림)
        if temperature_conflict(it, p.item):
            sep = pcfg.temp_separation_mm
            if x1 < px2 + sep - EPS and px1 < x2 + sep - EPS and y1 < py2 + sep - EPS and py1 < y2 + sep - EPS:
                return False
        if z1 >= TOUCH_MM and abs(pz2 - z1) <= TOUCH_MM and ox > 0 and oy > 0:
            sup_area += ox * oy * (p.item.fill_factor or 1.0)
            sups.append(p)
    if z1 >= TOUCH_MM:
        if sup_area / (size[0] * size[1]) < pcfg.min_support_ratio:
            return False
        for p in sups:
            if p.item.no_stack_reason(pcfg):
                return False
            if TEMP_RANK.get(it.temperature, 2) < TEMP_RANK.get(p.item.temperature, 2) and not p.item.is_icepack:
                return False
    return True


# ------------------------------------------------------------------ 포장 조건: 새 물건 하나만 추가 검사 (O(n))
def _xy(a: Placement, b: Placement) -> bool:
    return (min(a.hi(0), b.hi(0)) - max(a.pos_mm[0], b.pos_mm[0]) > 1.0
            and min(a.hi(1), b.hi(1)) - max(a.pos_mm[1], b.pos_mm[1]) > 1.0)


def _above(a: Placement, b: Placement) -> bool:
    return _xy(a, b) and a.pos_mm[2] >= b.top - 1.0


class RuleCheck:
    """rules.check_rules 와 같은 판정을, '이전 배치는 통과했다' 는 가정으로 새 물건 하나만 본다.
    새 물건은 늘 나중에 놓이고 놓인 물건 아래로 못 들어가므로(place_ok), 위 · 아래 관계는 '새 것이 위' 뿐."""

    def __init__(self, rules: dict):
        self.r = rules
        bands = tuple(rules.get("weight_bands_g", (100.0, 250.0)))
        self.keys = []
        if rules.get("same_temperature"):
            self.keys.append(lambda it: it.temperature)
        if rules.get("same_attributes"):
            def ak(it, bands=bands):
                band = sum(it.weight_g >= b for b in bands)
                name = WEIGHT_BAND_NAMES[band] if band < len(WEIGHT_BAND_NAMES) else f"구간{band}"
                return f"{it.temperature}/{name}" + ("/귀중품" if it.is_valuable else "")
            self.keys.append(ak)
        if rules.get("same_kind"):
            self.keys.append(lambda it: it.product_id)

    def group_key(self, it: Item):
        return self.keys[-1](it) if self.keys else None

    def ok(self, placed: list[Placement], pl: Placement) -> bool:
        a = pl.item
        if a.is_icepack:
            return True
        pls = [p for p in placed if not p.item.is_icepack]
        r = self.r
        for b in pls:
            up = _above(pl, b)
            if up:
                if r.get("cold_bottom") and a.is_cold and not b.item.is_cold:
                    return False
                if r.get("heavy_bottom") and a.weight_g > b.item.weight_g:
                    return False
                if r.get("valuable_top") and b.item.is_valuable:
                    return False
            if r.get("valuable_top") and b.item.is_valuable and not a.is_valuable:
                return False                                   # 귀중품보다 늦게 놓는 일반 물건
        for key in self.keys:
            if not self._group_ok(pls, pl, key):
                return False
        return True

    @staticmethod
    def _box_of(mem):
        lo = [min(p.pos_mm[i] for p in mem) for i in range(3)]
        hi = [max(p.hi(i) for p in mem) for i in range(3)]
        return lo, hi

    @staticmethod
    def _in(lo, hi, o: Placement) -> bool:
        return all(min(hi[i], o.hi(i)) - max(lo[i], o.pos_mm[i]) > 1.0 for i in range(3))

    def _group_ok(self, pls, pl, key) -> bool:
        k = key(pl.item)
        mates = [p for p in pls if key(p.item) == k]
        if mates:                                             # 새 물건이 들어간 묶음 범위가 커짐 → 다른 묶음 물건이 끼는지
            lo, hi = self._box_of(mates + [pl])
            if any(key(o.item) != k and self._in(lo, hi, o) for o in pls):
                return False
        groups: dict = {}
        for p in pls:
            groups.setdefault(key(p.item), []).append(p)
        for g, mem in groups.items():                         # 새 물건이 다른 묶음 범위 안에 끼는지
            if g == k or len(mem) < 2:
                continue
            lo, hi = self._box_of(mem)
            if self._in(lo, hi, pl):
                return False
        return True


def verify(placements: list[Placement], box: Box, pcfg: PackingConfig, rules: dict) -> list[str]:
    """최종 검사: plan-agents 공통 검사 함수 그대로 (그리퍼 여유만 없음)."""
    out = []
    for k, p in enumerate(placements):
        if check_placement(p.pos_mm, p.size_mm, p.grip_axis_box, box, placements[:k], NOGRIP, pcfg, p.item) is None:
            out.append(f"{p.item.instance_id}: 배치 검사 실패")
    return out + check_rules(placements, rules)


def make_pl(it: Item, pos, axes) -> Placement:
    size = tuple(float(it.dims_mm[a]) for a in axes)
    g = 1 if axes.index(1) != 2 else 0                       # 쥐는 축은 기록용 (계획에서는 안 봄)
    return Placement(it, tuple(round(v, 3) for v in pos), size, axes, g, axes.index(g), it.grip_width(g), 0.0)


# ------------------------------------------------------------------ 빠른 첫 답
def ems_first(items: list[Item], box: Box, pcfg: PackingConfig, rules: dict) -> list[Placement] | None:
    seqs = [size_order(items, pcfg, by) for by in ("volume", "footprint", "height")]
    seqs.append(sorted(items, key=lambda it: (it.is_valuable, not it.is_cold, -it.weight_g, -it.volume)))
    for seq in seqs:
        for fit in FITS:
            r = ems_pack(seq, box, NOGRIP, pcfg, "fast", fit)
            if r.complete and not check_rules(r.placements, rules):
                return list(r.placements)
    return None


# ------------------------------------------------------------------ 분기 한정
class BnB:
    def __init__(self, box: Box, pcfg: PackingConfig, rules: dict, max_nodes: int, deadline: float,
                 branch: int = 8, max_solutions: int = 1):
        self.box, self.pcfg, self.rules = box, pcfg, rules
        self.rc = RuleCheck(rules)
        self.max_nodes, self.deadline, self.branch, self.max_solutions = max_nodes, deadline, branch, max_solutions
        self.nodes = self.checks = 0
        self.truncated = False            # 가지를 잘랐거나 한도에 걸림 → '안 들어감' 이라고 말할 수 없음
        self.seen: set = set()
        self.solutions: list[list[Placement]] = []
        W, D, H = box.inner_mm
        self.free_vol = (W - 2 * pcfg.tolerance_mm) * (D - 2 * pcfg.tolerance_mm) * (H - pcfg.height_margin_mm)

    def out(self) -> bool:
        if self.nodes >= self.max_nodes or time.monotonic() > self.deadline:
            self.truncated = True
            return True
        return len(self.solutions) >= self.max_solutions

    def cands(self, it: Item, placed: list[Placement]):
        """우선순위 순으로 꺼내며 검사 (지연). 통과한 것이 branch 개 모이면 멈춤."""
        tol = self.pcfg.tolerance_mm
        W, D, _ = self.box.inner_mm
        gk = self.rc.group_key(it) if self.rc.keys else None
        mates = [p for p in placed if gk is not None and self.rc.group_key(p.item) == gk]
        if mates:
            cx = sum(p.pos_mm[0] + p.size_mm[0] / 2 for p in mates) / len(mates)
            cy = sum(p.pos_mm[1] + p.size_mm[1] / 2 for p in mates) / len(mates)
        zs = sorted({0.0} | {round(p.top, 3) for p in placed})
        out: list[Placement] = []
        seen_pos = set()
        for z in zs:
            level = []
            for axes in oris(it, self.pcfg):
                size = tuple(float(it.dims_mm[a]) for a in axes)
                xs = {tol, W - tol - size[0]} | {p.hi(0) + tol for p in placed} | {p.pos_mm[0] - tol - size[0] for p in placed}
                ys = {tol, D - tol - size[1]} | {p.hi(1) + tol for p in placed} | {p.pos_mm[1] - tol - size[1] for p in placed}
                xs = [round(v, 3) for v in xs if tol - EPS <= v <= W - tol - size[0] + EPS]
                ys = [round(v, 3) for v in ys if tol - EPS <= v <= D - tol - size[1] + EPS]
                for y in ys:
                    for x in xs:
                        if mates:
                            k = abs(x + size[0] / 2 - cx) + abs(y + size[1] / 2 - cy)
                        else:
                            k = x + y
                        level.append((k, axes != (0, 1, 2), x, y, axes, size))
            level.sort(key=lambda t: t[:4])
            for k, _, x, y, axes, size in level:
                sig = (x, y, z, size)
                if sig in seen_pos:
                    continue
                seen_pos.add(sig)
                self.checks += 1
                if not place_ok((x, y, z), size, it, self.box, placed, self.pcfg):
                    continue
                pl = make_pl(it, (x, y, z), axes)
                if not self.rc.ok(placed, pl):
                    continue
                out.append(pl)
                if len(out) >= self.branch:
                    self.truncated = True      # 더 있을 수 있음 (다 안 봄)
                    return out
        return out

    def types(self, remaining: list[Item], last: Item | None):
        """남은 물건 종류 (같은 상품 · 같은 크기 = 같은 종류). 조건 순서: 차가운 것 → 무거운 것 → 큰 것, 귀중품은 마지막."""
        seen, out = set(), []
        lastg = self.rc.group_key(last) if (last is not None and self.rc.keys) else None
        nonval = any(not it.is_valuable for it in remaining)
        for it in sorted(remaining, key=lambda it: (it.is_valuable,
                                                    lastg is not None and self.rc.group_key(it) != lastg,
                                                    not it.is_cold, -it.weight_g, -it.volume, it.instance_id)):
            if self.rules.get("valuable_top") and it.is_valuable and nonval:
                continue
            sig = (it.product_id, it.dims_mm, it.temperature, it.weight_g, it.is_valuable, it.shape)
            if sig in seen:
                continue
            seen.add(sig)
            out.append(it)
        return out

    def rec(self, placed: list[Placement], remaining: list[Item]):
        self.nodes += 1
        if self.out():
            return
        if not remaining:
            self.solutions.append(list(placed))
            return
        st = frozenset((p.item.product_id, p.pos_mm, p.axes) for p in placed)
        if st in self.seen:
            return
        self.seen.add(st)
        if sum(it.volume for it in remaining) > self.free_vol - sum(p.item.volume for p in placed) + EPS:
            return
        for it in self.types(remaining, placed[-1].item if placed else None):
            rest = list(remaining)
            rest.remove(it)
            for pl in self.cands(it, placed):
                self.rec(placed + [pl], rest)
                if self.out():
                    return


def solve_box(items: list[Item], box: Box, pcfg_base: PackingConfig, rules: dict, allow_tipping: bool,
              time_s: float = 5.0, max_nodes: int = 20000, branch: int = 8) -> BoxResult:
    """상자 하나: 하한 → EMS 첫 답 → 분기 한정 (세우기 off → on)."""
    from dataclasses import replace

    from .bounds import reject_reasons
    from .common import with_tipping
    t0 = time.monotonic()
    tips = [False, True] if allow_tipping else [False]
    pc_max = replace(pcfg_base, allow_tipping=allow_tipping)
    why = reject_reasons(with_tipping(items, allow_tipping), box, pc_max, rules)
    if why:
        return BoxResult(box.box_id, "no_fit", [], "bound", why, seconds=time.monotonic() - t0)
    nodes = checks = 0
    any_trunc = False
    for tip in tips:
        pc = replace(pcfg_base, allow_tipping=tip)
        its = with_tipping(items, tip)
        sol = ems_first(its, box, pc, rules)
        if sol is not None:
            return BoxResult(box.box_id, "fit", sol, "ems", nodes=nodes, checks=checks,
                             seconds=time.monotonic() - t0, tipping=tip)
        left = t0 + time_s - time.monotonic()
        share = left if tip == tips[-1] else left / 2           # 세우기 off 에 절반, 나머지는 on
        b = BnB(box, pc, rules, max_nodes, time.monotonic() + share, branch)
        b.rec([], its)
        nodes, checks = nodes + b.nodes, checks + b.checks
        any_trunc = any_trunc or b.truncated
        if b.solutions:
            return BoxResult(box.box_id, "fit", b.solutions[0], "bnb", nodes=nodes, checks=checks,
                             seconds=time.monotonic() - t0, tipping=tip)
    st, m = ("unknown", "budget") if any_trunc else ("no_fit", "bnb-exhausted")
    return BoxResult(box.box_id, st, [], m, nodes=nodes, checks=checks, seconds=time.monotonic() - t0)

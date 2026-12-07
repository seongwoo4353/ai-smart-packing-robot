"""결정론 계산부: 물건 → Item, 상자 하나에 배치 시도, 남은 물건 부분 재계획, 배치 검사.

LLM 은 이 함수들을 tool 로 불러 '어떤 상자에 · 어떤 순서 · 어떤 방식으로' 넣을지 고른다.
실제로 들어가는지(겹침 · 지지율 · 그리퍼 공간 · 높이)는 언제나 여기서 계산하므로 LLM 이 틀려도 걸러진다.
배치 알고리즘은 cobot2 ws/src/packing_planner 의 bin_packing.py · ems_packing.py 를 복사해 씀 (core/).
"""
from __future__ import annotations

from dataclasses import replace
from itertools import permutations

from core.bin_packing import (Box, GripperSpec, Item, PackingConfig, Placement, candidate_positions,
                               check_placement, orientations, supporters)
from core.ems_packing import FITS, EmsResult, ems_pack, ems_pack_best

from .data_store import TEMP_TO_CORE, BoxInfo, DataStore
from .rules import check_rules, floor_fill

UP_AXIS = {"length": 0, "width": 1, "depth": 2}   # 물성 크기 리스트 [가로, 세로, 깊이] 중 위를 향한 변


def make_items(detections: list[dict], store: DataStore, allow_tipping: bool) -> list[Item]:
    """인식 결과(product_id, up_axis) + 물성 딕셔너리 → 작업대에 놓인 자세 기준 Item.

    Item.dims_mm = (수평 긴 변, 수평 짧은 변, 위 방향 높이). 물성 크기는 DB 값을 쓰고 카메라로 재지 않는다 (결정사항).
    """
    items: list[Item] = []
    counter: dict[str, int] = {}
    for det in detections:
        pid = det["product_id"]
        prop = store.ontology.get(pid)
        if prop is None:
            raise KeyError(f"물성 딕셔너리에 없는 키: {pid}")
        size = [float(v) for v in prop["size"]]
        up = UP_AXIS[det.get("up_axis", "depth")]
        rest = sorted((size[i] for i in range(3) if i != up), reverse=True)
        counter[pid] = counter.get(pid, 0) + 1
        items.append(Item(
            instance_id=f"{pid}#{counter[pid]}", product_id=pid,
            dims_mm=(rest[0], rest[1], size[up]),
            weight_g=float(prop.get("weight_g", 0.0)),
            temperature=TEMP_TO_CORE.get(prop.get("temperature", "warm"), "room"),
            # 원통 · 육각기둥은 눕히면 굴러가므로 밀어서 세우기 · 눕히기 대상에서 뺀다 (계획 파트 tip_eligible 과 같은 기준)
            allow_tipping=allow_tipping and prop.get("shape", "box") == "box",
            shape=prop.get("shape", "box"), grip_width_mm=float(prop.get("grip_width_mm", 0.0)),
            is_valuable=bool(prop.get("valuable", False))))
    return items


def core_box(b: BoxInfo) -> Box:
    x, y, z = b.inner
    return Box(b.box_id, (max(x, y), min(x, y), z))


def quick_reject(items: list[Item], b: BoxInfo, cfg: PackingConfig) -> list[str]:
    """계산 없이 바로 알 수 있는 탈락 이유 (부피 · 한 물건이 어떤 방향으로도 안 들어감)."""
    box = core_box(b)
    W, D, H = box.inner_mm
    reasons = []
    vol = sum(it.volume for it in items)
    if vol > box.volume:
        reasons.append(f"물건 부피 합 {vol/1e6:.2f}L > 상자 {box.volume/1e6:.2f}L")
    usable = (W - 2 * cfg.tolerance_mm, D - 2 * cfg.tolerance_mm, H - cfg.height_margin_mm)
    for it in items:
        dims = it.dims_mm
        perms = permutations(range(3)) if it.allow_tipping else [(0, 1, 2), (1, 0, 2)]
        if not any(all(dims[p[i]] <= usable[i] for i in range(3)) for p in perms):
            reasons.append(f"{it.instance_id} {tuple(int(v) for v in dims)} 이 어떤 방향으로도 안 들어감")
    return reasons


def placement_dict(step: int, p: Placement) -> dict:
    return {
        "step": step,
        "instance_id": p.item.instance_id,
        "product_id": p.item.product_id,
        "pos_mm": [round(v, 1) for v in p.pos_mm],            # 상자 내부 바닥 모서리 기준 물건 최소 꼭짓점
        "size_mm": [round(v, 1) for v in p.size_mm],          # 상자 x · y · z 방향 크기
        "center_mm": [round(p.pos_mm[i] + p.size_mm[i] / 2, 1) for i in range(3)],
        "yaw_in_box_deg": p.yaw_in_box_deg,
        "tipped": p.tipped,                                   # True 면 멈춤턱으로 밀어서 세우기 · 눕히기 필요
        "grip_width_mm": round(p.grip_width_mm, 1),
        "layer_z_mm": round(p.pos_mm[2], 1),
    }


class PackingEngine:
    def __init__(self, store: DataStore, cfg: dict):
        self.store = store
        pk = cfg.get("packing", {})
        self.allow_tipping = bool(pk.get("allow_tipping", True))
        self.pcfg = PackingConfig(tolerance_mm=float(pk.get("tolerance_mm", 6.0)),
                                  height_margin_mm=float(pk.get("height_margin_mm", 6.0)))
        self.grip = GripperSpec()
        self.rules: dict = dict(cfg.get("rules", {}))
        self.prefs: dict = dict(cfg.get("preferences", {}))
        self._enum_cache: dict = {}

    def floor_fill(self, placements, box_id: str) -> float:
        return floor_fill(list(placements), core_box(self.store.box(box_id)).inner_mm)

    def violations(self, placements) -> list[str]:
        return check_rules(list(placements), self.rules)

    # ------------------------------------------------------------------ 배치 시도
    def try_pack(self, items: list[Item], box_id: str, order: list[str] | None = None,
                 group_same_kind: bool = False, allow_tipping: bool | None = None,
                 fixed: tuple[Placement, ...] = ()) -> tuple[EmsResult | None, dict]:
        """상자 하나에 배치. order 를 주면 그 투입 순서 그대로(배치 기준 3가지 중 최선), 없으면 정렬 9가지 중 최선.
        보통 자세 먼저, 실패하면(허용 시) 밀어서 세우기 · 눕히기 포함으로 다시."""
        b = self.store.box(box_id)
        if b is None:
            return None, {"ok": False, "box_id": box_id, "error": f"모르는 상자 {box_id}",
                          "known": [x.box_id for x in self.store.boxes]}
        tip_ok = self.allow_tipping if allow_tipping is None else bool(allow_tipping)
        if order:
            by_id = {it.instance_id: it for it in items}
            missing = [i for i in order if i not in by_id]
            if missing:
                return None, {"ok": False, "box_id": box_id, "error": f"order 에 모르는 instance_id {missing}",
                              "known": list(by_id)}
            rest = [it for it in items if it.instance_id not in order]
            seq = [by_id[i] for i in order] + rest
        else:
            seq = list(items)

        pre = quick_reject([replace(it, allow_tipping=tip_ok and it.shape == "box") for it in seq], b, self.pcfg)
        if pre and not fixed:
            return None, {"ok": False, "box_id": box_id, "complete": False, "reject_reasons": pre}

        best: EmsResult | None = None
        used_tipping = False
        for tip in ([False, True] if tip_ok else [False]):
            pcfg = replace(self.pcfg, allow_tipping=tip)
            its = [replace(it, allow_tipping=tip and it.shape == "box") for it in seq]
            box = core_box(b)
            if order:
                cands = [ems_pack(its, box, self.grip, pcfg, "given", fit, fixed) for fit in FITS]
                r = max(cands, key=lambda r: (r.complete, len(r.placements), -r.height_used))
            else:
                r = ems_pack_best(its, box, self.grip, pcfg, group_same_kind, fixed)
            if best is None or (r.complete and not best.complete) or len(r.placements) > len(best.placements):
                best, used_tipping = r, tip
            if r.complete:
                break
        if fixed and not best.complete:
            # EMS 는 빈 공간의 낮은 모서리만 후보로 써서, 실제 자리가 어긋난 물건 '위 · 옆' 자리를 놓친다
            # → 놓인 물건 모서리 기준 후보(candidate_positions)로 깊이 우선 탐색 (남은 물건이 적을 때만)
            sol, tip = self._dfs_with_fixed(seq, core_box(b), list(fixed), tip_ok)
            if sol is not None:
                placed = list(fixed) + sol
                vol = sum(p.item.volume for p in placed)
                best = EmsResult(core_box(b), placed, [], [], vol / core_box(b).volume, "dfs_fixed",
                                 ["EMS 실패 → 놓인 물건 모서리 기준 탐색으로 찾음"])
                used_tipping = tip
        # 포장 조건: 다 들어갔어도 조건을 어기면, 후보 전체에서 조건을 지키는 계획을 찾는다 (order 를 준 경우는 그대로 보고만)
        # EMS 가 다 못 넣었거나 조건을 어기면 → 깊이 우선 탐색(조건 지킴)으로 다시 찾는다 (order 를 준 경우는 그대로 보고만)
        if best is not None and not fixed and (not best.complete or self.violations(best.placements)):
            why = "포장 조건 위반" if best.complete else "EMS 로 다 못 넣음"
            if order:
                why = f"주신 순서로는 {why} (순서를 지키지 않는 대안)"
            ok = self.enumerate_plans(items, box_id, allow_tipping=tip_ok, rules_only=True)
            if ok:
                best, used_tipping = min(ok, key=lambda x: (sum(p.tipped for p in x[0].placements),
                                                            -round(self.floor_fill(x[0].placements, box_id), 2),
                                                            x[0].height_used))
                best.log.insert(0, f"기본 배치 {why} → 조건을 지키는 탐색으로 찾음")
        return best, self.summarize(best, b, used_tipping, n_fixed=len(fixed))

    def enumerate_plans(self, items: list[Item], box_id: str, max_perms: int = 120,
                        allow_tipping: bool | None = None, fixed: tuple[Placement, ...] = (),
                        rules_only: bool = False) -> list[tuple[EmsResult, bool]]:
        """같은 상자에 '다 들어가는' 계획 후보를 모두 모은다 (움직임 최소 계획 고르기용).
        후보 = 세우기 off/on × [정렬 3가지 × 배치 기준 3가지 + 투입 순서 순열(최대 max_perms) × 배치 기준 3가지].
        놓는 순서까지 같은 계획은 하나로 친다 (순서가 다르면 움직임이 다르므로 다른 후보)."""
        from core.ems_packing import size_order
        b = self.store.box(box_id)
        if b is None:
            return []
        # 같은 입력이면 저장해 둔 결과 (상자 시도 · 움직임 최적화 · 비교 계획이 같은 탐색을 여러 번 부름)
        ckey = (box_id, max_perms, allow_tipping, rules_only,
                tuple((it.instance_id, it.dims_mm, it.weight_g, it.temperature, it.is_valuable, it.shape) for it in items),
                tuple((p.item.instance_id, p.pos_mm, p.size_mm) for p in fixed),
                tuple(sorted((k, str(v)) for k, v in self.rules.items())))
        if ckey in self._enum_cache:
            return list(self._enum_cache[ckey])
        res = self._enumerate_plans(items, box_id, max_perms, allow_tipping, fixed, rules_only)
        self._enum_cache[ckey] = res
        return list(res)

    def _enumerate_plans(self, items, box_id, max_perms, allow_tipping, fixed, rules_only):
        from core.ems_packing import size_order
        b = self.store.box(box_id)
        box = core_box(b)
        tip_ok = self.allow_tipping if allow_tipping is None else bool(allow_tipping)
        out: dict[tuple, tuple[EmsResult, bool]] = {}
        for tip in ([False, True] if tip_ok else [False]):
            pcfg = replace(self.pcfg, allow_tipping=tip)
            its = [replace(it, allow_tipping=tip and it.shape == "box") for it in items]
            seqs = [size_order(its, pcfg, by) for by in ("volume", "footprint", "height")]
            for k, perm in enumerate(permutations(its)):
                if k >= max_perms:
                    break
                seqs.append(list(perm))
            for seq in seqs:
                for fit in FITS:
                    r = ems_pack(seq, box, self.grip, pcfg, "enum", fit, fixed)
                    if not r.complete or (rules_only and self.violations(r.placements)):
                        continue
                    key = tuple((p.item.instance_id, round(p.pos_mm[0]), round(p.pos_mm[1]), round(p.pos_mm[2]),
                                 p.axes) for p in r.placements)
                    out.setdefault(key, (r, tip))
        if rules_only:   # 조건이 없어도 EMS 가 못 찾는 배치(윗면 · 모서리 자리)를 깊이 우선 탐색으로 보충
            n_nodes = 6000 if len(items) <= 12 else 1500      # 물건이 많으면 자리 하나 확인이 비싸서 한도를 줄임
            found = self.rule_search(items, box_id, fixed=fixed, allow_tipping=tip_ok, max_nodes=n_nodes)
            # 2단계: 기본 한도로 못 찾았지만 '조건 없이는 들어가는' 경우에만 한도를 크게 늘려 다시 (안 되는 상자에 오래 안 쓰게)
            if (not found and not out and len(items) <= 12 and any(self.rules.values())
                    and self._physically_fits(items, box_id, fixed, tip_ok)):
                found = self.rule_search(items, box_id, fixed=fixed, allow_tipping=tip_ok, max_solutions=3,
                                         max_nodes=int(self.prefs.get("deep_search_nodes", 300000)), branch=25,
                                         time_s=float(self.prefs.get("deep_search_time_s", 90.0)))
            for r, tip in found:
                key = tuple((p.item.instance_id, round(p.pos_mm[0]), round(p.pos_mm[1]), round(p.pos_mm[2]), p.axes)
                            for p in r.placements)
                out.setdefault(key, (r, tip))
        return list(out.values())

    def _physically_fits(self, items, box_id, fixed, tip_ok) -> bool:
        saved, self.rules = self.rules, {}
        try:
            return bool(self.rule_search(items, box_id, fixed=fixed, allow_tipping=tip_ok, max_solutions=1))
        finally:
            self.rules = saved

    def _dfs_with_fixed(self, items: list[Item], box: Box, fixed: list[Placement], tip_ok: bool,
                        max_items: int = 5) -> tuple[list[Placement] | None, bool]:
        if len(items) > max_items:
            return None, False
        for tip in ([False, True] if tip_ok else [False]):
            pcfg = replace(self.pcfg, allow_tipping=tip)
            its = [replace(it, allow_tipping=tip and it.shape == "box") for it in items]
            for perm in permutations(its):
                sol = self._dfs(list(perm), box, list(fixed), pcfg)
                if sol is not None:
                    return sol[len(fixed):], tip
        return None, False

    def _cands(self, it: Item, box: Box, placed: list[Placement], pcfg: PackingConfig) -> list[Placement]:
        """물건 하나를 놓을 수 있는 자리 후보 (벽 · 놓인 물건 모서리 · 놓인 물건 윗면 기준)."""
        grip, cands = self.grip, []
        for axes in orientations(it, pcfg):
            size = tuple(float(it.dims_mm[a]) for a in axes)
            for g in (0, 1, 2):
                gb = axes.index(g)
                if gb == 2:
                    continue
                width = it.grip_width(g)
                if width < grip.min_grip_mm or width + grip.open_margin_mm > grip.max_open_mm:
                    continue
                for pos in candidate_positions(box, placed, size, pcfg, grip):
                    free = check_placement(pos, size, gb, box, placed, grip, pcfg, it)
                    if free is not None:
                        cands.append(Placement(it, pos, size, axes, g, gb, width, free))
        cands.sort(key=lambda p: (p.pos_mm[2], p.pos_mm[1] + p.pos_mm[0], -p.clearance_mm))
        return cands

    def _dfs(self, order: list[Item], box: Box, placed: list[Placement], pcfg: PackingConfig):
        if not order:
            return list(placed)
        for pl in self._cands(order[0], box, placed, pcfg)[:6]:
            r = self._dfs(order[1:], box, placed + [pl], pcfg)
            if r is not None:
                return r
        return None

    def rule_search(self, items: list[Item], box_id: str, fixed: tuple[Placement, ...] = (),
                    allow_tipping: bool | None = None, max_solutions: int = 40, max_nodes: int = 6000,
                    branch: int = 10, time_s: float = 30.0) -> list[tuple[EmsResult, bool]]:
        """포장 조건을 지키는 배치를 직접 찾는 깊이 우선 탐색.
        EMS 는 늘 낮은 자리부터 채워서 '가벼운 물건을 무거운 물건 위에 · 다른 온도 물건은 옆 구역에' 같은 배치를 못 만든다.
        여기서는 놓인 물건 윗면 · 모서리까지 후보로 쓰고, 조건을 어기는 순간 가지를 자른다
        (조건 위반은 물건을 더 놓아도 사라지지 않으므로 잘라도 해를 놓치지 않는다).
        탐색 한도는 '확인한 자리 수'(max_nodes)로 정해 같은 입력이면 항상 같은 결과. time_s 는 안전장치(보통 안 걸림)."""
        import time as _t
        b = self.store.box(box_id)
        if b is None:
            return []
        box = core_box(b)
        tip_ok = self.allow_tipping if allow_tipping is None else bool(allow_tipping)
        deadline = _t.monotonic() + time_s
        found: dict[tuple, tuple[EmsResult, bool]] = {}
        nodes = [0]
        group_key = None
        if self.rules.get("same_attributes") or self.rules.get("same_temperature"):
            from .rules import attr_key
            bands = tuple(self.rules.get("weight_bands_g", (100.0, 250.0)))
            if self.rules.get("same_attributes"):
                group_key = lambda it: attr_key(Placement(it, (0, 0, 0), it.dims_mm, (0, 1, 2), 1, 1, 0, 0), bands)
            else:
                group_key = lambda it: it.temperature
            if len({group_key(it) for it in items}) < 2:
                group_key = None      # 모두 같은 묶음이면 모으기 정렬이 오히려 빈틈을 만듦 → 기본(낮은 · 구석 자리) 순서

        def out_of_budget() -> bool:
            return len(found) >= max_solutions or nodes[0] >= max_nodes or _t.monotonic() > deadline

        def rec(order, placed, pcfg, tip):
            nodes[0] += 1
            if out_of_budget():
                return
            if not order:
                key = tuple((p.item.instance_id, round(p.pos_mm[0]), round(p.pos_mm[1]), round(p.pos_mm[2]), p.axes)
                            for p in placed)
                vol = sum(p.item.volume for p in placed)
                found.setdefault(key, (EmsResult(box, list(placed), [], [], vol / box.volume, "rule_search",
                                                 ["포장 조건 탐색으로 찾음"]), tip))
                return
            cands = self._cands(order[0], box, placed, pcfg)
            if group_key is not None:
                # 같은 속성 · 온도 물건 옆(가까운 자리)을 먼저 시도 → 모으기 조건을 빨리 만족
                g = group_key(order[0])
                mates = [p for p in placed if group_key(p.item) == g]
                if mates:
                    cx = sum(p.pos_mm[0] + p.size_mm[0] / 2 for p in mates) / len(mates)
                    cy = sum(p.pos_mm[1] + p.size_mm[1] / 2 for p in mates) / len(mates)
                    cands.sort(key=lambda p: (round(p.pos_mm[2]), abs(p.pos_mm[0] + p.size_mm[0] / 2 - cx)
                                              + abs(p.pos_mm[1] + p.size_mm[1] / 2 - cy)))
            for pl in cands[:branch]:
                if self.violations(placed + [pl]):
                    continue
                rec(order[1:], placed + [pl], pcfg, tip)

        for tip in ([False, True] if tip_ok else [False]):
            pcfg = replace(self.pcfg, allow_tipping=tip)
            its = [replace(it, allow_tipping=tip and it.shape == "box") for it in items]
            # 조건에 맞는 순서부터: 차가운 것 → 무거운 것 → … → 귀중품 마지막
            its.sort(key=lambda it: (it.is_valuable, not it.is_cold, -it.weight_g, -it.volume))
            nodes[0] = 0          # 세우기 off / on 각각 같은 한도
            seen_seq: set[tuple] = set()
            for perm in permutations(its):
                if out_of_budget():
                    break
                sig = tuple(it.product_id for it in perm)   # 같은 상품끼리 순서만 바뀐 것은 같은 경우
                if sig in seen_seq:
                    continue
                seen_seq.add(sig)
                rec(list(perm), list(fixed), pcfg, tip)
            if found and not tip:
                break          # 세우기 없이 찾았으면 세우기 쪽은 안 봄
        return list(found.values())

    def summarize(self, r: EmsResult, b: BoxInfo, used_tipping: bool, n_fixed: int = 0) -> dict:
        new = r.placements[n_fixed:]
        viol = self.violations(r.placements)
        return {
            "ok": True,
            "box_id": b.box_id, "box_name": b.name, "box_inner_mm": list(b.inner),
            "complete": r.complete and not viol,          # 다 들어가고 포장 조건도 지킴
            "physically_complete": r.complete,
            "rule_violations": viol,
            "rules": [k for k, v in self.rules.items() if v is True],
            "placed": len(new), "unplaced": [it.instance_id for it in r.unplaced],
            "utilization": round(r.utilization, 3),
            "height_used_mm": round(r.height_used, 1),
            "floor_fill": round(floor_fill(r.placements, core_box(b).inner_mm), 3),   # 선호: 아래 부분 꽉 참
            "used_tipping": used_tipping,
            "tipped_items": [p.item.instance_id for p in new if p.tipped],
            "sequence": r.order_name,
            "placements": [placement_dict(n_fixed + i + 1, p) for i, p in enumerate(new)],
            "log": r.log[:6],
        }

    # ------------------------------------------------------------------ 마지막 단계: 이동 경로 (놓는 순서)
    def can_place(self, p: Placement, box_id: str, placed: list[Placement]) -> Placement | None:
        """자리 p 를 지금 놓인 물건(placed) 상태에서 놓을 수 있는가 (받침 · 손가락 공간 · 측정 여유 · 온도 층).
        놓을 수 있으면 손가락 여유를 새로 계산한 Placement, 아니면 None."""
        box = core_box(self.store.box(box_id))
        pcfg = replace(self.pcfg, allow_tipping=True)
        free = check_placement(p.pos_mm, p.size_mm, p.grip_axis_box, box, placed, self.grip, pcfg, p.item)
        return None if free is None else replace(p, clearance_mm=free)

    def route_order(self, todo: list[Placement], box_id: str, fixed: list[Placement], seg,
                    start: list[float], home: list[float]) -> tuple[list[Placement], float] | None:
        """배치(자리)는 그대로 두고 놓는 순서만 바꿔 로봇 이동 거리가 가장 짧은 순서 (부분집합 동적계획법, 정확해).
        seg(p) = (집으러 갈 첫 점, 놓고 올라온 끝 점, 물건 하나 안에서의 이동 mm).
        순서 조건: 그 순간 놓을 수 있어야 함(can_place) + 귀중품 위로 규칙이면 귀중품은 일반 물건 뒤."""
        import math
        n = len(todo)
        if n == 0:
            return [], 0.0
        pts = [seg(p) for p in todo]
        if n > 12:   # 정확해(2^n)는 너무 큼 → 가장 가까운 '지금 놓을 수 있는' 물건부터 (원래 순서보다 나쁘면 원래 순서)
            return self._route_greedy(todo, box_id, fixed, pts, start, home)
        val_last = bool(self.rules.get("valuable_top"))
        normal_mask = sum(1 << j for j, p in enumerate(todo) if not p.item.is_valuable)
        feas: dict[tuple[int, int], Placement | None] = {}

        def ok(mask: int, j: int):
            k = (mask, j)
            if k not in feas:
                if val_last and todo[j].item.is_valuable and (mask & normal_mask) != normal_mask:
                    feas[k] = None
                else:
                    placed = list(fixed) + [todo[i] for i in range(n) if mask >> i & 1]
                    feas[k] = self.can_place(todo[j], box_id, placed)
            return feas[k]

        INF = float("inf")
        dp: dict[tuple[int, int], tuple[float, int]] = {}
        for j in range(n):
            if ok(0, j) is not None:
                dp[(1 << j, j)] = (math.dist(start, pts[j][0]) + pts[j][2], -1)
        for mask in range(1, 1 << n):
            for j in range(n):
                cur = dp.get((mask, j))
                if cur is None:
                    continue
                for k in range(n):
                    if mask >> k & 1 or ok(mask, k) is None:
                        continue
                    c = cur[0] + math.dist(pts[j][1], pts[k][0]) + pts[k][2]
                    key = (mask | 1 << k, k)
                    if c < dp.get(key, (INF, 0))[0] - 1e-9:
                        dp[key] = (c, j)
        full = (1 << n) - 1
        ends = [(dp[(full, j)][0] + math.dist(pts[j][1], home), j) for j in range(n) if (full, j) in dp]
        if not ends:
            return None
        best, j = min(ends)
        seq, mask = [], full
        while j != -1:
            seq.append(j)
            prev = dp[(mask, j)][1]
            mask &= ~(1 << j)
            j = prev
        seq.reverse()
        out, placed = [], list(fixed)
        for j in seq:
            q = self.can_place(todo[j], box_id, placed)
            out.append(q)
            placed.append(q)
        return out, best

    def _route_greedy(self, todo, box_id, fixed, pts, start, home):
        import math

        def total(idx):
            c, cur = 0.0, start
            for j in idx:
                c += math.dist(cur, pts[j][0]) + pts[j][2]
                cur = pts[j][1]
            return c + math.dist(cur, home)
        val_last = bool(self.rules.get("valuable_top"))
        left, seq, placed, cur = list(range(len(todo))), [], list(fixed), start
        while left:
            normals_left = any(not todo[j].item.is_valuable for j in left)
            ok = [j for j in left if not (val_last and todo[j].item.is_valuable and normals_left)
                  and self.can_place(todo[j], box_id, placed) is not None]
            if not ok:
                seq = None
                break
            j = min(ok, key=lambda j: (math.dist(cur, pts[j][0]), j))
            seq.append(j)
            placed.append(todo[j])
            cur = pts[j][1]
            left.remove(j)
        orig = list(range(len(todo)))
        if seq is None or total(seq) > total(orig):
            seq = orig
        out, placed = [], list(fixed)
        for j in seq:
            q = self.can_place(todo[j], box_id, placed) or todo[j]
            out.append(q)
            placed.append(q)
        return out, total(seq)

    # ------------------------------------------------------------------ 가장 큰 상자에도 다 안 들어갈 때: 최대한 넣기
    def _ems_variants(self, items: list[Item], box: Box):
        """여러 투입 순서(크기 정렬 3가지 + 조건 순서) × 배치 기준 3가지 × 세우기 off/on 의 EMS 결과 (부분 배치 포함)."""
        from core.ems_packing import size_order
        for tip in ([False, True] if self.allow_tipping else [False]):
            pcfg = replace(self.pcfg, allow_tipping=tip)
            its = [replace(it, allow_tipping=tip and it.shape == "box") for it in items]
            seqs = [size_order(its, pcfg, by) for by in ("volume", "footprint", "height")]
            seqs.append(sorted(its, key=lambda it: (it.is_valuable, not it.is_cold, -it.weight_g, -it.volume)))
            for seq in seqs:
                for fit in FITS:
                    yield ems_pack(seq, box, self.grip, pcfg, "enum", fit, ()), tip

    def _quick_fit(self, items: list[Item], box_id: str, nodes: int):
        """부분집합 하나가 조건을 지키며 다 들어가는지 빠르게 (EMS 여러 순서 → 물건이 적을 때만 작은 한도 조건 탐색)."""
        b = self.store.box(box_id)
        box = core_box(b)
        if quick_reject([replace(it, allow_tipping=self.allow_tipping and it.shape == "box") for it in items], b, self.pcfg):
            return None
        for r, tip in self._ems_variants(items, box):
            if r.complete and not self.violations(r.placements):
                return r, tip
        found = self.rule_search(items, box_id, max_solutions=1, max_nodes=nodes, time_s=20.0)
        return found[0] if found else None

    def max_subset(self, items: list[Item], box_id: str, max_checks: int = 60, nodes: int = 800):
        """상자 box_id 에 조건을 지키며 넣을 수 있는 '부피가 가장 큰' 물건 묶음 (같으면 개수 많은 쪽).
        1) 전체 물건을 여러 순서로 EMS → 들어간 만큼(조건 지킴)을 시작 답으로
        2) 그보다 부피가 큰 묶음만 차례로 검사 (같은 상품끼리는 바꿔도 같으므로 상품별 개수 조합으로 셈, 검사 횟수 한도 → 결과 늘 같음)
        반환: (EmsResult, used_tipping, 남는 물건 목록, 검사 수) 또는 None."""
        from collections import defaultdict
        from itertools import product
        box = core_box(self.store.box(box_id))
        best = None
        for r, tip in self._ems_variants(items, box):
            if not r.placements or self.violations(r.placements):
                continue
            key = (sum(p.item.volume for p in r.placements), len(r.placements))
            if best is None or key > best[0]:
                best = (key, r, tip)
        groups: dict[str, list[Item]] = defaultdict(list)
        for it in items:
            groups[it.product_id].append(it)
        keys = sorted(groups)
        combos = []
        for counts in product(*[range(len(groups[k]) + 1) for k in keys]):
            sub = [it for k, c in zip(keys, counts) for it in groups[k][:c]]
            vol = sum(it.volume for it in sub)
            if sub and len(sub) < len(items) and vol <= box.volume and (best is None or (vol, len(sub)) > best[0]):
                combos.append((vol, len(sub), counts, sub))
        combos.sort(key=lambda x: (-x[0], -x[1], x[2]))
        checks = 0
        for vol, n, _, sub in combos[:max_checks]:
            checks += 1
            hit = self._quick_fit(sub, box_id, nodes)
            if hit is not None:
                best = ((vol, n), hit[0], hit[1])
                break
        if best is None:
            return None
        _, r, tip = best
        ids = {p.item.instance_id for p in r.placements}
        r = EmsResult(box, list(r.placements), [it for it in items if it.instance_id not in ids], [],
                      r.utilization, r.order_name, list(r.log))
        return r, tip, [it for it in items if it.instance_id not in ids], checks

    # ------------------------------------------------------------------ 정답 기준 (평가용 · LLM 에게 주지 않음)
    def ground_truth_min_box(self, items: list[Item], exhaustive_orders: int = 120) -> str | None:
        """작은 상자부터 9가지 정렬 + (물건 ≤5개면) 모든 투입 순서까지 시도해 처음 다 들어가는 상자."""
        for b in self.store.boxes:
            if self.enumerate_plans(items, b.box_id, max_perms=exhaustive_orders, rules_only=True):
                return b.box_id
        return None

    # ------------------------------------------------------------------ 폐루프 검사
    @staticmethod
    def overlap(a: Placement, b: Placement, gap: float = 0.0) -> bool:
        """두 자리가 3D 로 겹치는가 (수평은 gap 만큼 띄워야 안 겹친 것으로 봄)."""
        for i in range(3):
            ov = min(a.pos_mm[i] + a.size_mm[i], b.pos_mm[i] + b.size_mm[i]) - max(a.pos_mm[i], b.pos_mm[i])
            if ov <= (-gap if i < 2 else 0.0) + 1e-6:   # 수평: 간격 gap 보다 멀면 안 겹침 / 수직: 맞닿기까지 허용
                return False
        return True

    def check_actual(self, p: Placement, box_id: str, others: list[Placement], min_support: float = 0.5) -> str:
        """실제로 놓인 자리 p 가 상자 안 · 겹침 없음 · 지지율 등을 만족하는지. 빈 문자열이면 통과."""
        box = core_box(self.store.box(box_id))
        W, D, H = box.inner_mm
        lo, hi = p.pos_mm, [p.pos_mm[i] + p.size_mm[i] for i in range(3)]
        slack = 1.0   # 손을 놓은 뒤의 물리 조건만 본다 (그리퍼 공간 · 측정 여유는 계획 단계 몫)
        if lo[0] < -slack or lo[1] < -slack or hi[0] > W + slack or hi[1] > D + slack:
            return f"상자 밖으로 나감 (x {lo[0]:.0f}~{hi[0]:.0f} / {W:.0f}, y {lo[1]:.0f}~{hi[1]:.0f} / {D:.0f})"
        if hi[2] > H + slack:
            return f"상자 높이 초과 ({hi[2]:.0f} > {H:.0f}mm)"
        for o in others:
            ov = [min(hi[i], o.pos_mm[i] + o.size_mm[i]) - max(lo[i], o.pos_mm[i]) for i in range(3)]
            if all(v > slack for v in ov):
                return f"{o.item.instance_id} 와 겹침 ({ov[0]:.0f}×{ov[1]:.0f}×{ov[2]:.0f}mm)"
        if lo[2] > 0.5:
            sup = sum(a for _, a in supporters(p.pos_mm, p.size_mm, others))
            ratio = sup / (p.size_mm[0] * p.size_mm[1])
            if ratio < min_support:
                return f"아래 받침 부족 (지지율 {ratio:.0%})"
        return ""

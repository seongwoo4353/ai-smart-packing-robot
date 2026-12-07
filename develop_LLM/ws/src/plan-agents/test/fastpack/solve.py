"""③ 전체: 저장된 답 → 상자 종류 병렬 (한도) → 가장 작은 '들어감' 상자 → 선후 DAG (§10.2 ④ ⑤, §12.1).

목적 (lex-min, §9): ① 상자 수 ② 상자 부피 합. 시간 항은 없다 (시간은 제어가 줄임, 설계 8).
그래서 plan-agents 의 순서 DP (효과 평균 0.6 %) 는 쓰지 않고, 반드시 지켜야 하는 순서만 DAG 로 넘긴다.

상자 판정
  fit      : 조건을 지키는 배치를 찾음 (verify 통과)
  no_fit   : 하한으로 안 됨이 확실 / 또는 후보 자리를 끝까지 다 봄
  unknown  : 한도(시간 · 노드) 안에 못 정함 → 더 큰 상자 답을 쓰고 '모름' 으로 기록
"""
from __future__ import annotations

import multiprocessing as mp
import time
from collections import defaultdict
from itertools import product

from core.bin_packing import Item, Placement

from .cache import FileCache, cache_key, dump_boxes, load_boxes
from .common import BoxSpec, pcfg_from
from .search import BoxResult, solve_box, verify


def _job(args):
    items, spec, cfg, rules, tip, time_s, max_nodes = args
    t0 = time.monotonic()
    r = solve_box(items, spec.core, pcfg_from(cfg, False), rules, tip, time_s=time_s, max_nodes=max_nodes)
    r.seconds = time.monotonic() - t0
    return r


def _one_box(items, boxes, cfg, rules, tip, time_s, max_nodes, parallel) -> tuple[BoxResult | None, list[BoxResult]]:
    """작은 상자부터: 처음 'fit' 인 상자. 병렬이면 모든 상자를 동시에 돌리고, 답이 정해지면 나머지를 끊는다."""
    args = [(items, b, cfg, rules, tip, time_s, max_nodes) for b in boxes]
    done: list[BoxResult] = []
    if not parallel or len(boxes) == 1:
        for a in args:
            r = _job(a)
            done.append(r)
            if r.status == "fit":
                return r, done
        return None, done
    ctx = mp.get_context("fork")
    pool = ctx.Pool(processes=min(len(boxes), mp.cpu_count()))
    try:
        futs = [pool.apply_async(_job, (a,)) for a in args]
        for f in futs:                       # 작은 상자 순서로 기다림 (뒤 상자는 이미 같이 돌고 있음)
            r = f.get(timeout=time_s * 3 + 30)
            done.append(r)
            if r.status == "fit":
                return r, done
        return None, done
    finally:
        pool.terminate()


def _pack_most(items, big: BoxSpec, cfg, rules, tip, time_s, max_nodes, max_checks=40):
    """가장 큰 상자에도 다 안 들어갈 때: 부피가 가장 큰 묶음 (같으면 개수 많은 쪽). 상품별 개수 조합으로 셈."""
    groups: dict[str, list[Item]] = defaultdict(list)
    for it in items:
        groups[it.product_id].append(it)
    keys = sorted(groups)
    combos = []
    for counts in product(*[range(len(groups[k]) + 1) for k in keys]):
        sub = [it for k, c in zip(keys, counts) for it in groups[k][:c]]
        if sub and len(sub) < len(items) and sum(it.volume for it in sub) <= big.volume:
            combos.append((sum(it.volume for it in sub), len(sub), counts, sub))
    combos.sort(key=lambda x: (-x[0], -x[1], x[2]))
    per = max(0.5, time_s / 4)
    for _, _, _, sub in combos[:max_checks]:
        r = _job((sub, big, cfg, rules, tip, per, max_nodes // 4))
        if r.status == "fit":
            return r, sub
    return None, []


def precedence(pls: list[Placement], rules: dict) -> list[tuple[str, str]]:
    """반드시 지켜야 하는 순서만 (§12.1): 아래 물건 → 위 물건 (지지 · 위에서 내림), 일반 물건 → 귀중품."""
    edges = []
    for a in pls:
        for b in pls:
            if a is b:
                continue
            ox = min(a.hi(0), b.hi(0)) - max(a.pos_mm[0], b.pos_mm[0])
            oy = min(a.hi(1), b.hi(1)) - max(a.pos_mm[1], b.pos_mm[1])
            if ox > 1.0 and oy > 1.0 and b.pos_mm[2] >= a.top - 1.0:
                edges.append((a.item.instance_id, b.item.instance_id))
            elif rules.get("valuable_top") and b.item.is_valuable and not a.item.is_valuable:
                edges.append((a.item.instance_id, b.item.instance_id))
    return edges


def solve(items: list[Item], boxes: list[BoxSpec], cfg: dict, rules: dict | None = None, *,
          time_s: float = 5.0, max_nodes: int = 20000, parallel: bool = True, cache: FileCache | None = None,
          max_boxes: int = 6) -> dict:
    """반환: {boxes: [{box_id, placements, order, dag}], per_box: [...], unknown: [...], seconds, cache_hit}."""
    t0 = time.monotonic()
    rules = dict(cfg.get("rules", {}) if rules is None else rules)
    rules_c = {k: v for k, v in rules.items()}
    tip = bool(cfg.get("packing", {}).get("allow_tipping", True))
    boxes = sorted(boxes, key=lambda b: b.volume)
    pk = cfg.get("packing", {})
    key = cache_key(items, rules_c, boxes, float(pk.get("tolerance_mm", 6.0)), float(pk.get("height_margin_mm", 6.0)), tip)
    out_boxes: list[tuple[str, list[Placement]]] = []
    per_box: list[dict] = []
    hit = False
    if cache is not None and (saved := cache.get(key)) is not None:
        got = load_boxes(saved, items)
        if got is not None and all(not verify(p, next(b for b in boxes if b.box_id == bid).core,
                                              pcfg_from(cfg, tip), rules_c) for bid, p in got):
            out_boxes, hit = got, True
    if not hit:
        left = list(items)
        for _ in range(max_boxes):
            if not left:
                break
            r, done = _one_box(left, boxes, cfg, rules_c, tip, time_s, max_nodes, parallel)
            per_box.append({"items": len(left), "results": [_brief(x) for x in done]})
            if r is None:                                   # 어느 상자에도 다 안 들어감 → 가장 큰 상자에 최대한
                r, sub = _pack_most(left, boxes[-1], cfg, rules_c, tip, time_s, max_nodes)
                if r is None:
                    break
                per_box[-1]["pack_most"] = {"box_id": r.box_id, "packed": len(sub)}
            out_boxes.append((r.box_id, r.placements))
            ids = {p.item.instance_id for p in r.placements}
            left = [it for it in left if it.instance_id not in ids]
        if cache is not None and out_boxes and not left:
            cache.put(key, dump_boxes(out_boxes))
    res = []
    for bid, pls in out_boxes:
        spec = next(b for b in boxes if b.box_id == bid)
        bad = verify(pls, spec.core, pcfg_from(cfg, tip), rules_c)
        res.append({"box_id": bid, "placements": pls, "order": [p.item.instance_id for p in pls],
                    "dag": precedence(pls, rules_c), "verify": bad})
    placed = sum(len(b["placements"]) for b in res)
    unknown = [x["box_id"] for pb in per_box for x in pb["results"] if x["status"] == "unknown"]
    return {"boxes": res, "box_ids": [b["box_id"] for b in res], "complete": placed == len(items),
            "per_box": per_box, "unknown": unknown, "cache_hit": hit, "seconds": time.monotonic() - t0}


def _brief(r: BoxResult) -> dict:
    return {"box_id": r.box_id, "status": r.status, "method": r.method, "sec": round(r.seconds, 3),
            "nodes": r.nodes, "checks": r.checks, "tipping": r.tipping, "why": r.reasons[:2]}

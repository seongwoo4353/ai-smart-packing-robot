"""목적함수 개선 보상의 기준 배치 (2026-12-01).

① 기존 알고리즘(EMS → 완전 탐색) ② 그것으로 못 풀면(쌓아야만 담기는 조합 등) 무작위로 여러 번 담아 본 것 중 가장 좋은 배치.
둘 다 PPO 와 같은 제약(겹침 · 지지 · 손가락 자리 · 도달)을 통과한 것만 쓴다.
"""
from random import Random
from time import monotonic

from .bin_packing import GripperSpec
from .ems_packing import ems_pack_best
from .exact_packing import exact_pack
from .phase2 import PackingEnv, PlanTimeout, cost, floor_j4

SEARCH_SECONDS = 3.0


def baseline_plan(items, box, grip, config, accept=None, seconds=.2):
    """기존 알고리즘 배치 (PPO 와 같은 제약을 통과한 것만). 없으면 None."""
    env = PackingEnv(items, box, grip, config, 5, accept=accept)
    search = GripperSpec(**{**vars(grip), "finger_clearance_mm": grip.finger_need_mm + grip.open_margin_mm/2})

    def ok(placements):
        return all(env.verify(p, placements[:i]) for i, p in enumerate(placements))
    first = ems_pack_best(items, box, search, config)
    if not (first.complete and ok(first.placements)):
        first = None
    found = exact_pack(items, box, search, config, first, seconds,
                       accept=lambda placements, _box: [] if ok(placements) else ["placement constraints"])
    return found.placements if found is not None else None


def fits(items, box):
    """물건 하나하나가 상자에 들어가는지 (세우지 않음). 하나라도 안 들어가면 절대 못 푼다."""
    return all(any(a <= box.inner_mm[0] and b <= box.inner_mm[1] for a, b in (i.dims_mm[:2], i.dims_mm[1::-1]))
               and i.dims_mm[2] <= box.inner_mm[2] for i in items)


def search_plan(items, box, grip, config, accept=None, objective="floor_j4", seconds=SEARCH_SECONDS, seed=0, tries=30):
    """되짚지 않고 무작위로 담기를 반복해, 다 담긴 것 중 목적함수가 가장 좋은 배치. 없으면 None."""
    rng, best, end = Random(seed), None, monotonic() + seconds
    done = 0
    for n in range(10**6):
        if monotonic() > end or done >= tries:
            break
        env = PackingEnv(items, box, grip, config, 10 if n % 2 else 5, accept=accept)
        env.objective, env.deadline = objective, end
        env.floor_first = objective == "floor_j4" and n % 4 < 2       # 반은 바닥부터, 반은 자유롭게 (쌓아야만 담기는 조합)
        try:
            while env.remaining:
                groups = env.choices()
                if not groups:
                    break
                env.step(rng.choice(rng.choice(groups)))
        except PlanTimeout:
            break
        if env.remaining:
            continue
        done += 1
        key = floor_j4(env.placed, box) if objective == "floor_j4" else cost(env.placed, box)
        if best is None or key < best[0]:
            best = (key, list(env.placed))
    return best[1] if best else None


def reference_plan(items, box, grip, config, accept=None, cache=None, objective="floor_j4", seconds=SEARCH_SECONDS):
    """기준 배치 또는 None (풀 수 있는지 확인되지 않음). cache: 같은 주문 · 상자를 다시 풀지 않는다."""
    key = (box.box_id, box.inner_mm, objective,
           tuple(sorted((i.product_id, tuple(i.dims_mm), i.shape, i.weight_g) for i in items)))
    if cache is not None and key in cache:
        return cache[key]
    out = None
    if fits(items, box):
        out = baseline_plan(items, box, grip, config, accept)
        if out is None:
            out = search_plan(items, box, grip, config, accept, objective, seconds)
    if cache is not None:
        cache[key] = out
    return out

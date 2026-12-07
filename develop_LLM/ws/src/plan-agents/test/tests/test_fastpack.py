"""fastpack 검사: 빠른 조건 검사 = check_rules, 하한은 들어가는 상자를 버리지 않음, 저장된 답 되살리기.

  cd ws/src/plan-agents/test && python3 -m pytest tests/test_fastpack.py -q
"""
from __future__ import annotations

import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from agent.rules import check_rules  # noqa: E402
from core.bin_packing import Box, Item, PackingConfig  # noqa: E402
from fastpack.bounds import reject_reasons  # noqa: E402
from fastpack.cache import dump_boxes, load_boxes  # noqa: E402
from fastpack.search import BnB, RuleCheck, make_pl, place_ok, solve_box, verify  # noqa: E402

RULES = {"same_temperature": True, "cold_bottom": True, "heavy_bottom": True, "valuable_top": True,
         "same_attributes": True, "weight_bands_g": [100, 250], "same_kind": False}
PC = PackingConfig(tolerance_mm=6.0, height_margin_mm=6.0)
BOX = Box("t", (340.0, 245.0, 150.0))


def rand_item(rng, k):
    a, b = sorted((rng.choice([40, 60, 80, 100, 120]), rng.choice([30, 50, 70, 90])), reverse=True)
    return Item(f"i{k}", f"p{rng.randrange(4)}", (float(a), float(b), float(rng.choice([20, 30, 50]))),
                weight_g=float(rng.choice([40, 120, 300])), temperature=rng.choice(["room", "room", "cold"]),
                is_valuable=rng.random() < 0.15)


def test_rulecheck_matches_check_rules():
    rng = random.Random(0)
    rc = RuleCheck(RULES)
    agree = 0
    for _ in range(300):
        placed = []
        for k in range(8):
            it = rand_item(rng, k)
            for _ in range(40):
                pos = (rng.choice([6.0, 60.0, 120.0, 200.0]), rng.choice([6.0, 50.0, 110.0]),
                       rng.choice([0.0] + [round(p.top, 3) for p in placed]))
                pl = make_pl(it, pos, (0, 1, 2))
                if not place_ok(pl.pos_mm, pl.size_mm, it, BOX, placed, PC):
                    continue
                fast = rc.ok(placed, pl)
                full = not check_rules(placed + [pl], RULES)
                assert fast == full, (placed, pl)
                agree += 1
                if fast:
                    placed.append(pl)
                break
    assert agree > 500


def test_bounds_never_reject_found_solution():
    rng = random.Random(1)
    for t in range(60):
        items = [rand_item(rng, k) for k in range(rng.randrange(2, 7))]
        r = solve_box(items, BOX, PC, RULES, allow_tipping=False, time_s=1.0, max_nodes=3000)
        if r.status == "fit":
            assert not reject_reasons(items, BOX, PC, RULES)
            assert not verify(r.placements, BOX, PC, RULES)


def test_cache_roundtrip():
    items = [Item("a#1", "a", (100.0, 50.0, 30.0)), Item("a#2", "a", (100.0, 50.0, 30.0)),
             Item("b#1", "b", (80.0, 40.0, 20.0))]
    r = solve_box(items, BOX, PC, {}, allow_tipping=False)
    assert r.status == "fit"
    saved = dump_boxes([("t", r.placements)])
    again = load_boxes(saved, [Item("a#7", "a", (100.0, 50.0, 30.0)), Item("b#3", "b", (80.0, 40.0, 20.0)),
                               Item("a#9", "a", (100.0, 50.0, 30.0))])
    assert again is not None and not verify(again[0][1], BOX, PC, {})
    assert load_boxes(saved, items[:2]) is None


def test_exhausted_means_no_fit():
    big = [Item("x#1", "x", (300.0, 200.0, 140.0)), Item("x#2", "x", (300.0, 200.0, 140.0))]
    b = BnB(BOX, PC, {}, 10000, 1e18, branch=1000)
    b.rec([], big)
    assert not b.solutions and not b.truncated

"""Score recorded shake trials using matched poses in the box frame."""
import argparse
import json
from itertools import combinations
from math import acos, dist, floor, isfinite, sqrt
from pathlib import Path

from .phase2 import EPS, REWARD_CELL_MM


def _vector(values, length):
    if len(values) != length or not all(isfinite(x) for x in values):
        raise ValueError(f"expected {length} finite coordinates")
    return values


def _angle(a, b):
    a, b = _vector(a, 4), _vector(b, 4)
    norms = sqrt(sum(x*x for x in a)*sum(x*x for x in b))
    if norms <= EPS:
        raise ValueError("zero quaternion")
    return 2*acos(min(1., abs(sum(x*y for x, y in zip(a, b)))/norms))


def score_trial(before, after, weights_g, rolling_radii_mm=None):
    """Both mappings use instance IDs and poses registered to the same box frame."""
    if not before or before.keys() != after.keys() or not before.keys() <= weights_g.keys():
        raise ValueError("before, after and DB weights must cover the same trial items")
    radii = rolling_radii_mm or {}
    movements = {}
    final_z = {}
    for key in before:
        a = _vector(before[key]["center_mm"], 3)
        b = _vector(after[key]["center_mm"], 3)
        movement = dist(a, b)
        if key in radii:
            radius = radii[key]
            if not isfinite(radius) or radius <= 0:
                raise ValueError("rolling radius must be positive")
            angle = _angle(before[key]["quaternion_xyzw"], after[key]["quaternion_xyzw"])
            movement = max(movement, radius*angle)
        movements[key] = floor(movement/REWARD_CELL_MM)
        final_z[key] = b[2]

    heavy_below = 0
    for a, b in combinations(before, 2):
        wa, wb = weights_g[a], weights_g[b]
        if not (isfinite(wa) and isfinite(wb) and min(wa, wb) > 0):
            continue
        if abs(final_z[a]-final_z[b]) > EPS and (wa-wb)*(final_z[a]-final_z[b]) < 0:
            heavy_below += 1
    penalty = -sum(movements.values())
    return {"movement_cells": movements, "movement_penalty": penalty,
            "heavy_below_pairs": heavy_below, "reward": penalty+heavy_below}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    args = parser.parse_args()
    print(json.dumps(score_trial(**json.loads(args.trial.read_text())), ensure_ascii=False))


if __name__ == "__main__":
    main()

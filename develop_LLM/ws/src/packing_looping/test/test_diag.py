"""/looping/diag 만들기 (docs/2026-12-02-화면3탭-설계.md 개발자 탭)."""
import json
import math

import numpy as np

from packing_looping.ros.diag import clean, perc_delta, snapshot


def test_clean_makes_json_safe():
    d = clean({"a": float("nan"), "b": np.array([1.23456, math.inf]), "c": np.float32(2.5), "d": (1, None)})
    assert d == {"a": None, "b": [1.235, None], "c": 2.5, "d": [1, None]}
    json.dumps(d)


def test_snapshot_with_missing_parts_serializes():
    s = snapshot(1.0, perc={"scene_age_s": None}, motion=None)
    assert s["motion"] == {} and s["perc"]["scene_age_s"] is None
    json.dumps(s)


def test_perc_delta_counts_since_last_report():
    assert perc_delta({"frames": 30, "overwritten": 25}, {"frames": 10, "overwritten": 5})["frames"] == 20
    assert perc_delta({"frames": 3}, {})["overwritten"] == 0

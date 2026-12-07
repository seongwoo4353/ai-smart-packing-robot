"""시뮬 고장 주입 (faults.py). MuJoCo 없이 돈다."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mujoco_sim.faults import LEVELS, SLIP_MU, Faults, rates   # noqa: E402


def quiet(text, seed=1):
    return Faults(text, seed=seed, log=lambda *_: None)


def test_off_changes_nothing():
    f = quiet("off")
    assert not f.on
    assert not any(f.abort() or f.ik() for _ in range(2000))
    assert f.new_offset() == (0.0, 0.0) and f.shift([500, 100, 200, 0, 180, 0]) == [500, 100, 200, 0, 180, 0]
    assert {f.grip_mu() for _ in range(50)} == {1.5}                                  # 장면의 손가락 마찰 그대로
    assert f.box([0.5, 0.2, 0.1], 0.3) == ([0.5, 0.2, 0.1], 0.3)
    mask = np.zeros((20, 20), bool)
    mask[5:8, 5:8] = True
    out = f.detections([(1, "OREO_original", mask)])
    assert len(out) == 1 and (out[0][1] == mask).all()


def test_real_makes_failures_at_about_the_set_rate():
    f = quiet("real")
    n = 20000
    assert abs(sum(f.abort() for _ in range(n)) / n - LEVELS["real"]["abort"]) < 0.002
    mus = [f.grip_mu() for _ in range(n)]
    slip = sum(m == SLIP_MU for m in mus) / n
    assert abs(slip - LEVELS["real"]["slip"]) < 0.01
    lo, hi = LEVELS["real"]["grip_mu"]
    assert all(lo <= m <= hi for m in mus if m != SLIP_MU)


def test_hard_is_harsher_than_real():
    r, h = rates("real"), rates("hard")
    for k in ("miss", "slip", "abort", "ik", "offset_mm", "box_mm"):
        assert h[k] > r[k]


def test_json_overrides_only_given_keys():
    r = rates('{"slip": 0.5, "grip_mu": [0.4, 0.9]}')
    assert r["slip"] == 0.5 and r["grip_mu"] == (0.4, 0.9) and r["abort"] == LEVELS["real"]["abort"]
    with pytest.raises(ValueError):
        rates('{"nope": 1}')


def test_same_seed_same_sequence():
    a, b = quiet("hard", 7), quiet("hard", 7)
    assert [a.abort() for _ in range(500)] == [b.abort() for _ in range(500)]


def test_offset_fixed_within_one_motion_and_new_next_time():
    f = quiet("hard", 3)
    f.new_offset()
    p1, p2 = f.shift([500, 0, 300, 0, 180, 0]), f.shift([500, 0, 250, 0, 180, 0])
    assert p1[:2] == p2[:2] != [500, 0] and p1[2:] == [300, 0, 180, 0]
    first = f.offset
    f.new_offset()
    assert f.offset != first


def test_detection_shift_is_per_item_and_new_after_respawn():
    f = quiet('{"miss": 0, "shift_px": 5}', 2)
    mask = np.zeros((60, 60), bool)
    mask[20:30, 20:30] = True

    def where(spawn):
        (_, m), = f.detections([(1, "chocob", mask)], spawn)
        v, u = np.nonzero(m)
        return int(u.min()), int(v.min())
    a = where(1)
    assert where(1) == a                                                              # 같은 장면이면 같은 오차
    assert any(where(s) != a for s in range(2, 6))                                    # 다시 놓으면 새 오차


def test_miss_drops_some_frames():
    f = quiet('{"miss": 0.5, "shift_px": 0}', 4)
    mask = np.ones((4, 4), bool)
    seen = sum(len(f.detections([(1, "Diget", mask)])) for _ in range(400))
    assert 140 < seen < 260


def test_home_motion_is_never_aborted_and_events_are_recorded():
    f = quiet('{"abort": 1.0}', 5)
    assert not any(f.abort("home") for _ in range(100))
    assert f.abort("place_down") and f.events and f.events[-1]["kind"] == "abort"
    f.new_scene()
    assert f.events == []


def test_table_layout_without_mujoco():
    import json
    root = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(root / "robot_control"))
    from mujoco_sim.layout import random_poses
    dims = {p["product_id"]: p for p in json.loads((root / "packing_planner/config/mongo_seed.json").read_text())["products"]}
    import yaml
    cfg = yaml.safe_load((root / "mujoco_sim/config/robot_sim.yaml").read_text())
    obs, he = cfg["camera_scan"]["observe_posx"], cfg["vision"]["T_gripper2camera"]
    poses = random_poses(dims, {"P002": 1, "P003": 1}, 1, obs, he)
    assert sorted(p[0] for p in poses) == ["P002", "P003"]
    with pytest.raises(ValueError):
        random_poses(dims, {k: 2 for k in dims}, 1, obs, he)                         # 14개는 다 못 놓음


def test_events_record_the_stage():
    f = quiet('{"abort": 1.0, "ik": 1.0}', 6)
    assert f.abort("place") and f.ik("pre_grasp")
    assert [(e["kind"], e["stage"]) for e in f.events[-2:]] == [("abort", "place"), ("ik", "pre_grasp")]

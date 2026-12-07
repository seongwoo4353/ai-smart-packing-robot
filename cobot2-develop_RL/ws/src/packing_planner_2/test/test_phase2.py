from dataclasses import replace
from math import sqrt

import pytest
import torch

from packing_planner.bin_packing import Box, GripperSpec, Item, PackingConfig, Placement
from packing_planner.phase2 import (PackingEnv, center_offset, cost, dependencies,
                                    envelope_cells, gjk_xy, stable)
from packing_planner.phase2_ppo import TwoPolicy, rollout, update
from packing_planner.planner import PlannerConfig
from test_planner import plan


def placement(key, x, y, z=0, shape="box"):
    item = Item(key, key, (20., 20., 20.), shape=shape, weight_g=100.)
    return Placement(item, (x, y, z), item.dims_mm, (0, 1, 2), 0, 0, 20., 20.)


def test_gjk_shape_gap():
    a = placement("a", 0, 0, shape="cylinder")
    b = placement("b", 15, 15, shape="cylinder")
    assert gjk_xy(a, b) == pytest.approx(15*sqrt(2)-20, abs=1e-6)
    assert gjk_xy(placement("a", 0, 0), placement("b", 15, 15)) == 0
    assert gjk_xy(placement("a", 0, 0, shape="hex_prism"),
                  placement("b", 40, 0, shape="hex_prism")) == pytest.approx(20)


def test_support_and_offset():
    box = Box("test", (100., 100., 100.))
    env = PackingEnv([], box, GripperSpec(), PackingConfig(tolerance_mm=0))
    a, b = placement("a", 20, 20), placement("b", 60, 60)
    upper = placement("upper", 20, 20, 20)
    assert dependencies([a, upper]) == {"a": [], "upper": ["a"]}
    assert stable([a, upper], .7)
    assert not stable([a, replace(upper, pos_mm=(35, 20, 20))], .7)
    env.placed = [a, b]
    improved = center_offset(env)
    assert cost(improved, box) < cost(env.placed, box)
    assert all(env.verify(p, improved[:i]) for i, p in enumerate(improved))


def test_reward_counts_enclosing_grid_cells():
    a = replace(placement("a", 0, 0), size_mm=(5., 5., 5.))
    b = replace(placement("b", 5, 0), size_mm=(5., 5., 5.))
    assert envelope_cells([]) == 0
    assert envelope_cells([a, b]) == 2
    assert envelope_cells([a, replace(b, pos_mm=(5.1, 0., 0.))]) == 3
    box = Box("test", (100., 100., 100.))
    for grid in (10, 5):
        env = PackingEnv([a.item, b.item], box, GripperSpec(), PackingConfig(), grid)
        assert env.step(a) == pytest.approx(1 - cost([a], box) - 1)
        assert env.step(b) == pytest.approx(3 + cost([a], box) - cost([a, b], box) - 1)


def test_training_and_existing_plan_entrypoint(tmp_path):
    torch.manual_seed(31)
    policy = TwoPolicy()
    a = placement("a", 0, 0).item
    b = placement("b", 0, 0, shape="hex_prism").item
    env = PackingEnv([a, b],
                     Box("test", (100., 100., 50.)), GripperSpec(), PackingConfig(tolerance_mm=0))
    assert {group[0].item.instance_id for group in env.choices()} == {"a", "b"}
    history = rollout(env, policy)
    assert len(history) == 2
    optimizer = torch.optim.Adam(policy.parameters(), lr=.001)
    assert update(policy, optimizer, [history]) is not None
    path = tmp_path / "policy.pt"
    torch.save({"model": policy.state_dict()}, path)
    result = plan(["P003"], PlannerConfig(mode="ppo", ppo_checkpoint=str(path)))
    assert result.success, result
    assert result.validation and result.method == "ppo"
    assert list(result.support_dependencies) == [result.items[0].instance_id]


def test_dead_end_and_cv_reward():
    from packing_planner.phase2_cv_reward import score_trial

    unsupported = placement("x", 0, 0, shape="sphere").item
    env = PackingEnv([unsupported], Box("test", (100., 100., 100.)),
                     GripperSpec(), PackingConfig())
    assert rollout(env, TwoPolicy()) == []
    assert env.invalid_streak == env.invalid_actions == 10
    assert env.total_reward == pytest.approx(-1.0)
    before = {"a": {"center_mm": [20, 20, 10]}, "b": {"center_mm": [20, 20, 30]}}
    after = {"a": {"center_mm": [30, 20, 10]}, "b": {"center_mm": [24, 20, 30]}}
    result = score_trial(before, after, {"a": 200, "b": 100})
    assert result["movement_cells"] == {"a": 2, "b": 0}
    assert result["heavy_below_pairs"] == 1
    assert result["reward"] == -1
    with pytest.raises(ValueError):
        score_trial(before, {"a": after["a"]}, {"a": 200, "b": 100})


def test_heavier_item_cannot_use_lighter_item_as_support():
    env = PackingEnv([], Box("test", (100., 100., 100.)),
                     GripperSpec(), PackingConfig(tolerance_mm=0))
    low = placement("lower", 30, 30)
    top = placement("upper", 30, 30, 20)
    assert env.verify(top, [low])
    heavier = replace(top, item=replace(top.item, weight_g=200))
    assert not env.verify(heavier, [low])


def test_load_db_orders_validates_ids_and_weight(tmp_path):
    import json
    from packing_planner.phase2_cli import load_orders

    record = {"instance_id": "a-1", "product_id": "A", "dims_mm": [25, 30, 40],
              "shape": "cylinder", "weight_g": 120}
    path = tmp_path / "orders.jsonl"
    path.write_text(json.dumps({"items": [record]}) + "\n")
    [[item]] = load_orders(path)
    assert item.dims_mm == (25., 30., 40.)
    assert item.weight_g == 120 and item.shape == "cylinder"
    path.write_text(json.dumps({"items": [record, record]}) + "\n")
    with pytest.raises(ValueError, match=":1: invalid or duplicate"):
        load_orders(path)

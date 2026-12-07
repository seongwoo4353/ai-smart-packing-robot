"""Stable adapter contract for an external imitation-learning checkpoint."""

from __future__ import annotations

import importlib
import math
from pathlib import Path


class HoldPolicy:
    def act(self, observation: dict) -> dict:
        return {"arm_joint_targets_rad": observation["joint_pos_rad"],
                "rg2_target_rad": float(observation["gripper_joint_rad"])}


class ProbePolicy:
    """Small simulated movement to prove the full observation/action loop."""

    def act(self, observation: dict) -> dict:
        q = observation["joint_pos_rad"].copy()
        q[5] = .12 * math.sin(2 * observation["time_s"])
        return {"arm_joint_targets_rad": q,
                "rg2_target_rad": .2 if observation["time_s"] < 1.0 else 0.0}


def create_example_policy(checkpoint_path=None):
    """Factory example for `--policy cobot2_sim.policy:create_example_policy`."""
    if checkpoint_path is not None:
        raise ValueError("Example policy has no checkpoint; replace this factory for a trained model")
    return HoldPolicy()


def load_policy(spec: str, checkpoint: str | None = None):
    """`module:factory` factory(checkpoint_path) must return an object with act(obs)."""
    if spec == "hold":
        return HoldPolicy()
    if spec == "probe":
        return ProbePolicy()
    if spec == "act":
        from .act_oreo import ActOreoPolicy
        return ActOreoPolicy(checkpoint)
    if ":" not in spec:
        raise ValueError("Policy must be 'hold', 'probe', or 'module:factory'")
    if checkpoint and not Path(checkpoint).exists():
        raise FileNotFoundError(checkpoint)
    module_name, factory_name = spec.split(":", 1)
    policy = getattr(importlib.import_module(module_name), factory_name)(checkpoint)
    if not callable(getattr(policy, "act", None)):
        raise TypeError("Policy factory must return an object with act(observation)")
    return policy

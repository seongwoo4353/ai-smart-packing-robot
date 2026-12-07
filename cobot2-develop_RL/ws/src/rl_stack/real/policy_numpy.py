#!/usr/bin/env python3
"""학습된 PPO 정책을 numpy 만으로 실행 (실물 로봇 PC 의 ROS2 파이썬에서 PyTorch · stable-baselines3 없이 쓰려고).

정책 구조 (SB3 MlpPolicy, 결정적 행동):
  State(27 · 28 · 26) → Linear → tanh → Linear → tanh → Linear → 행동 4 (v6 은 3) → [-1, 1] 로 자름
  입력 정규화 없음 (VecNormalize 안 씀). SB3 predict(deterministic=True) 와 같은 계산.

내보내기 (rl_venv, 학습한 PC):
  env -u PYTHONPATH ~/rl_venv/bin/python -m real.policy_numpy --model latest --out real/policy_v5.npz
불러 쓰기 (numpy 만 있으면 됨):
  from real.policy_numpy import NumpyPolicy
  pol = NumpyPolicy("real/policy_v5.npz"); action = pol.act(obs)
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


class NumpyPolicy:
    def __init__(self, path):
        z = np.load(path, allow_pickle=False)
        self.W = [z[f"w{i}"] for i in range(3)]
        self.b = [z[f"b{i}"] for i in range(3)]
        self.meta = json.loads(str(z["meta"]))
        self.obs_dim = int(self.W[0].shape[1])

    def act(self, obs) -> np.ndarray:
        x = np.asarray(obs, dtype=np.float32).reshape(-1)
        if x.shape[0] != self.obs_dim:
            raise ValueError(f"State 크기 {x.shape[0]} ≠ 정책 입력 {self.obs_dim}")
        h = np.tanh(self.W[0] @ x + self.b[0])
        h = np.tanh(self.W[1] @ h + self.b[1])
        return np.clip(self.W[2] @ h + self.b[2], -1.0, 1.0).astype(np.float32)


def export(model_path, out_path):
    """SB3 .zip → .npz (가중치 + 정보)."""
    from stable_baselines3 import PPO
    m = PPO.load(model_path, device="cpu")
    net = m.policy.mlp_extractor.policy_net
    lin = [net[0], net[2], m.policy.action_net]
    acts = [type(net[1]).__name__, type(net[3]).__name__]
    if acts != ["Tanh", "Tanh"] or m.policy.squash_output:
        raise ValueError(f"예상과 다른 정책 구조: {acts}, squash={m.policy.squash_output}")
    arrays = {}
    for i, layer in enumerate(lin):
        arrays[f"w{i}"] = layer.weight.detach().numpy().astype(np.float32)
        arrays[f"b{i}"] = layer.bias.detach().numpy().astype(np.float32)
    meta = dict(source=str(model_path), num_timesteps=int(m.num_timesteps),
                obs_dim=int(lin[0].in_features), act_dim=int(lin[2].out_features),
                env_version={26: "v6", 27: "v4", 28: "v5"}.get(int(lin[0].in_features), "?"))
    np.savez(out_path, meta=json.dumps(meta), **arrays)
    return meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="latest", help="SB3 .zip 경로 또는 latest (models/ 가장 최근)")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent / "policy.npz"))
    args = ap.parse_args()
    path = args.model
    if path == "latest":
        from train.train_lift import latest_saved
        path = latest_saved()
    meta = export(path, args.out)
    print(f"내보냄: {args.out}\n   {meta}")


if __name__ == "__main__":
    main()

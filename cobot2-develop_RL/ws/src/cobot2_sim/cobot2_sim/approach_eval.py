"""접근 · 파지 평가: 정해진 seed 로 에피소드를 돌려 EpisodeRow 목록을 만든다.

규칙 기준선과 학습 정책이 같은 seed 를 쓰므로 같은 물건 · 자세 · 위치에서 비교된다.
"""

from __future__ import annotations

from typing import Callable

import numpy as np

from .approach_grasp_env import ApproachGraspEnv
from .rl_store import EpisodeRow

EVAL_SEED_BASE = 100_000


def eval_seeds(count: int) -> list[int]:
    return [EVAL_SEED_BASE + k for k in range(count)]


def run_episodes(env: ApproachGraspEnv, make_actor: Callable[[ApproachGraspEnv], Callable[[np.ndarray], np.ndarray]],
                 seeds: list[int], kind: str, timesteps: int = 0) -> list[EpisodeRow]:
    """make_actor(env) 는 에피소드마다 새 행동 함수(관측 → 행동)를 만든다 (규칙은 상태가 있음)."""
    rows = []
    for seed in seeds:
        obs, _ = env.reset(seed=seed)
        act = make_actor(env)
        total, steps = 0.0, 0
        while True:
            obs, reward, terminated, truncated, info = env.step(act(obs))
            total, steps = total + reward, steps + 1
            if terminated or truncated:
                break
        rows.append(EpisodeRow.from_info(kind, timesteps, info, total, steps))
    return rows


def success_rate(rows: list[EpisodeRow]) -> float:
    return sum(r.reason == "success" for r in rows) / max(1, len(rows))

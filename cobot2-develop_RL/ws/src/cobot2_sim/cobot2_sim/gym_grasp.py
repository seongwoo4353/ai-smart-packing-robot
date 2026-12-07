"""DigestiveGraspEnv 를 gymnasium 규격으로 감싼다 (stable-baselines3 PPO 용)."""

from __future__ import annotations

import gymnasium as gym
import numpy as np

from .digestive_grasp_env import OBS_SIZE, DigestiveGraspEnv, GraspConfig


class DigestiveGraspGym(gym.Env):
    """행동 3개 [-1, 1], 관측 9개. 내용은 DigestiveGraspEnv 와 같다."""

    metadata = {"render_modes": []}

    def __init__(self, config: GraspConfig | None = None):
        super().__init__()
        self.env = DigestiveGraspEnv(config or GraspConfig())
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(3,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(OBS_SIZE,), dtype=np.float32)

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        episode_seed = int(self.np_random.integers(2**31 - 1))
        return self.env.reset(seed=episode_seed)

    def step(self, action):
        obs, reward, terminated, truncated, info = self.env.step(action)
        info = {"reason": info["reason"], "is_success": info["success"]}
        return obs, float(reward), terminated, truncated, info

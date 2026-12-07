"""ApproachGraspEnv 를 gymnasium 규격으로 감싼다 (stable-baselines3 PPO 용)."""

from __future__ import annotations

import gymnasium as gym
import numpy as np

from .approach_config import ApproachConfig
from .approach_grasp_env import ACTION_SIZE, ApproachGraspEnv
from .approach_observation import OBS_SIZE


class ApproachGraspGym(gym.Env):
    """행동 7칸 [−1, 1], 관측 37칸. 내용은 ApproachGraspEnv 와 같다."""

    metadata = {"render_modes": []}

    def __init__(self, config: ApproachConfig | None = None):
        super().__init__()
        self.env = ApproachGraspEnv(config or ApproachConfig())
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(ACTION_SIZE,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(OBS_SIZE,), dtype=np.float32)

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        return self.env.reset(seed=int(self.np_random.integers(2**31 - 1)))

    def step(self, action):
        obs, reward, terminated, truncated, info = self.env.step(action)
        return obs, float(reward), terminated, truncated, info

    def set_level(self, level: int) -> None:
        """커리큘럼 콜백이 VecEnv.env_method("set_level", k) 로 부른다."""
        self.env.set_level(level)

    def close(self) -> None:
        self.env.close()

"""잔차 RL 환경 (gymnasium): 한 판에 결정 1번 — 정책이 규칙의 목표 보정값을 고르면 규칙이 끝까지 실행한다.

일반 PPO(gym_approach, 매 스텝 정책) 와 설정 · 모델이 따로다. 관측 37칸 · 행동 7칸은 같은 크기.
행동 7칸 (−1 ~ 1, 0 = 규칙 그대로):
  0 깊이 (+ 더 깊게) · 1 옆 위치 · 2 여분 · 3 여분(yaw, 나중) · 4 기울기 · 5 힘 · 6 여분
보상 = 그 판의 접근 · 파지 보상 합 (approach_reward, 판정은 규칙이 함) − 손안 미끄러짐 mm × SLIP_PENALTY_PER_MM (2차).
"""

from __future__ import annotations

import gymnasium as gym
import numpy as np

from .approach_config import ApproachConfig, ResidualRanges, residual_config
from .approach_grasp_env import ACTION_SIZE, ApproachGraspEnv
from .approach_observation import OBS_SIZE
from .approach_rule import RuleController, RuleOffsets

DEPTH, SIDE, TILT, FORCE = 0, 1, 4, 5
# 잔차 2차 (인수인계 설계, 사용자 12-02 23:40 OK): 성공 / 불안정 두 칸만으로는 "덜 미끄러지게" 가 안 배워짐
# → 들고 옮기고 흔든 뒤 손안 이동 mm 마다 벌점. 성공 기준(3 mm) 안이어도 적게 미끄러질수록 이득 [제안]
SLIP_PENALTY_PER_MM = 1.0
# 시간 초과 추가 벌점 (12-03 00:20, 사용자 OK, 인수인계 2차 설계 −3): 기본 time_limit 0 이면 판 보상 약 −0.7 로
# unstable(−0.7 ~ −2.4) 보다 덜 손해 → 안 잡고 버티기 꼼수 여지 (12-01 일반 PPO 에서 실제로 생김). 기준선 판정은 그대로
TIME_LIMIT_PENALTY = 3.0


def offsets_from_action(action, ranges: ResidualRanges) -> RuleOffsets:
    a = np.clip(np.asarray(action, dtype=float).reshape(ACTION_SIZE), -1, 1)
    depth = a[DEPTH] * (ranges.deeper_m if a[DEPTH] > 0 else ranges.shallower_m)
    return RuleOffsets(depth_m=float(depth), side_m=float(a[SIDE] * ranges.side_m),
                       tilt_rad=float(a[TILT] * ranges.tilt_rad),
                       force_shift=float(a[FORCE] * ranges.force_ratio_span))


def residual_reward(episode_reward: float, info: dict) -> float:
    """잔차 학습 보상 = 판 보상 합 − 미끄러짐 벌점 (들지 못한 판은 미끄러짐 값이 없어 벌점 없음) − 시간 초과 벌점."""
    slip_m = info.get("hand_change", (float("nan"),))[0]
    slip_penalty = SLIP_PENALTY_PER_MM * slip_m * 1000 if np.isfinite(slip_m) else 0.0
    time_penalty = TIME_LIMIT_PENALTY if info.get("reason") == "time_limit" else 0.0
    return episode_reward - slip_penalty - time_penalty


def run_rule_episode(env: ApproachGraspEnv, offsets: RuleOffsets) -> tuple[float, int, dict]:
    """reset 된 env 에서 규칙을 끝까지 돌린다. (보상 합, 스텝 수, 마지막 info)."""
    rule, total, steps = RuleController(env, offsets), 0.0, 0
    while True:
        _, reward, terminated, truncated, info = env.step(rule.action())
        total, steps = total + reward, steps + 1
        if terminated or truncated:
            return total, steps, info


class ResidualGraspGym(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, config: ApproachConfig | None = None, ranges: ResidualRanges = ResidualRanges()):
        super().__init__()
        self.env, self.ranges = ApproachGraspEnv(config or residual_config()), ranges
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(ACTION_SIZE,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(OBS_SIZE,), dtype=np.float32)
        self._obs = None

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        self._obs, info = self.env.reset(seed=int(self.np_random.integers(2**31 - 1)))
        return self._obs, info

    def step(self, action):
        total, steps, info = run_rule_episode(self.env, offsets_from_action(action, self.ranges))
        info = {**info, "rule_steps": steps}
        return self._obs, float(residual_reward(total, info)), True, False, info

    def close(self) -> None:
        self.env.close()

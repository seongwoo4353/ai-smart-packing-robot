"""접근 · 파지 RL 보상. 팀원과 나눠 작업할 때 이 함수만 바꾸면 된다 (입력 · 출력 모양은 고정).

입력: 직전 · 지금 StepState, 이번 스텝의 사건(Events), 보상 설정. 출력: 이번 스텝 보상 (float).
"""

from __future__ import annotations

from dataclasses import dataclass

from .approach_config import ApproachRewards
from .approach_observation import StepState


@dataclass(frozen=True)
class Events:
    unreachable: bool = False
    knocked: bool = False
    wrist_force: bool = False
    gripped: bool = False              # 닫아서 잡힘 (그 스텝에 바로 들기 검사)
    lifted: bool = False
    success: bool = False
    unstable: bool = False             # 들었지만 손안에서 기울거나 미끄러짐 (성공 보너스 없음)
    dropped: bool = False
    missed: bool = False               # 닫았는데 손가락이 물건에 안 닿은 채 들어 봄 (공중에서 닫기 포함)
    timed_out: bool = False            # max_steps 까지 못 끝냄
    terminated: bool = False


def compute_reward(prev: StepState, now: StepState, events: Events, rewards: ApproachRewards) -> float:
    reward = rewards.per_step + rewards.progress_per_m * (prev.closest_m - now.closest_m)
    if events.unreachable:
        reward += rewards.unreachable_end if events.terminated else rewards.unreachable_step
    if events.knocked:
        reward += rewards.knocked
    if events.wrist_force:
        reward += rewards.wrist_force
    if events.gripped:
        reward += rewards.gripped
    if events.lifted:
        reward += rewards.lift_hold
    if events.success:
        reward += rewards.success
    if events.dropped:
        reward += rewards.dropped
    if events.missed:
        reward += rewards.missed
    if events.timed_out:
        reward += rewards.time_limit
    if events.terminated:
        reward += rewards.per_newton * now.force_setting_n
    return float(reward)

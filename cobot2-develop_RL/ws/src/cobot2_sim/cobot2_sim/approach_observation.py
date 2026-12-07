"""접근 · 파지 RL 의 상태 묶음(StepState)과 정책 관측 벡터 (37칸, 칸 순서 고정).

정책은 실물에서도 얻을 수 있는 값만 본다: 물건 종류 · 자세 · DB 크기 · 질량 · 힘 상한, 카메라로 잰 값,
TCP 높이 · 기울기, 그리퍼 폭 · 잡힘, 손목 힘(잡음 포함), 설정 힘. 실제 위치 · 질량 · 마찰은 보지 않는다.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from robot_control.camera_scan import Measurement

from .environment import TABLE_Z

PRODUCTS = ("P001", "P002", "P003", "P004", "P005", "P006", "P007")
MAX_POSES = 3
SPARE = 4                          # 나중에 정보를 더해도 이어서 학습할 수 있게 비워 둔 칸
OBS_SIZE = 37
MAX_FORCE_SCALE_N = 12.0


@dataclass(frozen=True)
class StepState:
    """한 스텝의 상태. 관측 · 보상 계산이 모두 이것만 본다 (true_* 는 보상 · 판정 전용)."""

    product_id: str
    pose_index: int
    size_m: tuple[float, float, float]
    mass_kg: float
    max_force_n: float
    measurement: Measurement | None
    measurement_age: int
    tcp_m: np.ndarray
    tcp_yaw_rad: float
    tilt_rad: float
    max_tilt_rad: float
    gripper_width_mm: float
    gripped: bool
    wrist_force_n: np.ndarray          # 잡음 · 오프셋 포함 (실물 get_tool_force 흉내)
    force_setting_n: float
    step_fraction: float
    true_item_center_m: np.ndarray
    true_grasp_target_m: np.ndarray    # 보상용: 물건 윗부분 가운데
    closest_m: float                   # 보상용: 이 에피소드에서 손끝이 true_grasp_target 에 가장 가까웠던 거리


def observation(state: StepState) -> np.ndarray:
    parts = [
        _one_hot(PRODUCTS.index(state.product_id), len(PRODUCTS)),
        _one_hot(state.pose_index, MAX_POSES),
        np.array(state.size_m) * 10,
        [state.mass_kg, state.max_force_n / MAX_FORCE_SCALE_N],
        _measured(state),
        [(state.tcp_m[2] - TABLE_Z) * 10, state.tilt_rad / state.max_tilt_rad,
         state.gripper_width_mm / 110.0, float(state.gripped)],
        state.wrist_force_n / 50.0,
        [state.force_setting_n / MAX_FORCE_SCALE_N, state.step_fraction],
        np.zeros(SPARE),
    ]
    obs = np.concatenate([np.asarray(p, dtype=np.float32).ravel() for p in parts])
    assert obs.size == OBS_SIZE, obs.size
    return obs


def _measured(state: StepState) -> np.ndarray:
    """카메라로 잰 값 (TCP 기준 상대 위치 · 방향 · 윤곽 크기 · 유효 · 나이). 못 쟀으면 0."""
    m = state.measurement
    if m is None:
        return np.zeros(9)
    dx = m.center_mm[0] / 1000 - state.tcp_m[0]
    dy = m.center_mm[1] / 1000 - state.tcp_m[1]
    dz = m.top_z_mm / 1000 - state.tcp_m[2]
    relative_yaw = 2 * (math.radians(m.yaw_deg) - state.tcp_yaw_rad)   # 긴 변 방향은 180° 주기
    return np.array([dx * 10, dy * 10, dz * 10, math.sin(relative_yaw), math.cos(relative_yaw),
                     m.size_mm[0] / 100, m.size_mm[1] / 100, 1.0, min(state.measurement_age, 30) / 10])


def _one_hot(index: int, size: int) -> np.ndarray:
    vector = np.zeros(size)
    vector[index] = 1.0
    return vector

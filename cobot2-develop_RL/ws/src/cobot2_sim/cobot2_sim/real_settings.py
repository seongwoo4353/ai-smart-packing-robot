"""실물 로봇 설정(robot_control/config/robot.yaml)에서 시뮬이 그대로 따라야 하는 값을 읽는다.

지금은 물건별 쥐는 힘 (items.<키>.grip_force_n) 하나. 시뮬 규칙은 이 값을 기본 힘으로 쓰고,
잔차 RL · 측정 결과가 여기서 ± 로 바꾼다 (사용자 12-02: 실물 8 N 으로 잡히는 빼빼로를 시뮬은 5.1 N 으로 잡던 문제).
robot.yaml 의 items.<키>.product_id 는 상품 DB 이름 (= GraspItem.name) 이라 그 이름으로 찾는다.
"""

from __future__ import annotations

from functools import lru_cache


@lru_cache(maxsize=1)
def _grip_forces_by_name() -> dict[str, float]:
    from robot_control.config import load_config   # PYTHONPATH 에 ws/src/robot_control 필요 (시뮬 카메라와 같음)
    items = load_config().get("items", {})
    return {str(raw["product_id"]): float(raw["grip_force_n"])
            for raw in items.values() if "product_id" in raw and "grip_force_n" in raw}


def real_grip_force_n(product_name: str) -> float | None:
    """실물에서 이 상품을 쥐는 설정 힘 (N). robot.yaml 에 없으면 None (시뮬 기본 규칙을 씀)."""
    return _grip_forces_by_name().get(product_name)


def real_hand_eye_mm():
    """실물 Hand-Eye (robot.yaml vision.T_gripper2camera): 손끝(TCP) → 카메라 광학 좌표, 4×4, mm.

    시뮬 손목 카메라를 실물 자리에 두려고 읽는다 (기준선 v1.5, 12-02 22:40).
    """
    import numpy as np
    from robot_control.config import load_config
    return np.array(load_config()["vision"]["T_gripper2camera"], dtype=float)

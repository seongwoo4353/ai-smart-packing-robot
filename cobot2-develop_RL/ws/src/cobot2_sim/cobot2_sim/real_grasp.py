"""실물 robot_control 의 파지 설정 (robot.yaml) 과 손끝 보정 계산을 시뮬에서 그대로 쓴다.

실물은 TCP(206 mm) = 오므린 손끝으로 알고 움직이고, 벌린 폭에 따라 손끝이 올라가는 만큼
grasp_geometry.tip_offset_mm 으로 TCP 높이를 보정한다 (pick_compensation: open = 벌린 폭 기준).
"""

from __future__ import annotations

from robot_control.config import load_config
from robot_control.grasp_geometry import GraspConfig, tip_offset_mm

REAL_GRASP = GraspConfig.from_config(load_config())


def tcp_minus_tip_m(open_width_mm: float) -> float:
    """그 폭으로 벌렸을 때 TCP z − 손끝 z (m). 음수면 손끝이 TCP 보다 위 → TCP 를 그만큼 낮게 명령."""
    return tip_offset_mm(open_width_mm, REAL_GRASP) / 1000

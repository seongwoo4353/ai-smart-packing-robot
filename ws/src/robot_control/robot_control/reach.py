"""팔 길이로 본 도달 한도: '수평 거리 r 에서 손끝(TCP)을 얼마나 높이 올릴 수 있나'. ROS · DSR 없음.

그리퍼가 아래를 보면 손목(J5)은 손끝보다 (손목→플랜지 + TCP 길이) 만큼 위에 있다.
어깨(J2)에서 손목까지는 최대 위팔 + 아래팔 (팔을 다 편 상태 = 특이점).

    손끝 최대 높이(r) = 어깨 높이 + √((위팔 + 아래팔)² − r²) − (손목→플랜지 + TCP 길이)

M0609 치수 [확인됨: dsr_description2/urdf/m0609.urdf]
    어깨 높이 134.5, 위팔 411, 아래팔 368, 손목→플랜지 121 (mm)
11-27 에뮬레이터 ik_check 결과(오레오 r 692 · Z 194.5 불가, Z 64.5 가능)와 맞음.
J2 의 옆 오프셋(6.2 mm)은 무시한 근사라, 실제 판단은 ikin 으로 다시 확인한다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class ArmModel:
    """robot.yaml robot.arm · robot.tcp_offset_mm."""
    shoulder_z_mm: float
    upper_arm_mm: float
    forearm_mm: float
    wrist_to_flange_mm: float
    tcp_length_mm: float          # 플랜지 → 손끝 (TCP z 오프셋)
    margin_mm: float              # 팔을 다 편 자세(특이점)에서 이만큼 아래까지만 쓴다

    @classmethod
    def from_config(cls, cfg: dict) -> 'ArmModel':
        arm = cfg['robot']['arm']
        return cls(float(arm['shoulder_z_mm']), float(arm['upper_arm_mm']),
                   float(arm['forearm_mm']), float(arm['wrist_to_flange_mm']),
                   float(cfg['robot']['tcp_offset_mm'][2]),
                   float(cfg['approach']['reach_margin_mm']))

    @property
    def max_wrist_reach_mm(self) -> float:
        return self.upper_arm_mm + self.forearm_mm


def horizontal_distance_mm(x_mm: float, y_mm: float) -> float:
    """베이스 축(J1)에서 손끝까지 수평 거리."""
    return math.hypot(x_mm, y_mm)


def max_tcp_z_mm(r_mm: float, arm: ArmModel) -> float:
    """그리퍼가 아래를 볼 때, 수평 거리 r 에서 쓸 수 있는 손끝 최대 높이 (안전 여유 포함).

    팔이 아예 닿지 않는 거리면 -inf.
    """
    reach = arm.max_wrist_reach_mm
    if r_mm >= reach:
        return float('-inf')
    wrist_above_tcp = arm.wrist_to_flange_mm + arm.tcp_length_mm
    top = arm.shoulder_z_mm + math.sqrt(reach * reach - r_mm * r_mm) - wrist_above_tcp
    return top - arm.margin_mm


def tcp_height_ok(x_mm: float, y_mm: float, z_mm: float, arm: ArmModel) -> bool:
    return z_mm <= max_tcp_z_mm(horizontal_distance_mm(x_mm, y_mm), arm)

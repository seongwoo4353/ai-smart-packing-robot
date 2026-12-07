"""실제 RG2 컨트롤러와 같은 입출력을 MuJoCo 에서 흉내 낸다.

실제 RG2 (두산 컨트롤러 Modbus, slave 65):
  입력  레지스터 0 힘(0.1 N), 1 목표 폭(0.1 mm), 2 명령(16 = 이동)
  출력  레지스터 267 실제 폭(0.1 mm), 268 bit1 잡힘
  동작  목표 폭으로 닫다가 물체에 막혀 설정 힘에 닿으면 멈춘다.

시뮬레이터:
  목표 폭(mm)  -> 손가락 관절 목표 각도 (각도-간격 표로 변환)
  힘(N)        -> 구동기 힘 상한 (N -> N·m 환산, tools/calibrate_rg2_force.py 로 보정)
  실제 폭      <- 손가락 관절 각도
  잡힘         <- 목표 각도 도달 뒤에도 폭이 목표보다 크고 멈춰 있음
"""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

FINGER_JOINT = "rg2_finger_joint"
ACTUATOR = "rg2"
LEFT_TIP_BODY = "rg2_left_inner_finger"
RIGHT_TIP_BODY = "rg2_right_inner_finger"
LINKED_JOINT_SIGNS = (
    ("rg2_finger_joint", 1), ("rg2_left_inner_knuckle_joint", -1),
    ("rg2_left_inner_finger_joint", 1), ("rg2_right_outer_knuckle_joint", -1),
    ("rg2_right_inner_knuckle_joint", -1), ("rg2_right_inner_finger_joint", 1),
)
REAL_MAX_WIDTH_MM = 110.0
GAP_GLITCH_MM = 10.0           # 실제 거리와 각도 표 값이 이보다 다르면 거리 계산 오류로 본다


@dataclass(frozen=True)
class RG2Params:
    """시뮬 RG2 설정. [추정] 값은 실측 · 보정 뒤 바꾼다."""

    # 토크 = 힘 × torque_per_newton - torque_offset_nm. calibrate_rg2_force.py 로 보정
    # (12-01, 다이제 D70 · 목표 폭 64 mm). 오프셋은 아래로 향한 손가락 무게 몫 [추정]
    torque_per_newton: float = 0.0829
    torque_offset_nm: float = 0.0584
    max_speed_rad_s: float = 1.0       # 약 80 ~ 100 mm/s [추정, 실물 닫힘 시간 실측 필요]
    kp: float = 300.0                  # 막혔을 때 힘 상한까지 올라가도록 크게
    kv: float = 0.3                    # 작으면 낮은 힘에서도 움직임이 느려지지 않는다
    # 손끝 접촉 강성. 기본 0.02 는 40 N 에서 약 5 mm 파고들어 잡힘 판정이 틀어진다 [추정]
    tip_solref: tuple[float, float] = (0.004, 1.0)
    tip_solmix: float = 10.0           # 물체와 섞을 때 손끝 값을 약 90 % 반영
    # 손가락 연결(equality) 강성. 기본 0.02 는 힘을 주면 손끝이 휘어 폭이 줄어든다 [추정]
    linkage_solref: tuple[float, float] = (0.004, 1.0)
    min_force_n: float = 3.0
    max_force_n: float = 40.0
    force_gain: float = 1.0            # 실제 힘 / 설정 힘. 도메인 랜덤화(±15 %)용, 정책은 모름
    grip_margin_mm: float = 1.0        # 목표보다 이만큼 넓게 멈추면 "막힘" (2.0 은 규칙값 D − 2 를 못 잡음)
    still_mm_s: float = 5.0            # 이보다 느리면 "멈춤" (2.0 은 40 N 에서 미세 떨림 때문에 잡힘을 놓침)


class SimRG2:
    """목표 폭 · 힘을 받아 손가락을 움직이고, 실제 폭 · 잡힘을 돌려준다."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData,
                 params: RG2Params = RG2Params()):
        self.model, self.data, self.params = model, data, params
        self._actuator = model.actuator(ACTUATOR).id
        self._joint = model.joint(FINGER_JOINT)
        self._tips = tuple(_collision_geom(model, b) for b in (LEFT_TIP_BODY, RIGHT_TIP_BODY))
        self._angles, self._widths = width_table(model)
        self._configure_actuator()
        self._configure_stiffness()
        self._ramp = float(data.ctrl[self._actuator])
        self._target = self._ramp
        self.command(self.max_width_mm, params.min_force_n)

    @property
    def max_width_mm(self) -> float:
        return float(self._widths.max())

    def command(self, width_mm: float, force_n: float) -> None:
        """실제 RG2 의 레지스터 1(폭) · 0(힘) 쓰기 + 명령 16 과 같다."""
        if not 0.0 <= width_mm <= REAL_MAX_WIDTH_MM:
            raise ValueError(f"폭은 0 ~ {REAL_MAX_WIDTH_MM} mm: {width_mm}")
        if not self.params.min_force_n <= force_n <= self.params.max_force_n:
            raise ValueError(f"힘은 {self.params.min_force_n} ~ {self.params.max_force_n} N: {force_n}")
        self._target_width = min(width_mm, self.max_width_mm)
        self._target = self.angle_for_width(self._target_width)
        torque = self._torque_for_force(force_n)
        self.model.actuator_forcerange[self._actuator] = (-torque, torque)

    def snap_to_width(self, width_mm: float) -> None:
        """reset 전용: 물리 없이 손가락을 그 폭으로 놓고 명령도 맞춘다."""
        self._target_width = min(width_mm, self.max_width_mm)
        self._target = self._ramp = self.angle_for_width(self._target_width)
        set_finger_angle(self.model, self.data, self._target)
        self.data.ctrl[self._actuator] = self._target

    def advance(self, dt: float) -> float:
        """dt 동안 목표 각도 쪽으로 일정 속도로 움직인 구동기 목표를 돌려준다."""
        limit = self.params.max_speed_rad_s * dt
        self._ramp += float(np.clip(self._target - self._ramp, -limit, limit))
        return self._ramp

    def width_mm(self) -> float:
        """실제 RG2 레지스터 267 과 같은 값. 구동 각도가 아니라 두 손끝 사이 실제 거리."""
        measured = 1000.0 * mujoco.mj_geomDistance(self.model, self.data, *self._tips, 0.5, None)
        from_angle = float(np.interp(self.data.qpos[self._joint.qposadr[0]], self._angles, self._widths))
        # 메시끼리 거리 계산이 가끔 0 을 돌려준다 (12-01, 닫는 중 1회 관측) → 각도 표 값으로 대신
        if abs(measured - from_angle) > GAP_GLITCH_MM:
            measured = from_angle
        return max(0.0, measured)

    def settled(self) -> bool:
        """명령한 닫기 · 열기가 끝나 손가락이 멈춤 (잡힘 여부와 상관없이)."""
        return self._ramp == self._target and self._is_still()

    def gripped(self) -> bool:
        """실제 RG2 레지스터 268 bit1 과 같은 판정."""
        reached_command = self._ramp == self._target
        blocked = self.width_mm() > self._target_width + self.params.grip_margin_mm
        return reached_command and blocked and self._is_still()

    def angle_for_width(self, width_mm: float) -> float:
        # 표는 각도가 커질수록 폭이 줄어든다. np.interp 는 오름차순 x 가 필요하다.
        return float(np.interp(width_mm, self._widths[::-1], self._angles[::-1]))

    def _torque_for_force(self, force_n: float) -> float:
        actual_n = force_n * self.params.force_gain
        torque = actual_n * self.params.torque_per_newton - self.params.torque_offset_nm
        return max(torque, 0.1 * force_n * self.params.torque_per_newton)

    def _is_still(self) -> bool:
        speed_rad_s = abs(self.data.qvel[self._joint.dofadr[0]])
        return speed_rad_s * self._mm_per_rad() < self.params.still_mm_s

    def _mm_per_rad(self) -> float:
        slopes = np.abs(np.diff(self._widths) / np.diff(self._angles))
        return float(slopes.max())

    def _configure_actuator(self) -> None:
        kp, kv = self.params.kp, self.params.kv
        self.model.actuator_gainprm[self._actuator, 0] = kp
        self.model.actuator_biasprm[self._actuator, 1:3] = (-kp, -kv)
        self.model.actuator_forcelimited[self._actuator] = 1

    def _configure_stiffness(self) -> None:
        for geom in self._tips:
            self.model.geom_solref[geom] = self.params.tip_solref
            self.model.geom_solmix[geom] = self.params.tip_solmix
        for eq in range(self.model.neq):
            if self._is_finger_linkage(eq):
                self.model.eq_solref[eq] = self.params.linkage_solref

    def _is_finger_linkage(self, eq: int) -> bool:
        is_joint = self.model.eq_type[eq] == mujoco.mjtEq.mjEQ_JOINT
        return is_joint and self.model.eq_obj2id[eq] == self._joint.id


def width_table(model: mujoco.MjModel, samples: int = 60) -> tuple[np.ndarray, np.ndarray]:
    """손가락 관절 각도별 손끝 충돌 형상 사이 간격(mm)."""
    data = mujoco.MjData(model)
    left, right = (_collision_geom(model, name) for name in (LEFT_TIP_BODY, RIGHT_TIP_BODY))
    low, high = model.jnt_range[model.joint(FINGER_JOINT).id]
    angles = np.linspace(low, high, samples)
    widths = np.array([_gap_mm(model, data, angle, left, right) for angle in angles])
    return angles, widths


def set_finger_angle(model: mujoco.MjModel, data: mujoco.MjData, angle: float) -> None:
    for name, sign in LINKED_JOINT_SIGNS:
        data.qpos[model.joint(name).qposadr[0]] = sign * angle


def _gap_mm(model, data, angle, left, right) -> float:
    set_finger_angle(model, data, angle)
    mujoco.mj_forward(model, data)
    return 1000.0 * mujoco.mj_geomDistance(model, data, left, right, 0.5, None)


def _collision_geom(model: mujoco.MjModel, body_name: str) -> int:
    body = model.body(body_name).id
    return next(g for g in range(model.ngeom)
                if model.geom_bodyid[g] == body and model.geom_contype[g])

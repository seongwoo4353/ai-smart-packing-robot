"""접근 · 파지 RL 설정 (관찰 자세에서 잼 → 규칙이 물건 위로 · yaw 맞춤 → 정책이 스텝마다 움직여 잡음 → 규칙이 들어 판정).

2차 (12-01 21시대 사용자 결정): 1차 PPO 가 20만 스텝 성공 0 % (yaw 를 계속 돌리고 일찍 끝내는 꼼수) →
물건 3종 · 물건 위 80 mm 에서 시작 · 정책은 옆 · z · 기울기만 (yaw 는 규칙, 나중 단계에 보정 켬) · 보상 수정.

[제안] · [추정] 값은 실측 · 팀 결정 뒤 여기만 고친다.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np

from .sim_realsense import CameraNoise

# 시연 때 물건을 놓는 범위 (사용자 12-01 펜던트 실측, BASE mm). 가까운 왼쪽 → 먼 왼쪽 → 먼 오른쪽 → 가까운 오른쪽
REGION_CORNERS_MM = ((275.84, -2.15), (904.27, -5.64), (869.23, -297.16), (300.50, -311.25))
OBSERVE_TCP_M = (0.5682, -0.1083, 0.2876)   # robot.yaml camera_scan.observe_posx
OBSERVE_YAW_RAD = 0.0                       # 시뮬 yaw 0 = 실물 observe_posx 자세 (12-01 확인)


@dataclass(frozen=True)
class ItemLimit:
    """포장 재질에 따른 쥐는 힘 상한 · 마찰 범위 [제안: 사용자 12-01 재질 정보, 오레오 10 N 찌그러짐 기록]."""

    max_force_n: float
    friction: tuple[float, float]


PAPER = ItemLimit(6.0, (0.4, 0.7))          # 종이 상자 · 종이컵: 잘 찌그러짐
ITEM_LIMITS = {
    "P001": PAPER,                          # 빼빼로 상자
    "P002": PAPER,                          # 오레오
    "P003": ItemLimit(9.0, (0.3, 0.6)),     # 마이쮸 (비닐). 12 → 9 N (사용자 12-02, 실물 설정 8 N 보다 조금 위)
    "P004": ItemLimit(10.0, (0.3, 0.6)),    # 다이제 (비닐로 감싼 쿠키, 세면 부서짐)
    "P005": PAPER,                          # 초코송이 상자
    "P006": PAPER,                          # 초코비 상자
    "P007": PAPER,                          # 초코픽 종이컵
}
MIN_FORCE_N = 3.0
FORCE_CEILING_N = 10.0      # 전체 상한 (사용자 12-01 23시): 물건별 상한이 더 낮으면 그 값 (종이 6 N 유지)
# 학습 물건 (사용자 12-02 10:30): 일반 PPO · 잔차 RL 모두 오레오 · 다이제 · 초코픽. 7종 전체는 tuple(ITEM_LIMITS)
# 초코비(P006)는 +30° 기울기가 필요해 뺌. 학습이 잘 되면 GripSetting.lying_hex_tilt 를 켜고 다시 넣음
STAGE1_PRODUCTS = ("P002", "P004", "P007")
PPO_PRODUCTS = STAGE1_PRODUCTS


@dataclass(frozen=True)
class StartPose:
    """정책이 시작하는 자세: 관찰 자세에서 잰 중심 위, 잡는 높이 + 이 높이. yaw 는 grasp_frame 이 정함.

    잡는 높이 = 잰 윗면 − min(20 mm, 0.6 h) (robot_control grasp_geometry 와 같음).
    커리큘럼 (12-01 22:35 사용자 결정): 2차 첫 학습이 4만 스텝에 성공 1회, 점점 "가만히 버티기" 로 감 →
    잡는 높이 바로 위에서 시작해 학습 중 성공률이 오르면 멀리서 시작. 평가 · 규칙 기준선은 항상 마지막 단계.
    """

    above_grasp_levels_m: tuple[float, ...] = (0.01, 0.04, 0.10)   # 0.10 = 윗면 + 80 mm (2151 규칙 기준선과 같음)
    grasp_depth_max_m: float = 0.02
    grasp_depth_ratio: float = 0.6
    yaw_noise_deg: float = 0.0           # 1단계 0 (yaw 는 정책이 못 고침). yaw 보정을 켤 때 키운다


@dataclass(frozen=True)
class GripSetting:
    """잡는 높이 기준 · 벌림 (12-02 사용자 결정: 팀 방식 = 계획 packing_planner GripperSpec · grasp.py 와 같음).

    팀은 작업대 · 상자 바닥 높이를 "손끝을 대고 읽은 TCP" 로 재서 손끝 길이 보정 없이 TCP 를 보낸다 (실물에서 빼빼로 잘 잡음).
    시뮬은 닫힌 손끝 = TCP(206 mm) 로 맞췄으므로 "닫힌 손끝이 닿은 TCP" 기준과 같다 [가정: 실물 측정도 닫은 상태].
    """

    # none = 팀 방식 / open = 실물 robot_control 과 같은 벌린 폭 보정 (robot.yaml pick_compensation: open).
    # 12-02 18:07 none → open (사용자): 손끝 203 ~ 209 에서 none 은 넓은 물건이 헛잡음 (3종 32 %, 7종 40 %),
    #   open 은 3종 76 % · 7종 80 %. 그동안 손끝 206 ~ 234 무작위가 이 보정을 우연히 메우고 있었음
    #   (잔차 RL 이 찾은 '누운 둥근 물건 10 mm 더 깊게' 도 같은 것). 옛 기록: 빼빼로 flat 1/10 (손끝 234 시절)
    tip_compensation: str = "open"
    open_margin_mm: float = 20.0         # 벌림 = DB 크기로 정한 쥐는 폭 + 이 값 (계획 open_margin_mm)
    max_open_mm: float = 110.0           # 실물 RG2 최대 (사용자). 시뮬 링크는 106.4 mm 가 한계
    # 12-02 09시 사용자 결정: 규칙은 팀원 방식 그대로 (계획 grasp.py: grasp_z = 작업대 + DB 높이 − min(20, 0.6 h))
    height_source: str = "db"            # db = 판단한 자세의 DB 높이 / measured = 카메라로 잰 윗면
    # 12-02 10시 사용자 결정: 팀원 방식 위에 물리적으로 맞는 규칙만 다시 켬 (팀원 방식 그대로는 28 %, 시간 초과 64)
    lying_round_center: bool = True      # 누운 다이제 · 초코픽을 중심 높이로 (윗면 − 20 mm 는 둥근 면을 비스듬히 쥠)
    lying_hex_tilt: bool = False         # 누운 초코비 +30° (평평한 면 쥐기, 시험 8/8). 초코비를 다시 넣을 때 켬
    # 기준선 v1.4 (12-02 21시, 사용자 OK): 기울여 잡는 물건은 시작 자세를 0° 로 두고 그 자리에서 잰 중심으로 잠근 뒤 기울임.
    # 왜: 기울인 뒤 재면 손목 카메라가 육각 옆면을 더 봐서 중심이 닫는 방향 − 쪽으로 밀림 (잠금 오차 실패 −16 ~ −3 mm,
    # 성공 −2.7 ~ +4.3, 30판). 누운 초코비 30판 짝 비교 12 → 23 성공 (p 0.003, 맥 작업기록 2134)
    lock_before_tilt: bool = True
    # 닫을 목표 = 쥐는 높이의 모양별 폭 − 이 값 (robot.yaml grip_squeeze_mm 2: 실물 5 mm 에서 오레오 찌그러짐).
    # 6 mm 로 하면 시간 초과가 줄었지만 (52 → 64 %) 실물 찌그러짐 위험 → 2 mm 로 두고, 대신 실물처럼
    # 닫기가 끝나면 잡힘 신호와 상관없이 들어 봄 (robot.yaml grip_check_mode: warn) (12-02 사용자 결정)
    close_squeeze_mm: float = 2.0


@dataclass(frozen=True)
class Curriculum:
    """학습 중 최근 window 판 성공률이 promote_success 를 넘으면 시작 높이를 한 단계 올린다."""

    window: int = 100
    promote_success: float = 0.6


@dataclass(frozen=True)
class StepLimits:
    """정책 한 스텝(step_s) 에 바꿀 수 있는 양. 이동은 그리퍼 기준: 옆 = 손가락 닫힘 방향, 축 = 그와 수직인 수평.

    0 인 칸은 행동 칸은 있지만 반영하지 않음 (칸 수를 그대로 둬야 나중에 켜고 --resume 가능).
    """

    move_m: float = 0.015                # 옆 · z
    along_m: float = 0.0                 # 축 방향: 1단계 끔 (시작 자세가 물건 가운데)
    yaw_rad: float = 0.0                 # 1단계 끔. 켤 때 제안 np.radians(2.0)
    tilt_rad: float = np.radians(3.0)     # 10° 는 손끝 기준 회전이라 플랜지가 휘둘려 손목 힘 70 N (12-01)
    max_tilt_rad: float = np.radians(35.0)   # 닫힘 방향을 위아래로 기울이는 최대 각 (눕힌 초코비: 30° 면 잡기)


@dataclass(frozen=True)
class Fence:
    """시작 자세 기준 정책이 갈 수 있는 범위 (1차에서 yaw 200° 돌림 · 닿지 않는 곳으로 감 → 막음)."""

    side_m: float = 0.03                 # 닫힘 방향 ±
    along_m: float = 0.02                # 축 방향 ± (along_m 을 켰을 때)
    above_start_m: float = 0.0           # 시작 높이보다 위로는 못 감
    yaw_rad: float = np.radians(15.0)    # 규칙이 맞춘 yaw 기준 ± (yaw 를 켰을 때)


@dataclass(frozen=True)
class Safety:
    """정책 값과 상관없이 규칙이 지키는 한도 (실물 dsr_safe · ikin 확인과 같은 역할)."""

    wrist_force_n: float = 30.0          # 두산 F_max 역할 [추정]
    ik_position_m: float = 0.002         # IK 로 이만큼 못 맞추면 그 이동은 하지 않음
    ik_rotation_rad: float = np.radians(1.0)
    unreachable_limit: int = 5           # 연속으로 못 가면 종료
    tip_above_table_m: float = 0.003     # 손끝이 작업대보다 이만큼 위 (robot.yaml z_above_table_min_mm, 벌린 폭 보정 포함)
    region_margin_m: float = 0.05        # 놓는 범위 밖으로 이만큼까지만 나갈 수 있음
    max_tcp_z_m: float = 0.32            # 관찰 자세보다 조금 위까지


@dataclass(frozen=True)
class ApproachRewards:
    """[제안] 팀원이 compute_reward 를 바꾸면 이 값도 같이 본다."""

    progress_per_m: float = 5.0          # 손끝이 물건에 가장 가까웠던 거리를 줄인 만큼만 (맴돌거나 멀어지면 0)
    gripped: float = 1.0                 # 처음 잡힘 (들기 결과와 상관없이)
    lift_hold: float = 3.0               # 들고 유지 · 옮겨 보기까지 안 떨어뜨림 (불안정이어도 받음)
    success: float = 10.0                # + 손안 자세가 그대로 (기울기 ≤ 5°, 미끄러짐 ≤ 3 mm)
    # 일찍 끝나는 실패: 1차에서 −2 ~ −3 이 버티기(스텝 벌점 누적)보다 덜 손해라 일부러 끝냄 → −5
    knocked: float = -5.0                # 잡기 전에 물건을 밀거나 넘어뜨림
    wrist_force: float = -5.0            # 손목 힘 한도 초과 (부딪힘)
    unreachable_end: float = -5.0        # IK 로 못 가는 이동이 연속 unreachable_limit 번
    dropped: float = -3.0
    missed: float = -5.0                 # 안 닿고 닫음 → 들어 보니 없음. 시간 초과(PPO −3) 보다 나쁘게: 공중 닫기로 빨리 끝내기 꼼수 막기
    unreachable_step: float = -0.1
    per_step: float = -0.01
    per_newton: float = -0.1             # 끝날 때 한 번, 쥐는 힘 (N) 당
    time_limit: float = 0.0              # 시간 초과 (max_steps). ppo_config 는 −3: 기울이고 버티기 꼼수 막기


@dataclass(frozen=True)
class ApproachRandomization:
    size_ratio: float = 0.03             # 상자 · 원기둥 개체차
    mass_ratio: float = 0.20
    rg2_force_ratio: float = 0.15        # 실제 힘 / 설정 힘
    camera_shift_mm: float = 5.0         # Hand-Eye 보정 오차 [추정, 실측 안 함]
    camera_turn_deg: float = 1.0
    wrist_force_offset_n: float = 2.0    # 두산 손목 힘 (관절 토크 추정) 오프셋 · 잡음 [추정]
    wrist_force_noise_n: float = 1.0
    rolling_friction_m: tuple[float, float] = (0.002, 0.005)   # 둥근 물건 구름 마찰 [추정]
    # 물건 비틀림 마찰 (m). 원래 environment.py 임시값 0.02 고정 → 실물 모름이라 범위로 (사용자 12-02, 맥 제안)
    torsional_friction_m: tuple[float, float] = (0.005, 0.02)
    # 닫힌 손끝 길이 (장착면 → 손끝). 실물 값 모름: TP TCP 206 · 자 215 ~ 220 · 시뮬 원래 모델 234 mm
    # (12-02 사용자 결정: 모르는 값은 무작위화, 실측하면 범위를 좁힘). 규칙 · 정책은 이 값을 모름 (TCP 206 기준)
    # 12-02 17:12 206 ~ 234 → 206 ± 3 (사용자 결정): RG2 손끝 공식 기준값 206 + 실물이 마이쮸(높이 10 mm, 손끝
    #   작업대 위 약 4 mm)를 잡음 → 실제 손끝이 215 면 작업대에 막혔을 것 [추론]. 시뮬 206 고정 27/30 · 206 ~ 234 9/30.
    #   TP 로 손끝을 작업대에 대고 Z 를 읽어 확인 예정 (손끝 = TCP Z − 작업대 34.5 + 206)
    tip_length_m: tuple[float, float] = (0.203, 0.209)
    region_inset_m: float = 0.03         # 놓는 범위 가장자리에서 이만큼 안쪽에만 놓음
    # 다시 놓기 상한. v1.5 까지 30 (다시 놓기가 드묾: 7종 300판 중 4판). v1.6 은 잘린 배치도 버려 세운 오레오가
    # 평균 5.4번 · 3종 seed 100046 은 30번 중 29번 잘려 실패 [확인됨 12-02 23:20] → 100 (사용자 OK). 7종 v1.6 결과는 그대로
    place_attempts: int = 100
    # 기준선 v1.6 (12-02 22:50, 사용자 OK): 관찰 자세 화면에 물건이 다 보이는 배치만 씀 (가장자리에 닿으면 다시 놓음).
    # 실물은 사람이 잘 보이게 놓고 잘린 경우는 만들지 않음 (사용자). v1.5 7종 300판 중 162판이 화면 아래 끝에서
    # 잘려 잰 중심 오차가 14.6 mm (안 잘림 6.4) [확인됨, 맥_작업기록 22:46]. 접근 중 다시 잴 때의 잘림은 실물도 같아 그대로 둠
    require_full_view: bool = True


@dataclass(frozen=True)
class ApproachConfig:
    step_s: float = 0.1
    control_dt: float = 0.02
    max_steps: int = 80
    refresh_every: int = 3               # 이 스텝마다 손목 카메라로 다시 잼 (가까울수록 정확)
    settle_s: float = 0.3                # 물건을 놓은 뒤 안정 (최소)
    # 멈춘 뒤 시작 (실물도 사람이 놓고 멈춘 뒤 인식): settle_max_s 안에 이 속도 아래로 안 내려가면 다시 놓음
    settle_max_s: float = 2.0
    still_speed_m_s: float = 0.002
    still_turn_rad_s: float = 0.02
    lift_m: float = 0.05
    hold_s: float = 2.0                  # 50 mm 들고 유지 (12-01 사용자 결정)
    held_rise_ratio: float = 0.6
    # 옮겨 보기: 상자로 옮기듯 옆으로 이동 + 회전 (가만히 들 때보다 불안정한 파지가 잘 드러남) [제안]
    transport_m: float = 0.10
    transport_yaw_rad: float = np.radians(30.0)
    transport_s: float = 1.0             # 100 mm/s (실물 movel 50 mm/s, 거점 이동은 movejx 로 더 빠름)
    # 손안 자세 검사: 잡은 직후와 비교. 넘으면 "불안정" (놓기 기준 5 mm · 5° 와 맞춤)
    unstable_tilt_deg: float = 5.0
    unstable_slip_m: float = 0.003
    # 흔들기 (사용자 12-01 23시): 옮겨 본 뒤 위아래 ±15 mm · 1.5 Hz · 3번 (최대 가속도 약 1.3 m/s², 빠른 movel 정도)
    # 약하게 쥐기(힘 벌점 때문에 최소 힘으로 간신히 들기) 를 드러냄. 손안 자세 검사는 흔든 뒤에 함
    shake_amplitude_m: float = 0.015
    shake_raise_m: float = 0.03          # 흔들기 전에 더 올림: 미끄러진 물건이 아래로 흔들 때 작업대에 부딪혀 손목 힘 72 N (12-01)
    shake_hz: float = 1.5
    shake_cycles: int = 3
    knock_move_m: float = 0.02           # 잡기 전 물건이 이만큼 움직이면 "밀었음"
    knock_turn_deg: float = 15.0
    reach_margin_m: float = 0.03         # robot.yaml approach.reach_margin_mm
    approach_clearance_m: float = 0.03   # 도달 가능 판단: 물건 윗면 + 이 높이까지 TCP 가 닿아야 놓음
    products: tuple[str, ...] = STAGE1_PRODUCTS
    start: StartPose = field(default_factory=StartPose)
    grip: GripSetting = field(default_factory=GripSetting)
    limits: StepLimits = field(default_factory=StepLimits)
    fence: Fence = field(default_factory=Fence)
    safety: Safety = field(default_factory=Safety)
    rewards: ApproachRewards = field(default_factory=ApproachRewards)
    randomization: ApproachRandomization | None = field(default_factory=ApproachRandomization)
    camera_noise: CameraNoise = field(default_factory=CameraNoise)


@dataclass(frozen=True)
class ResidualRanges:
    """잔차 RL 행동(−1 ~ 1) → 규칙 목표 보정. 행동 0 = 규칙 그대로. [제안]"""

    # 행동 +1 일 때 더 깊게. 1차 0.010 → 2차 0.020 (인수인계 2차 설계, 사용자 12-02 23:40 OK):
    # 세운 다이제 미끄러짐 = 키 큰 통을 윗면 20 mm 아래에서 쥐어 돌아감 [추정] → 더 깊게 쥘 여지. 작업대 제약은 approach_rule
    deeper_m: float = 0.020
    shallower_m: float = 0.005           # 행동 −1 일 때 더 얕게
    side_m: float = 0.005
    tilt_rad: float = np.radians(10.0)
    force_ratio_span: float = 0.3        # 힘 비율 = 기본(실물 설정 힘, 없으면 0.7) ± 0.3, 0 ~ 1 로 자름


def residual_config() -> ApproachConfig:
    """잔차 RL · 규칙 기준선: 3종, 규칙이 움직이고 정책은 목표값만 보정 (기본 설정 그대로)."""
    return ApproachConfig()


def ppo_config() -> ApproachConfig:
    """일반 PPO (12-02 사용자 결정): 3종, 기울기 끔, 스텝 5 mm, 내려가기 보상 키움, 시간 초과 −3.

    근거: 무작위 정책 60판 단계 0 에서 스텝 15 mm · 3° = 성공 0 · 잡음 2, 스텝 5 mm · 1° = 성공 4 · 잡음 13.
    새벽 1M 정책은 기울기를 최대 35° 로 고정하고 버팀 (시간 초과).
    """
    base = ApproachConfig()
    return replace(base, products=PPO_PRODUCTS,
                   limits=replace(base.limits, move_m=0.005, tilt_rad=0.0),
                   rewards=replace(base.rewards, progress_per_m=30.0, time_limit=-3.0))


SEVEN_PRODUCTS = ("P001", "P002", "P003", "P004", "P005", "P006", "P007")


def residual7_config() -> ApproachConfig:
    """7종 전체 (12-02 사용자: 어느 모양이든 잡기 목표). 누운 초코비는 규칙 +30° 를 켬 (시험 8/8, 12-01)."""
    base = ApproachConfig()
    return replace(base, products=SEVEN_PRODUCTS, grip=replace(base.grip, lying_hex_tilt=True))


PRESETS = {"residual": residual_config, "residual7": residual7_config, "ppo": ppo_config}

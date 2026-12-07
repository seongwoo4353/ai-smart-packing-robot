"""접근 · 파지 RL 환경: 관찰 자세에서 잰 뒤 규칙이 물건 위로 가고, 정책이 스텝마다 조금씩 움직여 물건을 잡는다.

한 에피소드
  1. config.products 중 하나 · 안정 자세 · yaw · 위치(놓는 범위 안, 수직으로 닿는 곳)를 랜덤으로 놓는다
  2. 팔은 관찰 자세(observe_posx), 그리퍼는 열림. 손목 RealSense 로 잰다 (실물 camera_scan 계산)
  3. 규칙: 잰 중심 위 (잰 윗면 + start.above_top_m) 로 가고, yaw 를 잡을 방향(grasp_frame)에 맞춘 뒤 다시 잰다
     다시 잰 윤곽을 믿을 수 있으면(상자 · 크기 일치) yaw 를 다시 맞춘다 (기준선 v1.2)
     기울여 잡는 물건도 시작 자세는 0° — 그 자리에서 잰 값(start_lock)으로 규칙이 잠그고 기울인다 (기준선 v1.4)
  4. 정책이 스텝(0.1 s)마다 옆 · 축 · z · yaw · 기울기 · 그리퍼(열기/닫기) · 힘을 고른다 (0 인 칸은 반영 안 함)
     refresh_every 스텝마다 다시 잰다 (가까울수록 정확, 너무 가까우면 못 잼)
  5. 닫아서 잡히면 규칙이 50 mm 들고 2 초 유지 → 옮겨 보기 → 손안 자세 검사
규칙이 항상 지키는 것: 시작 자세 기준 울타리(fence) · 높이 한도, IK 로 못 가는 곳은 안 감, 손목 힘 한도, 힘 상한.
행동 7칸 (−1 ~ 1): 옆(닫힘 방향) · 축 · dz · dyaw · dtilt · 그리퍼(> 0 닫기) · 힘(3 N ~ 물건 상한)
"""

from __future__ import annotations

from dataclasses import replace
import math

import mujoco
import numpy as np

from robot_control.reach import ArmModel, max_tcp_z_mm

from .approach_config import (FORCE_CEILING_N, ITEM_LIMITS, MIN_FORCE_N, OBSERVE_TCP_M, OBSERVE_YAW_RAD,
                              REGION_CORNERS_MM, ApproachConfig)
from .approach_observation import StepState, observation
from .approach_reward import Events, compute_reward
from .approach_rule import base_force_ratio
from .arm_motion import ArmMover, tool_down_rotation
from .environment import HOME, TABLE_Z
from .grasp_frame import grasp_yaw, trusts_near_yaw
from .grasp_plan import estimate_pose, grasp_depth_m, grasp_tilt_rad, grip_width_at_m, grip_width_m, pose_heights
from .real_grasp import tcp_minus_tip_m
from .real_settings import real_grip_force_n
from .grasp_scene import wrist_force_n
from .multi_item_scene import ItemPhysics, MultiItemScene, orientation_change_deg, world_quat
from .rg2_sim import RG2Params, SimRG2
from .sim_realsense import SimRealSense, random_camera_offset

ACTION_SIZE = 7
REALIGN_MIN_YAW_RAD = math.radians(1.0)   # 이보다 작은 차이는 측정 잡음 수준 → 손목을 돌리지 않음 [추정]
REALIGN_SETTLE_S = 0.5                     # 손목을 돌린 뒤 멈춰 흔들림이 가라앉을 때까지 (12-02 시험 값) [추정]
ARM = ArmModel(shoulder_z_mm=134.5, upper_arm_mm=411.0, forearm_mm=368.0, wrist_to_flange_mm=121.0,
               tcp_length_mm=206.0, margin_mm=30.0)       # robot.yaml robot.arm (reach.py)


class EpisodeEnd(Exception):
    def __init__(self, events: Events):
        super().__init__()
        self.events = events


class ApproachGraspEnv:
    def __init__(self, config: ApproachConfig = ApproachConfig(), seed: int | None = None):
        self.config = config
        self.scene = MultiItemScene()
        self.model = self.scene.model
        self.data = mujoco.MjData(self.model)
        self.camera = SimRealSense(self.model)
        self._rng = np.random.default_rng(seed)
        self.observers: list = []           # 영상 등 (매 제어 주기 호출)
        self.level = self.last_level         # 시작 높이 단계. 평가 · 규칙은 마지막 단계

    @property
    def last_level(self) -> int:
        return len(self.config.start.above_grasp_levels_m) - 1

    def set_level(self, level: int) -> None:
        """커리큘럼: 다음 reset 부터 시작 높이 단계를 바꾼다."""
        self.level = int(np.clip(level, 0, self.last_level))

    # ---- gym 모양 ------------------------------------------------------------------
    def reset(self, seed: int | None = None) -> tuple[np.ndarray, dict]:
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        self._choose_item()
        for _ in range(self._attempts()):
            if self._try_reset():
                return observation(self._state), {"product_id": self.product_id, "pose": self.pose}
        raise RuntimeError("관찰 자세에서 물건을 잴 수 있는 배치를 찾지 못함")

    def step(self, action) -> tuple[np.ndarray, float, bool, bool, dict]:
        action = np.clip(np.asarray(action, dtype=float).reshape(ACTION_SIZE), -1, 1)
        prev = self._state
        self.steps += 1
        try:
            events = self._act(action)
        except EpisodeEnd as end:
            events = end.events
        self._state = self._snapshot()
        truncated = not events.terminated and self.steps >= self.config.max_steps
        if truncated:
            events = replace(events, terminated=True, timed_out=True)
        reward = compute_reward(prev, self._state, events, self.config.rewards)
        info = {"product_id": self.product_id, "pose": self.pose, "seen_pose": self.seen_pose,
                "is_success": events.success,
                "reason": _reason(events, truncated), "hand_change": self.hand_change,
                "force_n": self.force_n, "tilt_deg": math.degrees(self.tilt),
                "first_error_mm": self.first_error_mm, "tip_length_mm": self.scene.tip_length_m * 1000}
        return observation(self._state), reward, events.terminated and not truncated, truncated, info

    def close(self) -> None:
        self.camera.close()

    # ---- reset ---------------------------------------------------------------------
    def _attempts(self) -> int:
        rand = self.config.randomization
        return rand.place_attempts if rand else 5

    def _choose_item(self) -> None:
        """판마다 물건 · 자세를 한 번만 고른다. v1.6 (12-02 22:58, 사용자 OK): 다시 놓기마다 물건까지 다시 뽑으면
        잘 잘리는 물건(오레오)이 덜 나옴 (7종 300판 중 13판, 고르게면 약 43) [확인됨] → 다시 놓을 땐 자리 · 방향 · 물성만."""
        self.product_id = str(self._rng.choice(list(self.config.products)))
        item = self.scene.items[self.product_id]
        self.pose = str(self._rng.choice(list(item.poses)))
        item_limit, real_force = ITEM_LIMITS[self.product_id], real_grip_force_n(item.name)
        # 상한은 실물 설정 힘보다 낮지 않게 (실물에서 그 힘으로 쥐어도 안 찌그러졌으므로), 전체 상한 10 N 안
        cap = max(item_limit.max_force_n, real_force or 0.0)
        self.limit = replace(item_limit, max_force_n=min(cap, FORCE_CEILING_N))
        self.base_force_ratio = base_force_ratio(real_force, self.limit.max_force_n, MIN_FORCE_N)

    def _try_reset(self) -> bool:
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:6] = HOME
        self.data.ctrl[:6] = HOME
        item = self.scene.items[self.product_id]
        physics = self._sample_physics()
        self.scene.set_tip_length(self._sample_tip_length())
        yaw = float(self._rng.uniform(-math.pi, math.pi))
        quat = world_quat(yaw, item.poses[self.pose])
        half = self.scene.half_extents_world(self.product_id, quat, physics.scale)
        xy = self._sample_xy(top_m=2 * half[2])
        self.scene.activate(self.data, self.product_id, physics, xy, yaw, self.pose)
        self._start_robot()
        if not self._settle():
            return False
        if not self._view_allowed():
            return False
        self.start_center, self.start_quat = self.scene.pose_of(self.data, self.product_id)
        self._camera_offset = self._sample_camera_offset()
        self._wrist_offset = self._sample_wrist_offset()
        self.measurement = self._measure()
        if self.measurement is None:
            return False
        self.first_error_mm = math.dist(self.measurement.center_mm, self.start_center[:2] * 1000)
        if not self._go_to_start():
            return False
        self.steps, self.measurement_age, self.unreachable_streak = 0, 0, 0
        self.closest_m = math.inf
        self.closing, self.force_n = False, MIN_FORCE_N
        self.hand_change = (float("nan"), float("nan"))   # 손안 이동 (m) · 회전 (도), 들기 검사 뒤 채움
        self._state = self._snapshot()
        return True

    def _sample_physics(self) -> ItemPhysics:
        rand, item = self.config.randomization, self.scene.items[self.product_id]
        if rand is None:
            return ItemPhysics(1.0, item.mass_kg, float(np.mean(self.limit.friction)))
        return ItemPhysics(1 + self._rng.uniform(-rand.size_ratio, rand.size_ratio),
                           item.mass_kg * (1 + self._rng.uniform(-rand.mass_ratio, rand.mass_ratio)),
                           float(self._rng.uniform(*self.limit.friction)),
                           float(self._rng.uniform(*rand.rolling_friction_m)),
                           float(self._rng.uniform(*rand.torsional_friction_m)))

    def _sample_tip_length(self) -> float:
        rand = self.config.randomization
        return 0.206 if rand is None else float(self._rng.uniform(*rand.tip_length_m))

    def _sample_xy(self, top_m: float) -> tuple[float, float]:
        """놓는 범위 안 + 물건 위(윗면 + 여유)까지 수직 그리퍼로 닿는 곳."""
        inset = self.config.randomization.region_inset_m if self.config.randomization else 0.03
        corners = np.array(REGION_CORNERS_MM) / 1000
        need_z_mm = (TABLE_Z + top_m + self.config.approach_clearance_m) * 1000
        for _ in range(200):
            u, v = self._rng.uniform(inset * 2, 1 - inset * 2, 2)
            near = corners[0] + (corners[3] - corners[0]) * v
            far = corners[1] + (corners[2] - corners[1]) * v
            x, y = near + (far - near) * u
            if need_z_mm <= max_tcp_z_mm(math.hypot(x * 1000, y * 1000), ARM):
                return float(x), float(y)
        raise RuntimeError("닿는 곳을 찾지 못함")

    def _start_robot(self) -> None:
        self.arm = ArmMover(self.model, self.data, self.config.control_dt, settle_s=0.0)
        self.yaw, self.tilt = OBSERVE_YAW_RAD, 0.0
        self.arm.target_rotation = self._rotation()
        self.arm.teleport(np.array(OBSERVE_TCP_M))
        rand = self.config.randomization
        gain = 1.0 if rand is None else 1 + self._rng.uniform(-rand.rg2_force_ratio, rand.rg2_force_ratio)
        self.gripper = SimRG2(self.model, self.data, replace(RG2Params(), force_gain=gain))
        self.gripper.snap_to_width(self.gripper.max_width_mm)
        self.open_width_mm = self.gripper.max_width_mm   # 관찰 자세에서는 다 벌림. 잰 뒤 _go_to_start 가 줄임
        self.arm.tick_hooks = [self._advance_gripper, *self.observers]
        self._force_tare = wrist_force_n(self.model, self.data)

    def _settle(self) -> bool:
        """물건이 멈출 때까지 기다린다 (최대 settle_max_s). 안 멈추면 False → 다시 놓음."""
        cfg = self.config
        self.arm.hold(cfg.settle_s)
        waited = cfg.settle_s
        while not self._item_still():
            if waited >= cfg.settle_max_s:
                return False
            self.arm.hold(cfg.step_s)
            waited += cfg.step_s
        self._force_tare = wrist_force_n(self.model, self.data)
        self.arm.tick_hooks.append(self._watch_wrist_force)
        return True

    def _view_allowed(self) -> bool:
        """관찰 자세에서 물건이 화면에 다 보이는지 (v1.6, ApproachRandomization.require_full_view). 끄면 항상 True."""
        rand = self.config.randomization
        if rand is None or not rand.require_full_view:
            return True
        return self.item_fully_in_view()

    def item_fully_in_view(self) -> bool:
        """잡음 없는 화면에서 물건 화소가 있고 화면 가장자리에 닿지 않음 (잘려 보이면 잰 중심이 치우침)."""
        _, segment = self.camera.capture(self.data)
        mask = np.isin(segment, list(self.scene.item_geoms(self.product_id)))
        touches_edge = mask[0].any() or mask[-1].any() or mask[:, 0].any() or mask[:, -1].any()
        return bool(mask.any() and not touches_edge)

    def _item_still(self) -> bool:
        speed, turn = self.scene.speed_of(self.data, self.product_id)
        return speed < self.config.still_speed_m_s and turn < self.config.still_turn_rad_s

    def _go_to_start(self) -> bool:
        """규칙: 잰 중심 위로 순간 이동 → yaw 를 잡을 방향에 맞춤 → 잠깐 멈춤 → 다시 잼. 못 닿으면 False."""
        m, start = self.measurement, self.config.start
        item = self.scene.items[self.product_id]
        self.start_lock = None
        self.seen_pose = estimate_pose(item, m.top_z_mm / 1000 - TABLE_Z)   # 실물처럼 잰 높이로 자세 판단
        self.seen_pose_index = list(item.poses).index(self.seen_pose)
        top = self.item_top_z(m)
        self.open_width_mm = self._approach_open_width_mm(item)
        self.gripper.snap_to_width(self.open_width_mm)
        grasp_tip_z = top - self.grasp_depth(item, self.seen_pose, top - TABLE_Z)
        start_z = self.tcp_z_for_tip(grasp_tip_z) + start.above_grasp_levels_m[self.level]
        target = np.array([m.center_mm[0] / 1000, m.center_mm[1] / 1000, start_z])
        target = self._clamp_to_workspace(target)
        yaw_noise = math.radians(self._rng.uniform(-start.yaw_noise_deg, start.yaw_noise_deg))
        self.yaw = grasp_yaw(item, self.seen_pose, math.radians(m.yaw_deg), OBSERVE_YAW_RAD) + yaw_noise
        self.tilt = self._start_tilt(item)
        self.arm.target_rotation = self._rotation()
        self.arm.teleport(target)
        if np.linalg.norm(self.arm.tcp() - target) > self.config.safety.ik_position_m:
            return False
        self._force_tare = wrist_force_n(self.model, self.data)
        try:
            self.arm.hold(self.config.step_s)
        except EpisodeEnd:          # 순간 이동 직후 팔이 흔들려 손목 힘 한도를 넘음 (12-01 2차 학습 첫 시작에서 발생)
            return False            # → 이 배치는 버리고 다시 놓음
        self._force_tare = wrist_force_n(self.model, self.data)
        self.start_tcp, self.start_yaw = self.arm.tcp().copy(), self.yaw
        self._refresh_measurement()
        reached = self._realign_yaw_to_near_measurement()
        self.start_lock = self._start_lock(item)
        return reached

    def _start_tilt(self, item) -> float:
        """시작 자세 기울기. v1.4: 기울여 잡는 물건도 0° 에서 재고 규칙이 기울임 (GripSetting.lock_before_tilt).

        기울기 칸이 꺼진 설정(ppo) 은 스스로 못 기울이므로 예전처럼 규칙표 기울기로 시작한다.
        """
        if self.config.grip.lock_before_tilt and self.config.limits.tilt_rad > 0:
            return 0.0
        return self.grasp_tilt(item, self.seen_pose)   # 규칙표 기울기로 시작 (정책은 기울기 칸이 꺼져도 됨)

    def _start_lock(self, item):
        """0° 시작 자세에서 잰 값 (규칙이 처음부터 이 값으로 잠금). 기울이지 않는 물건 · 못 잰 경우는 None (규칙이 내려가며 잠금)."""
        flat_start = self.tilt == 0.0 and self.grasp_tilt(item, self.seen_pose) != 0.0
        return self.measurement if flat_start and self.measurement_age == 0 else None

    def _realign_yaw_to_near_measurement(self) -> bool:
        """시작 자세에서 다시 잰 윤곽을 믿을 수 있으면 잡는 yaw 를 다시 맞춘다 (기준선 v1.2, 실물 vision_refine 과 같은 생각).

        왜: 처음 관찰 자세에서 세운 오레오는 윗면 반쪽만 보여 yaw 가 45° 틀림 → 모서리를 쥐어 떨어뜨림 · 시간 초과
        (12-02 맥 30판 중 9판). 시작 자세에서 다시 잰 값은 맞음. 언제 믿는지는 grasp_frame.trusts_near_yaw.
        못 가면(손목 힘 한도) False → 이 배치는 버리고 다시 놓음.
        """
        item = self.scene.items[self.product_id]
        near = self.measurement
        if self.measurement_age > 0 or not trusts_near_yaw(item, self.seen_pose, near.size_mm):
            return True                     # 다시 못 쟀거나 믿을 수 없음 → 처음 yaw 그대로 (v1.1 과 같음)
        new_yaw = grasp_yaw(item, self.seen_pose, math.radians(near.yaw_deg), self.yaw)
        if abs(new_yaw - self.yaw) <= REALIGN_MIN_YAW_RAD:
            return True
        self.yaw = new_yaw
        self.arm.target_rotation = self._rotation()
        try:
            self.arm.hold(REALIGN_SETTLE_S)
        except EpisodeEnd:
            return False
        self.start_tcp, self.start_yaw = self.arm.tcp().copy(), self.yaw
        self._refresh_measurement()
        return True

    def tcp_z_for_tip(self, tip_z: float) -> float:
        """손끝을 tip_z 에 두는 TCP 높이. 팀 방식(none) 은 보정 없음, open 은 robot.yaml 벌린 폭 보정."""
        if self.config.grip.tip_compensation == "open":
            return tip_z + tcp_minus_tip_m(self.open_width_mm)
        return tip_z

    def _approach_open_width_mm(self, item) -> float:
        """벌림 = DB 크기로 정한 쥐는 폭 + 여유 (최대 벌림까지). 판단한 자세 기준."""
        grip = self.config.grip
        width = grip_width_m(item, self.seen_pose) * 1000 + grip.open_margin_mm
        return min(width, grip.max_open_mm, self.gripper.max_width_mm)

    def item_top_z(self, measurement) -> float:
        """물건 윗면 z (m). 팀 방식(db) = 작업대 + 판단한 자세의 DB 높이, measured = 카메라로 잰 윗면."""
        if self.config.grip.height_source == "db":
            return TABLE_Z + pose_heights(self.scene.items[self.product_id])[self.seen_pose]
        return measurement.top_z_mm / 1000

    def grasp_depth(self, item, pose: str, height_m: float) -> float:
        """윗면에서 쥐는 높이까지 깊이 (grasp_plan, 규칙 · 시작 자세 · 보상이 같이 씀)."""
        start = self.config.start
        return grasp_depth_m(item, pose, height_m, start.grasp_depth_max_m, start.grasp_depth_ratio,
                             self.config.grip.lying_round_center)

    def grasp_tilt(self, item, pose: str) -> float:
        return grasp_tilt_rad(item, pose, self.config.grip.lying_hex_tilt)

    def _sample_camera_offset(self) -> np.ndarray | None:
        rand = self.config.randomization
        return None if rand is None else random_camera_offset(self._rng, rand.camera_shift_mm, rand.camera_turn_deg)

    def _sample_wrist_offset(self) -> np.ndarray:
        rand = self.config.randomization
        return np.zeros(3) if rand is None else self._rng.uniform(-rand.wrist_force_offset_n,
                                                                  rand.wrist_force_offset_n, 3)

    # ---- step ----------------------------------------------------------------------
    def _act(self, action: np.ndarray) -> Events:
        unreachable = not self._move(action[:5])
        self._grip(action[5], action[6])
        if self.steps % self.config.refresh_every == 0:
            self._refresh_measurement()
        else:
            self.measurement_age += 1
        if self._knocked():
            return Events(knocked=True, terminated=True)
        if self.closing and self.gripper.settled():     # 실물 grip_check_mode: warn — 잡힘 신호를 기다리지 않고 들어 봄
            return self._lift_test()
        if unreachable:
            self.unreachable_streak += 1
            if self.unreachable_streak >= self.config.safety.unreachable_limit:
                return Events(unreachable=True, terminated=True)
        else:
            self.unreachable_streak = 0
        return Events(unreachable=unreachable)

    def _move(self, delta: np.ndarray) -> bool:
        """옆 · 축 · z · yaw · 기울기만큼 움직인다. 울타리로 자르고, IK 로 못 가면 제자리에 머문다."""
        limits = self.config.limits
        target = self._clamp_to_workspace(self._fenced_target(delta[:3]))
        yaw = self.start_yaw + float(np.clip(self.yaw - self.start_yaw + delta[3] * limits.yaw_rad,
                                             -self.config.fence.yaw_rad, self.config.fence.yaw_rad))
        tilt = float(np.clip(self.tilt + delta[4] * limits.tilt_rad, -limits.max_tilt_rad, limits.max_tilt_rad))
        self.arm.target_rotation = self._rotation(yaw, tilt)
        position_error, rotation_error = self.arm.ik_error(target)
        safety = self.config.safety
        if position_error > safety.ik_position_m or rotation_error > safety.ik_rotation_rad:
            self.arm.target_rotation = self._rotation()
            self.arm.hold(self.config.step_s)
            return False
        self.yaw, self.tilt = yaw, tilt
        self.arm.move_linear_for(target, self.config.step_s)
        return True

    def _fenced_target(self, delta: np.ndarray) -> np.ndarray:
        """시작 자세 기준 그리퍼 축(옆 = 닫힘 방향, 축 = 그와 수직인 수평)으로 움직인 목표 TCP."""
        limits, fence = self.config.limits, self.config.fence
        side_axis = np.array([math.cos(self.start_yaw), math.sin(self.start_yaw), 0.0])
        along_axis = np.array([-side_axis[1], side_axis[0], 0.0])
        offset = self.arm.tcp() - self.start_tcp
        side = np.clip(offset @ side_axis + delta[0] * limits.move_m, -fence.side_m, fence.side_m)
        along = np.clip(offset @ along_axis + delta[1] * limits.along_m, -fence.along_m, fence.along_m)
        z = min(self.arm.tcp()[2] + delta[2] * limits.move_m, self.start_tcp[2] + fence.above_start_m)
        return np.array([*(self.start_tcp[:2] + side * side_axis[:2] + along * along_axis[:2]), z])

    def _grip(self, close_value: float, force_value: float) -> None:
        force = MIN_FORCE_N + (force_value + 1) / 2 * (self.limit.max_force_n - MIN_FORCE_N)
        if close_value > 0:
            if not self.closing or abs(force - self.force_n) > 0.5:
                self.force_n, self.closing = force, True
                self.gripper.command(self._close_width_mm(), self.force_n)
        elif self.closing:
            self.closing = False
            self.gripper.command(self.open_width_mm, self.force_n)

    def _close_width_mm(self) -> float:
        """닫을 목표 폭 = 쥐는 높이의 모양별 폭 − squeeze (robot.yaml). 힘 제한에서 멈추면 잡힘."""
        item = self.scene.items[self.product_id]
        height = self.item_top_z(self.measurement) - TABLE_Z
        depth = self.grasp_depth(item, self.seen_pose, height)
        tilted = self.grasp_tilt(item, self.seen_pose) != 0.0
        width = grip_width_at_m(item, self.seen_pose, height, depth, tilted) * 1000 - self.config.grip.close_squeeze_mm
        return float(np.clip(width, 0.0, self.gripper.max_width_mm))

    def _lift_test(self) -> Events:
        """들기 → 유지 → 옮겨 보기 → 흔들기 → 손안 자세 검사 (모두 규칙)."""
        cfg = self.config
        touching = self.scene.fingers_touch(self.data, self.product_id)
        grip_pose = self._item_in_hand()
        item_z0 = self.scene.pose_of(self.data, self.product_id)[0][2]
        self.arm.move_linear(self.arm.tcp() + np.array([0, 0, cfg.lift_m]), 0.05)
        self.arm.hold(cfg.hold_s)
        self._transport()
        self._shake()
        rise = self.scene.pose_of(self.data, self.product_id)[0][2] - item_z0
        held = rise >= cfg.held_rise_ratio * cfg.lift_m and self.scene.fingers_touch(self.data, self.product_id)
        if not held:      # 잡힘 신호가 아니라 실제로 들렸는지로 판정 (신호는 폭이 목표 근처면 안 켜짐)
            return Events(gripped=touching, dropped=touching, missed=not touching, terminated=True)
        slip_m, tilt_deg = _pose_change(grip_pose, self._item_in_hand())
        self.hand_change = (slip_m, tilt_deg)
        if slip_m > cfg.unstable_slip_m or tilt_deg > cfg.unstable_tilt_deg:
            return Events(gripped=True, lifted=True, unstable=True, terminated=True)
        return Events(gripped=True, lifted=True, success=True, terminated=True)

    def _transport(self) -> None:
        """상자로 옮기듯 옆(+y, 못 가면 −y)으로 이동하며 yaw 를 돌린다."""
        cfg = self.config
        self.arm.target_rotation = self._rotation(self.yaw + cfg.transport_yaw_rad)
        for side in (1.0, -1.0):
            target = self.arm.tcp() + np.array([0.0, side * cfg.transport_m, 0.0])
            position_error, rotation_error = self.arm.ik_error(target)
            if position_error <= cfg.safety.ik_position_m and rotation_error <= cfg.safety.ik_rotation_rad:
                self.arm.move_linear_for(target, cfg.transport_s)
                return
        self.arm.target_rotation = self._rotation()

    def _shake(self) -> None:
        """위아래로 사인파 흔들기 (제어 주기마다 목표 높이를 바꿈)."""
        cfg = self.config
        center = self.arm.tcp() + np.array([0.0, 0.0, cfg.shake_raise_m])
        self.arm.move_linear_for(center, 0.3)
        ticks = round(cfg.shake_cycles / cfg.shake_hz / cfg.control_dt)
        for tick in range(1, ticks + 1):
            phase = 2 * math.pi * cfg.shake_hz * tick * cfg.control_dt
            self.arm.move_linear_for(center + np.array([0.0, 0.0, cfg.shake_amplitude_m * math.sin(phase)]),
                                     cfg.control_dt)
        self.arm.hold(0.2)

    def _item_in_hand(self) -> np.ndarray:
        """물건 자세를 손목(link_6) 좌표로 (4×4). 잡은 뒤 이 값이 변하면 손안에서 움직인 것."""
        link = self.model.body("link_6").id
        hand, item = np.eye(4), np.eye(4)
        hand[:3, :3], hand[:3, 3] = self.data.xmat[link].reshape(3, 3), self.data.xpos[link]
        center, quat = self.scene.pose_of(self.data, self.product_id)
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, quat)
        item[:3, :3], item[:3, 3] = rotation.reshape(3, 3), center
        return np.linalg.inv(hand) @ item

    def _refresh_measurement(self) -> None:
        measured = self._measure()
        if measured is None:
            self.measurement_age += 1
        else:
            self.measurement, self.measurement_age = measured, 0

    def _measure(self):
        noise = self.config.camera_noise
        return self.camera.measure(self.data, self.scene.item_geoms(self.product_id), self._rng,
                                   noise, self._camera_offset)

    def _knocked(self) -> bool:
        """잡기 전에 물건이 움직였는지. 손끝이 물건을 쥐는 중이면 움직여도 봐줌.

        예전엔 "닫는 중" 이면 무조건 건너뜀 → 공중에서 닫은 채 휘저어 밀어도 벌점이 없는 꼼수 (12-01 22:50 발견).
        """
        if self.closing and self.scene.fingers_touch(self.data, self.product_id):
            return False
        center, quat = self.scene.pose_of(self.data, self.product_id)
        moved = float(np.linalg.norm((center - self.start_center)[:2]))
        return (moved > self.config.knock_move_m
                or orientation_change_deg(self.start_quat, quat) > self.config.knock_turn_deg)

    # ---- 도우미 ----------------------------------------------------------------------
    def _rotation(self, yaw: float | None = None, tilt: float | None = None) -> np.ndarray:
        """공구 아래 방향 + yaw(손가락 닫힘 방향) + 기울기(닫힘 방향과 수직인 공구 y 축 회전)."""
        yaw = self.yaw if yaw is None else yaw
        tilt = self.tilt if tilt is None else tilt
        c, s = math.cos(tilt), math.sin(tilt)
        return tool_down_rotation(yaw) @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

    def _clamp_to_workspace(self, xyz: np.ndarray) -> np.ndarray:
        safety = self.config.safety
        corners = np.array(REGION_CORNERS_MM) / 1000
        low = corners.min(axis=0) - safety.region_margin_m
        high = corners.max(axis=0) + safety.region_margin_m
        lowest_tcp = self.tcp_z_for_tip(TABLE_Z + safety.tip_above_table_m)   # 실물처럼 손끝 기준 3 mm
        z = np.clip(xyz[2], lowest_tcp, safety.max_tcp_z_m)
        return np.array([*np.clip(xyz[:2], low, high), z])

    def _advance_gripper(self, dt: float) -> None:
        self.data.ctrl[self.model.actuator("rg2").id] = self.gripper.advance(dt)

    def _watch_wrist_force(self, _dt: float) -> None:
        if np.linalg.norm(wrist_force_n(self.model, self.data) - self._force_tare) > self.config.safety.wrist_force_n:
            raise EpisodeEnd(Events(wrist_force=True, terminated=True))

    def _noisy_wrist_force(self) -> np.ndarray:
        rand = self.config.randomization
        force = wrist_force_n(self.model, self.data) - self._force_tare + self._wrist_offset
        if rand is not None:
            force = force + self._rng.normal(0.0, rand.wrist_force_noise_n, 3)
        return force

    def _snapshot(self) -> StepState:
        item = self.scene.items[self.product_id]
        center, quat = self.scene.pose_of(self.data, self.product_id)
        top = center[2] + self.scene.half_extents_world(self.product_id, quat)[2]
        depth = self.grasp_depth(item, self.pose, top - TABLE_Z)       # 보상용이라 실제 자세 · 높이
        target = np.array([center[0], center[1], self.tcp_z_for_tip(max(center[2], top - depth))])
        self.closest_m = min(self.closest_m, float(np.linalg.norm(self.arm.tcp() - target)))
        return StepState(
            product_id=self.product_id, pose_index=self.seen_pose_index, size_m=item.size_m,
            mass_kg=item.mass_kg, max_force_n=self.limit.max_force_n, measurement=self.measurement,
            measurement_age=self.measurement_age, tcp_m=self.arm.tcp().copy(), tcp_yaw_rad=self.yaw,
            tilt_rad=self.tilt, max_tilt_rad=self.config.limits.max_tilt_rad,
            gripper_width_mm=self.gripper.width_mm(), gripped=self.gripper.gripped(),
            wrist_force_n=self._noisy_wrist_force(), force_setting_n=self.force_n,
            step_fraction=self.steps / self.config.max_steps,
            true_item_center_m=center, true_grasp_target_m=target, closest_m=self.closest_m)


def _pose_change(before: np.ndarray, after: np.ndarray) -> tuple[float, float]:
    """두 손안 자세 사이 이동 거리(m) · 회전 각도(도)."""
    delta = np.linalg.inv(before) @ after
    angle = math.degrees(math.acos(np.clip((np.trace(delta[:3, :3]) - 1) / 2, -1.0, 1.0)))
    return float(np.linalg.norm(delta[:3, 3])), angle


def _reason(events: Events, truncated: bool) -> str:
    for name in ("success", "unstable", "dropped", "missed", "knocked", "wrist_force", "unreachable"):
        if getattr(events, name) and (name != "unreachable" or events.terminated):
            return name
    return "time_limit" if truncated else ""

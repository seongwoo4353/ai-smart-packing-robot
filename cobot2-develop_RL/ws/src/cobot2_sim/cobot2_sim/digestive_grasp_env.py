"""서 있는 다이제(P004) 하나를 잡는 RL 환경 (12-01 설계, "진행하고 수정").

한 에피소드:
  reset  다이제 위 +30 mm (손끝 기준), 그리퍼 최대 열림
  결정 1 (step, 단계 0)  깊이 · 목표 닫힘 폭 · 힘 → 내려가기 → 닫기 → (잡혔으면) 5 mm 시험 들기
  결정 2 (step, 단계 1)  다시 잡기 / 유지 / 힘 +5 N
  나머지 규칙  50 mm 들기 → 2 초 유지 → 원래 높이 + 1.5 mm 로 내리기 → 조금 열기 → 빠지기 → 서 있는지 판정

행동은 항상 3개 값 [-1, 1]. 단계 1 에서는 첫 값만 쓴다.
gymnasium 없이 같은 모양(reset → obs, info / step → obs, reward, terminated, truncated, info)으로 만든다.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Callable

import mujoco
import numpy as np

from .arm_motion import ArmMover
from .environment import HOME, TABLE_Z
from .grasp_scene import (ItemActual, apply_item, build_model, item_pose, place_item,
                          tip_bottom_table, wrist_force_n)
from .rg2_sim import RG2Params, SimRG2, width_table

DECIDE_GRASP, DECIDE_AFTER_TEST = 0, 1
REGRASP, KEEP, MORE_FORCE = "regrasp", "keep", "more_force"
OBS_SIZE = 9


@dataclass(frozen=True)
class Rewards:
    success: float = 10.0
    test_hold: float = 1.0
    lift_hold: float = 3.0
    drop: float = -5.0
    topple: float = -5.0
    force_limit: float = -3.0
    per_newton: float = -0.05
    regrasp: float = -0.5


@dataclass(frozen=True)
class Randomization:
    size_ratio: float = 0.03
    mass_ratio: float = 0.20
    friction: tuple[float, float] = (0.4, 1.0)
    position_m: float = 0.005
    force_ratio: float = 0.15


@dataclass(frozen=True)
class Waits:
    """동작 사이 기다리는 시간(s). 12-01 사용자: 50 mm 들고 유지(GraspConfig.hold_s)만 그대로, 나머지는 조금 줄임."""

    start: float = 0.2          # reset 뒤 안정 (이전 0.3)
    after_move: float = 0.1     # 직선 이동이 끝난 뒤 (이전 0.2)
    after_close: float = 0.1    # 닫은 뒤 (이전 0.2)
    test_lift: float = 0.2      # 5 mm 시험 들고 (이전 0.3)
    before_regrasp: float = 0.3  # 다시 잡기 전 열고 (이전 0.5)
    after_release: float = 0.3  # 놓은 뒤 (이전 0.5)
    before_judge: float = 0.3   # 빠진 뒤 서 있는지 판정 전 (이전 0.5)


@dataclass(frozen=True)
class GraspConfig:
    item_xy_m: tuple[float, float] = (0.40, 0.0)   # 홈 TCP (368, 6) mm 근처, 계산된 위치라고 가정
    approach_m: float = 0.030
    test_lift_m: float = 0.005
    lift_m: float = 0.050
    hold_s: float = 2.0
    place_clear_m: float = 0.0015
    release_open_mm: float = 10.0
    retreat_m: float = 0.030
    depth_ratio: tuple[float, float] = (0.3, 0.7)
    width_offset_mm: tuple[float, float] = (-6.0, 0.0)
    force_n: tuple[float, float] = (3.0, 40.0)
    force_step_n: float = 5.0
    table_margin_m: float = 0.005
    max_regrasps: int = 2
    time_limit_s: float = 30.0
    wrist_force_limit_n: float = 30.0   # 두산 F_max 역할 [추정, 실물 설정 확인 필요]
    speed_m_s: float = 0.10
    control_dt: float = 0.02
    close_timeout_s: float = 2.0
    held_rise_ratio: float = 0.6        # TCP 가 올라간 만큼의 60 % 이상 물체가 따라오면 "들림"
    upright_tilt_deg: float = 10.0
    topple_tilt_deg: float = 30.0
    waits: Waits = field(default_factory=Waits)
    rewards: Rewards = field(default_factory=Rewards)
    randomization: Randomization | None = field(default_factory=Randomization)


class EpisodeEnd(Exception):
    """에피소드를 끝내는 사건 (떨어뜨림 · 힘 초과 등)."""

    def __init__(self, reason: str, reward: float):
        super().__init__(reason)
        self.reason, self.reward = reason, reward


class DigestiveGraspEnv:
    """정책 입력은 실물에서도 얻을 수 있는 값만 (DB 값 · TCP · RG2 레지스터 · 손목 힘)."""

    def __init__(self, config: GraspConfig = GraspConfig()):
        self.config = config
        self.model, self.spec = build_model()
        self.data = mujoco.MjData(self.model)
        self._angles, self._widths = width_table(self.model)
        self._tip_offsets = tip_bottom_table(self.model, self._angles)
        self._rng = np.random.default_rng()
        self.observers: list[Callable[[float], None]] = []   # 매 제어 주기 호출 (영상 · 뷰어)

    # ---- 공개 API ------------------------------------------------------------------
    def reset(self, seed: int | None = None) -> tuple[np.ndarray, dict]:
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        self.actual = self._sample_item()
        apply_item(self.model, self.actual)
        mujoco.mj_resetData(self.model, self.data)
        self._set_home()
        place_item(self.model, self.data, self._item_xy(), self.actual.height_m)
        self.arm = ArmMover(self.model, self.data, self.config.control_dt,
                            settle_s=self.config.waits.after_move)
        self.gripper = SimRG2(self.model, self.data, self._gripper_params())
        self.gripper.snap_to_width(self.gripper.max_width_mm)
        self.arm.teleport(self._start_tcp())
        self.arm.tick_hooks = [self._advance_gripper]
        self.arm.hold(self.config.waits.start)
        self._reset_episode_state()
        self.arm.tick_hooks.append(self._watch_wrist_force)
        self.arm.tick_hooks.extend(self.observers)
        return self._observe(), {}

    def step(self, action) -> tuple[np.ndarray, float, bool, bool, dict]:
        action = np.clip(np.asarray(action, dtype=float).reshape(3), -1, 1)
        reward, terminated, reason = 0.0, False, ""
        try:
            if self.phase == DECIDE_GRASP:
                reward = self._grasp_and_test(action)
            else:
                reward, terminated, reason = self._after_test(action[0])
        except EpisodeEnd as end:
            reward, terminated, reason = end.reward, True, end.reason
        if terminated:
            reward += self.config.rewards.per_newton * self.force_n
        truncated = not terminated and self.data.time >= self.config.time_limit_s
        info = {"reason": reason or ("time_limit" if truncated else ""),
                "success": reason == "success", "actual": self.actual}
        return self._observe(), reward, terminated, truncated, info

    def baseline_action(self) -> np.ndarray:
        """규칙 기본값: 깊이 0.5 H, 목표 폭 D − 2 (robot.yaml grip_squeeze_mm), 힘 10 N, 결정 2 는 유지."""
        if self.phase == DECIDE_AFTER_TEST:
            return np.zeros(3)
        cfg = self.config
        return np.array([_unscale(0.5, *cfg.depth_ratio),
                         _unscale(-2.0, *cfg.width_offset_mm),
                         _unscale(10.0, *cfg.force_n)])

    # ---- 결정 1 ----------------------------------------------------------------------
    def _grasp_and_test(self, action: np.ndarray) -> float:
        cfg = self.config
        depth_m = _scale(action[0], *cfg.depth_ratio) * self.spec.height_m
        self.width_mm = self.spec.diameter_m * 1000 + _scale(action[1], *cfg.width_offset_mm)
        self.force_n = _scale(action[2], *cfg.force_n)
        self.arm.move_linear(self._grasp_tcp(depth_m), cfg.speed_m_s)
        self._close()
        reward = 0.0
        if self.gripper.gripped():
            reward += self._test_lift()
        self.phase = DECIDE_AFTER_TEST
        return reward

    def _test_lift(self) -> float:
        lifted = self._lift_by(self.config.test_lift_m, settle_s=self.config.waits.test_lift)
        if lifted and not self._test_rewarded:
            self._test_rewarded = True
            return self.config.rewards.test_hold
        return 0.0

    # ---- 결정 2 + 규칙 -------------------------------------------------------------
    def _after_test(self, value: float) -> tuple[float, bool, str]:
        choice = _decision(value)
        if choice == REGRASP and self.regrasps < self.config.max_regrasps:
            self._regrasp()
            return self.config.rewards.regrasp, False, ""
        if choice == MORE_FORCE:
            self.force_n = min(self.force_n + self.config.force_step_n, self.config.force_n[1])
            self._close()
        return self._finish_by_rule()

    def _regrasp(self) -> None:
        self.regrasps += 1
        self.arm.move_linear(self.arm.tcp() - np.array([0, 0, self._lifted_m]), self.config.speed_m_s / 2)
        self._lifted_m = 0.0
        self.gripper.command(self.gripper.max_width_mm, self.force_n)
        self.arm.hold(self.config.waits.before_regrasp)
        self.arm.move_linear(self._start_tcp(), self.config.speed_m_s)
        self.phase = DECIDE_GRASP

    def _finish_by_rule(self) -> tuple[float, bool, str]:
        cfg, rewards = self.config, self.config.rewards
        if not self.gripper.gripped():
            return 0.0, True, "not_gripped"   # 실물은 안 잡고 들기 금지 → 실패로 끝
        if not self._lift_by(cfg.lift_m - self._lifted_m, settle_s=cfg.hold_s):
            raise EpisodeEnd("drop", rewards.drop)
        reward = rewards.lift_hold
        self._place_and_release()
        _, tilt = item_pose(self.model, self.data)
        if tilt > cfg.topple_tilt_deg:
            return reward + rewards.topple, True, "topple"
        if tilt <= cfg.upright_tilt_deg and self._item_on_table():
            return reward + rewards.success, True, "success"
        return reward, True, "not_upright"

    def _place_and_release(self) -> None:
        cfg = self.config
        down = self.arm.tcp() - np.array([0, 0, self._lifted_m - cfg.place_clear_m])
        self.arm.move_linear(down, cfg.speed_m_s / 2)
        self.gripper.command(min(self.gripper.width_mm() + cfg.release_open_mm, 110.0), self.force_n)
        self.arm.hold(cfg.waits.after_release)
        self.arm.move_linear(self.arm.tcp() + np.array([0, 0, cfg.retreat_m]), cfg.speed_m_s)
        self.arm.hold(cfg.waits.before_judge)

    # ---- 동작 도우미 ---------------------------------------------------------------
    def _close(self) -> None:
        self.gripper.command(self.width_mm, self.force_n)
        for _ in range(round(self.config.close_timeout_s / self.config.control_dt)):
            self.arm.tick()
            if self.gripper.gripped() or self._reached_target_width():
                break
        self.arm.hold(self.config.waits.after_close)

    def _lift_by(self, rise_m: float, settle_s: float) -> bool:
        item_z0 = item_pose(self.model, self.data)[0][2]
        self.arm.move_linear(self.arm.tcp() + np.array([0, 0, rise_m]), self.config.speed_m_s / 2)
        self.arm.hold(settle_s)
        self._lifted_m += rise_m
        item_rise = item_pose(self.model, self.data)[0][2] - item_z0
        return item_rise >= self.config.held_rise_ratio * rise_m

    def _advance_gripper(self, dt: float) -> None:
        self.data.ctrl[self.model.actuator("rg2").id] = self.gripper.advance(dt)

    def _watch_wrist_force(self, _dt: float) -> None:
        if np.linalg.norm(self._wrist_force()) > self.config.wrist_force_limit_n:
            raise EpisodeEnd("force_limit", self.config.rewards.force_limit)

    def _wrist_force(self) -> np.ndarray:
        return wrist_force_n(self.model, self.data) - self._force_tare

    def _reached_target_width(self) -> bool:
        return self.gripper.width_mm() <= self.width_mm + 0.5

    def _set_home(self) -> None:
        arm = [self.model.joint(f"joint_{i}").qposadr[0] for i in range(1, 7)]
        self.data.qpos[arm] = HOME
        self.data.ctrl[:6] = HOME
        mujoco.mj_forward(self.model, self.data)

    # ---- 좌표 계산 (정책 · 로봇이 아는 DB 값만 사용) ---------------------------------
    def _start_tcp(self) -> np.ndarray:
        top = TABLE_Z + self.spec.height_m
        open_offset = self._tip_offset(self.gripper.max_width_mm)
        return np.array([*self.config.item_xy_m, top + self.config.approach_m - open_offset])

    def _grasp_tcp(self, depth_m: float) -> np.ndarray:
        """닫혀서 폭 D 가 됐을 때 손끝 바닥이 윗면 − depth 에 오도록 (RG2 손끝 내려감 보정)."""
        cfg = self.config
        top = TABLE_Z + self.spec.height_m
        depth_m = min(depth_m, self.spec.height_m - cfg.table_margin_m)
        tip_z = top - depth_m
        return np.array([*cfg.item_xy_m, tip_z - self._tip_offset(self.spec.diameter_m * 1000)])

    def _tip_offset(self, width_mm: float) -> float:
        angle = np.interp(width_mm, self._widths[::-1], self._angles[::-1])
        return float(np.interp(angle, self._angles, self._tip_offsets))

    def _item_on_table(self) -> bool:
        center, _ = item_pose(self.model, self.data)
        return abs(center[2] - (TABLE_Z + self.actual.height_m / 2)) < 0.003

    # ---- 관측 · 랜덤화 ----------------------------------------------------------------
    def _observe(self) -> np.ndarray:
        start_z = self._start_tcp()[2]
        return np.array([
            self.spec.diameter_m * 10, self.spec.height_m * 10, self.spec.mass_kg,
            float(self.phase),
            (self.arm.tcp()[2] - start_z) * 10,
            self.gripper.width_mm() / 110,
            float(self.gripper.gripped()),
            self._wrist_force()[2] / 50,
            self.force_n / self.config.force_n[1],
        ], dtype=np.float32)

    def _reset_episode_state(self) -> None:
        self.phase, self.regrasps, self._lifted_m = DECIDE_GRASP, 0, 0.0
        self._test_rewarded = False
        self.width_mm, self.force_n = self.gripper.max_width_mm, 0.0
        self._force_tare = wrist_force_n(self.model, self.data)

    def _sample_item(self) -> ItemActual:
        spec, rand = self.spec, self.config.randomization
        if rand is None:
            return ItemActual(spec.diameter_m / 2, spec.height_m, spec.mass_kg, 0.8)
        size = 1 + self._rng.uniform(-rand.size_ratio, rand.size_ratio)
        return ItemActual(spec.diameter_m / 2 * size, spec.height_m * size,
                          spec.mass_kg * (1 + self._rng.uniform(-rand.mass_ratio, rand.mass_ratio)),
                          self._rng.uniform(*rand.friction))

    def _item_xy(self) -> np.ndarray:
        rand = self.config.randomization
        error = 0 if rand is None else self._rng.uniform(-rand.position_m, rand.position_m, 2)
        return np.asarray(self.config.item_xy_m) + error

    def _gripper_params(self) -> RG2Params:
        rand = self.config.randomization
        gain = 1.0 if rand is None else 1 + self._rng.uniform(-rand.force_ratio, rand.force_ratio)
        return replace(RG2Params(), force_gain=gain)


def _scale(a: float, low: float, high: float) -> float:
    return low + (float(a) + 1) / 2 * (high - low)


def _unscale(value: float, low: float, high: float) -> float:
    return 2 * (value - low) / (high - low) - 1


def _decision(value: float) -> str:
    if value < -0.33:
        return REGRASP
    return MORE_FORCE if value > 0.33 else KEEP

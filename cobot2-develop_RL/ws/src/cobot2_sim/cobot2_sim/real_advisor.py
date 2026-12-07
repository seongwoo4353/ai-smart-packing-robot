"""실물 측정값으로 잔차 정책을 추론하고 파지 보정값을 제안한다."""

from __future__ import annotations

from dataclasses import dataclass, replace
from functools import lru_cache
import json
import math
from pathlib import Path
from zipfile import ZipFile

import numpy as np

from robot_control.camera_scan import Measurement
from robot_control.config import load_config
from robot_control.grasp_geometry import GraspConfig, grasp_depth_mm

from .approach_config import (
    FORCE_CEILING_N, ITEM_LIMITS, MIN_FORCE_N, OBSERVE_YAW_RAD, REGION_CORNERS_MM,
    ApproachConfig, GripSetting, ResidualRanges, Safety, StartPose, StepLimits, residual7_config,
)
from .approach_grasp_env import REALIGN_MIN_YAW_RAD
from .approach_observation import OBS_SIZE, StepState, observation
from .approach_rule import RuleOffsets, base_force_ratio
from .environment import TABLE_Z
from .grasp_frame import grasp_yaw, trusts_near_yaw
from .grasp_items import GraspItem, load_items
from .grasp_plan import estimate_pose, grasp_depth_m, grasp_tilt_rad, grip_width_m, pose_heights, top_view_size_m
from .gym_residual import ACTION_SIZE, offsets_from_action
from .real_grasp import tcp_minus_tip_m
from .real_settings import real_grip_force_n
from .rg2_sim import REAL_MAX_WIDTH_MM, RG2Params

MM_PER_M = 1000.0
SIM_RG2_OPEN_LIMIT_MM = 104.06938322246047  # v1.6 width_table() 최대값. 손끝 길이 203~209 mm에서 동일.
MAX_HEIGHT_ERROR_MM = 20.0  # robot.yaml camera_scan.height_tol_mm 기준.
MAX_OUTLINE_EXCESS_MM = 30.0  # robot.yaml camera_scan.size_tol_mm 기준. 근접 촬영의 윤곽 잘림을 허용한다.
REAL_MAX_GRASP_DEPTH_MM = 30.0
REAL_MIN_TIP_CLEARANCE_MM = 3.0
REAL_MAX_SIDE_MM = 5.0
REAL_MAX_FORCE_CHANGE = 0.30


@dataclass(frozen=True)
class RealOffsets:
    """깊이 양수는 더 깊게. 옆은 Advice.closing_yaw_deg의 BASE 방향. 힘은 기준 힘에 더할 N."""

    depth_mm: float = 0.0
    side_mm: float = 0.0
    tilt_deg: float = 0.0
    force_delta_n: float = 0.0


@dataclass(frozen=True)
class StartState:
    """정책 시작 시점의 BASE TCP·닫힘 yaw, 개방 폭과 영점을 뺀 손목 센서 좌표의 힘."""

    tcp_mm: tuple[float, float, float]
    closing_yaw_deg: float
    gripper_width_mm: float
    wrist_force_n: tuple[float, float, float]


@dataclass(frozen=True, eq=False)
class Advice:
    """정책 원본(m·rad·힘 비율), 실물 보정(mm·deg·N), 관찰과 비활성 이유."""

    model_path: str
    enabled: bool = False
    reason: str = ""
    offsets_raw: RuleOffsets = RuleOffsets()
    offsets: RealOffsets = RealOffsets()
    observation: np.ndarray | None = None
    closing_yaw_deg: float | None = None


def advise(product_id: str, measurement: Measurement | None, model_path: str | Path,
           *, initial_measurement: Measurement | None = None, start_state: StartState | None = None,
           config_path: str | Path | None = None, expected_pose: str | None = None) -> Advice:
    """첫 측정과 재측정으로 한 번 추론한다. start_state는 정책 시작 자세에서 읽은 값이다."""
    result = Advice(model_path=str(model_path))
    try:
        path = Path(model_path).expanduser().resolve(strict=True)
        if not path.is_file():
            raise ValueError(f"모델 파일이 아닙니다: {path}")
        result = replace(result, model_path=str(path))
        config, ranges = _training_settings(path, config_path)
        item, state = _observed_state(product_id, measurement, initial_measurement, start_state, config)
        seen_pose = tuple(item.poses)[state.pose_index]
        if expected_pose is not None and seen_pose != expected_pose:
            raise ValueError(f'파지 계획 자세 {expected_pose}와 정책의 자세 {seen_pose}가 다릅니다')
        obs = _finite_observation(state)
        result = replace(result, observation=obs, closing_yaw_deg=math.degrees(state.tcp_yaw_rad))

        policy = _load_inference_policy(path)
        action, _ = policy.predict(obs, deterministic=True)
        if np.shape(action) != (ACTION_SIZE,) or not np.isfinite(action).all():
            raise ValueError("행동의 크기가 다르거나 NaN·inf가 있습니다")
        raw = offsets_from_action(action, ranges)
        result = replace(result, offsets_raw=raw)
        offsets = _apply_real_limits(raw, item, state, measurement)
        return replace(result, enabled=True, offsets=offsets)
    except Exception as error:
        return replace(result, reason=f"{type(error).__name__}: {error}")


def build_observation(product_id: str, measurement: Measurement, model_path: str | Path,
                      *, initial_measurement: Measurement, start_state: StartState | None = None,
                      config_path: str | Path | None = None) -> np.ndarray:
    """모델을 불러오지 않고 관찰을 계산한다. 잘못된 측정 또는 설정은 예외로 보고한다."""
    path = Path(model_path).expanduser().resolve()
    config, _ = _training_settings(path, config_path)
    _, state = _observed_state(product_id, measurement, initial_measurement, start_state, config)
    return _finite_observation(state)


def _training_settings(model_path: Path, config_path: str | Path | None) -> tuple[ApproachConfig, ResidualRanges]:
    run_dir = model_path.parent
    if config_path is None:
        path = run_dir / "config.json"
        if run_dir.name == "best" and not path.exists():
            path = run_dir.parent / "config.json"
    else:
        path = Path(config_path).expanduser()
    settings = json.loads(path.read_text(encoding="utf-8"))
    env = settings["env"]
    config = replace(residual7_config(), products=tuple(env["products"]), start=StartPose(**env["start"]),
                     grip=GripSetting(**env["grip"]), limits=StepLimits(**env["limits"]),
                     safety=Safety(**env["safety"]))
    ranges = ResidualRanges(**settings["ranges"])
    if not all(math.isfinite(value) and value >= 0 for value in vars(ranges).values()):
        raise ValueError("학습 설정의 보정 범위는 유한한 음이 아닌 값이어야 합니다")
    if config.start.yaw_noise_deg != 0:
        raise ValueError("시작 yaw 무작위화가 있는 모델은 지원하지 않습니다")
    if config.grip.height_source not in ("db", "measured"):
        raise ValueError(f"지원하지 않는 높이 기준: {config.grip.height_source}")
    return config, ranges


@lru_cache(maxsize=1)
def _items() -> dict[str, GraspItem]:
    return load_items()


def _observed_state(product_id: str, measurement: Measurement | None,
                    initial_measurement: Measurement | None, start_state: StartState | None,
                    config: ApproachConfig) -> tuple[GraspItem, StepState]:
    if product_id not in config.products or product_id not in ITEM_LIMITS:
        raise ValueError(f"학습하지 않은 상품: {product_id}")
    if initial_measurement is None or measurement is None:
        raise ValueError("첫 측정값과 재측정값이 모두 필요합니다")
    item = _items()[product_id]
    initial_height = _measurement_height(initial_measurement, config.safety)
    pose = estimate_pose(item, initial_height)
    db_height = pose_heights(item)[pose]
    _check_pose_measurement(item, pose, initial_measurement, initial_height, db_height)
    near_height = _measurement_height(measurement, config.safety)
    _check_pose_measurement(item, pose, measurement, near_height, db_height)
    tilt = 0.0
    if not (config.grip.lock_before_tilt and config.limits.tilt_rad > 0):
        tilt = grasp_tilt_rad(item, pose, config.grip.lying_hex_tilt)
    if start_state is None:
        start_state = _virtual_start(item, pose, db_height, initial_measurement, measurement, config)
    tcp, wrist = _start_vectors(start_state, config.safety)
    force_cap = _sim_force_cap(item, real_grip_force_n(item.name))
    state = StepState(
        product_id=product_id, pose_index=list(item.poses).index(pose), size_m=item.size_m,
        mass_kg=item.mass_kg, max_force_n=force_cap, measurement=measurement, measurement_age=0,
        tcp_m=tcp, tcp_yaw_rad=math.radians(start_state.closing_yaw_deg), tilt_rad=tilt,
        max_tilt_rad=config.limits.max_tilt_rad, gripper_width_mm=start_state.gripper_width_mm,
        gripped=False, wrist_force_n=wrist, force_setting_n=MIN_FORCE_N,
        step_fraction=0.0, true_item_center_m=np.zeros(3), true_grasp_target_m=np.zeros(3), closest_m=0.0,
    )
    return item, state


def _workspace_bounds(safety: Safety) -> tuple[np.ndarray, np.ndarray]:
    corners = np.asarray(REGION_CORNERS_MM) / MM_PER_M
    return corners.min(axis=0) - safety.region_margin_m, corners.max(axis=0) + safety.region_margin_m


def _measurement_height(measurement: Measurement, safety: Safety) -> float:
    x, y = measurement.center_mm
    long_mm, short_mm = measurement.size_mm
    values = (x, y, long_mm, short_mm, measurement.yaw_deg, measurement.top_z_mm, measurement.points)
    if not np.isfinite(values).all():
        raise ValueError("측정값에 NaN·inf가 있습니다")
    if not 0 < short_mm <= long_mm or measurement.points <= 0 or abs(measurement.yaw_deg) > 90:
        raise ValueError("측정 윤곽·점 개수·yaw가 유효하지 않습니다")
    low, high = _workspace_bounds(safety)
    xy = np.asarray(measurement.center_mm) / MM_PER_M
    if np.any(xy < low) or np.any(xy > high):
        raise ValueError("측정 중심이 시뮬 작업 범위를 벗어납니다")
    return measurement.top_z_mm / MM_PER_M - TABLE_Z


def _check_pose_measurement(item: GraspItem, pose: str, measurement: Measurement,
                            measured_height: float, db_height: float) -> None:
    if measured_height <= 0 or abs(measured_height - db_height) * MM_PER_M > MAX_HEIGHT_ERROR_MM:
        raise ValueError("측정 높이가 학습 자세의 높이 범위를 벗어납니다")
    db_outline = np.asarray(top_view_size_m(item, pose)) * MM_PER_M
    if np.any(np.asarray(measurement.size_mm) > db_outline + MAX_OUTLINE_EXCESS_MM):
        raise ValueError("측정 윤곽이 학습 자세의 크기 범위를 벗어납니다")


def _virtual_start(item: GraspItem, pose: str, db_height_m: float, initial: Measurement,
                   near: Measurement, config: ApproachConfig) -> StartState:
    """첫 측정으로 접근 목표를 만들고 신뢰할 수 있는 재측정으로 방향을 갱신한다."""
    start, grip, safety = config.start, config.grip, config.safety
    height_m = db_height_m
    if grip.height_source == "measured":
        height_m = initial.top_z_mm / MM_PER_M - TABLE_Z
    depth_m = grasp_depth_m(item, pose, height_m, start.grasp_depth_max_m,
                            start.grasp_depth_ratio, grip.lying_round_center)
    opening = min(grip_width_m(item, pose) * MM_PER_M + grip.open_margin_mm,
                  grip.max_open_mm, SIM_RG2_OPEN_LIMIT_MM)
    tip_offset_m = tcp_minus_tip_m(opening) if grip.tip_compensation == "open" else 0.0
    tip_z = TABLE_Z + height_m - depth_m + start.above_grasp_levels_m[-1]
    z = np.clip(tip_z + tip_offset_m, TABLE_Z + safety.tip_above_table_m + tip_offset_m, safety.max_tcp_z_m)
    x, y = initial.center_mm
    yaw = grasp_yaw(item, pose, math.radians(initial.yaw_deg), OBSERVE_YAW_RAD)
    if trusts_near_yaw(item, pose, near.size_mm):
        near_yaw = grasp_yaw(item, pose, math.radians(near.yaw_deg), yaw)
        if abs(near_yaw - yaw) > REALIGN_MIN_YAW_RAD:
            yaw = near_yaw
    return StartState((x, y, float(z) * MM_PER_M), math.degrees(yaw), opening, (0.0, 0.0, 0.0))


def _start_vectors(start: StartState, safety: Safety) -> tuple[np.ndarray, np.ndarray]:
    tcp = np.asarray(start.tcp_mm, dtype=float) / MM_PER_M
    wrist = np.asarray(start.wrist_force_n, dtype=float)
    if tcp.shape != (3,) or wrist.shape != (3,):
        raise ValueError("정책 시작 TCP와 손목 힘은 각 3개 값이어야 합니다")
    if not np.isfinite([*tcp, *wrist, start.closing_yaw_deg, start.gripper_width_mm]).all():
        raise ValueError("정책 시작 상태에 NaN·inf가 있습니다")
    if not 0 <= start.gripper_width_mm <= REAL_MAX_WIDTH_MM:
        raise ValueError("정책 시작 그리퍼 폭이 RG2 범위를 벗어납니다")
    low, high = _workspace_bounds(safety)
    margin = safety.ik_position_m
    if (np.any(tcp[:2] < low - margin) or np.any(tcp[:2] > high + margin)
            or not 0 < tcp[2] <= safety.max_tcp_z_m + margin):
        raise ValueError("정책 시작 TCP가 시뮬 작업 범위를 벗어납니다")
    return tcp, wrist


def _finite_observation(state: StepState) -> np.ndarray:
    obs = observation(state)
    if not np.isfinite(obs).all():
        raise ValueError("관찰에 NaN·inf가 있습니다")
    return obs


@lru_cache(maxsize=2)
def _load_inference_policy(path: Path):
    """추론 전용 로더. 모델 경로는 프로세스 동안 같은 파일을 가리켜야 한다."""
    from gymnasium.spaces import Box
    from stable_baselines3 import PPO

    action_space = Box(-1.0, 1.0, shape=(ACTION_SIZE,), dtype=np.float32)
    observation_space = Box(-np.inf, np.inf, shape=(OBS_SIZE,), dtype=np.float32)
    try:
        policy = PPO.load(path, device="cpu")
    except ModuleNotFoundError as error:
        if error.name not in ("numpy._core", "numpy._core.numeric"):
            raise
        _check_saved_spaces(path, action_space, observation_space)
        policy = PPO.load(path, device="cpu", custom_objects={
            "_last_obs": None, "_last_episode_starts": None,
            "observation_space": observation_space, "action_space": action_space,
        })
    if policy.action_space != action_space or policy.observation_space != observation_space:
        raise ValueError("모델의 입력·출력 공간이 잔차 학습 환경과 다릅니다")
    return policy


def _check_saved_spaces(path: Path, action_space, observation_space) -> None:
    """NumPy 호환 로딩 전에 ZIP의 JSON에 남은 학습 공간 규격을 확인한다."""
    with ZipFile(path) as archive:
        data = json.loads(archive.read("data"))
    for name, space in (("action_space", action_space), ("observation_space", observation_space)):
        saved = data[name]
        low = [float(value) for value in saved["low"].strip("[]").split()]
        high = [float(value) for value in saved["high"].strip("[]").split()]
        if (tuple(saved["_shape"]) != space.shape or saved["dtype"] != str(space.dtype)
                or not np.array_equal(low, space.low) or not np.array_equal(high, space.high)):
            raise ValueError(f"저장된 {name} 규격이 잔차 학습 환경과 다릅니다")


def _sim_force_cap(item: GraspItem, real_force_n: float | None) -> float:
    return min(max(ITEM_LIMITS[item.product_id].max_force_n, real_force_n or 0.0), FORCE_CEILING_N)


def _apply_real_limits(raw: RuleOffsets, item: GraspItem, state: StepState,
                       measurement: Measurement) -> RealOffsets:
    config = load_config()
    grip = GraspConfig.from_config(config)
    pose = list(item.poses)[state.pose_index]
    nominal_height = pose_heights(item)[pose] * MM_PER_M
    real_item = next((row for row in config["items"].values() if row["product_id"] == item.name), None)
    if real_item is not None and pose == next(iter(item.poses)):
        nominal_height = float(real_item["size_mm"][2])
    measured_height = measurement.top_z_mm - grip.table_z_mm
    depth_mm = _clamp_depth_mm(raw.depth_m * MM_PER_M, item.name, nominal_height, measured_height, grip)
    side_mm = float(np.clip(raw.side_m * MM_PER_M, -REAL_MAX_SIDE_MM, REAL_MAX_SIDE_MM))
    return RealOffsets(depth_mm=depth_mm, side_mm=side_mm,
                       force_delta_n=_force_delta_n(raw.force_shift, item, grip))


def _clamp_depth_mm(delta_mm: float, product_name: str, nominal_height: float,
                    measured_height: float, grip: GraspConfig) -> float:
    raise_mm = grip.grasp_raise_for(product_name)
    base_depth = grasp_depth_mm(nominal_height, grip) - raise_mm
    height_mm = min(nominal_height, measured_height)
    base_tip_clearance = height_mm - grasp_depth_mm(height_mm, grip) + raise_mm
    max_delta = min(REAL_MAX_GRASP_DEPTH_MM - base_depth, grip.grasp_depth_max_mm - base_depth,
                    base_tip_clearance - REAL_MIN_TIP_CLEARANCE_MM)
    if not all(math.isfinite(value) for value in (nominal_height, measured_height, base_depth, max_delta)):
        raise ValueError("파지 깊이 기준 또는 작업대 여유가 유효하지 않습니다")
    if max_delta < 0 or measured_height < REAL_MIN_TIP_CLEARANCE_MM:
        raise ValueError("기준 파지 깊이가 실물 한도를 벗어납니다")
    return float(np.clip(delta_mm, min(0.0, -base_depth), max_delta))


def _force_delta_n(force_shift: float, item: GraspItem, grip: GraspConfig) -> float:
    configured_force = real_grip_force_n(item.name)
    force_cap = _sim_force_cap(item, configured_force)
    ratio = base_force_ratio(configured_force, force_cap, MIN_FORCE_N)
    delta_n = (np.clip(ratio + force_shift, 0.0, 1.0) - ratio) * (force_cap - MIN_FORCE_N)
    base_n = configured_force if configured_force is not None else grip.grip_force_default_n
    rg2 = RG2Params()
    if not rg2.min_force_n <= base_n <= rg2.max_force_n:
        raise ValueError("실물 기준 파지 힘이 RG2 범위를 벗어납니다")
    low = max(rg2.min_force_n, base_n * (1 - REAL_MAX_FORCE_CHANGE))
    high = min(rg2.max_force_n, base_n * (1 + REAL_MAX_FORCE_CHANGE))
    return float(np.clip(base_n + delta_n, low, high) - base_n)

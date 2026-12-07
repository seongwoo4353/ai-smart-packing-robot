"""학습 당시 시뮬 reset 관찰과 advisor 관찰, 행동 보정 변환을 비교한다."""

from collections import defaultdict
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest

from cobot2_sim import real_advisor
from cobot2_sim.approach_config import ResidualRanges, residual7_config
from cobot2_sim.approach_grasp_env import ApproachGraspEnv
from cobot2_sim.approach_observation import OBS_SIZE
from cobot2_sim.grasp_scene import wrist_force_n
from cobot2_sim.gym_residual import offsets_from_action
from robot_control.camera_scan import Measurement

RUN_DIR = (
    Path(__file__).resolve().parents[4] / "cobot2_mac_results_2026-12-03"
    / "cobot2_rl_runs" / "2026-12-03_0023_residual7"
)
MODEL_PATH = RUN_DIR / "best" / "best_model.zip"
SEEDS = (1, 2, 3, 4, 5)
OBS_ATOL = 1e-6  # float32 반올림 여유. 위치 칸에서는 0.0001 mm다.
XY_FIELDS = slice(15, 17)
OBS_POSITION_TO_MM = 100.0  # 관찰 위치는 m × 10.


@pytest.fixture(scope="module")
def training_settings():
    return json.loads((RUN_DIR / "config.json").read_text(encoding="utf-8"))


def test_reset_observation_matches_advisor(training_settings, monkeypatch):
    config = residual7_config()
    assert json.loads(json.dumps(asdict(config))) == training_settings["env"]
    # 주입되는 센서 오프셋·잡음만 끈다. 실제 시뮬 힘과 나머지 관찰은 그대로 비교한다.
    randomization = replace(config.randomization, wrist_force_offset_n=0.0, wrist_force_noise_n=0.0)
    products = training_settings["env"]["products"]
    mismatches = defaultdict(list)
    rejected = []
    compared = passed = 0
    single_shot_xy_errors_mm = []
    two_shot_xy_errors_mm = []
    estimated_matches = 0

    for product_id in products:
        env = ApproachGraspEnv(replace(config, products=(product_id,), randomization=randomization))
        initial_measurements = []
        go_to_start = env._go_to_start

        def capture_initial_measurement():
            # reset이 배치를 다시 시도하면 성공한 판의 첫 측정으로 갱신한다.
            initial_measurements.append(env.measurement)
            return go_to_start()

        try:
            with monkeypatch.context() as patch:
                patch.setattr(env, "_go_to_start", capture_initial_measurement)
                for seed in SEEDS:
                    case = f"{product_id} seed {seed}"
                    initial_measurements.clear()
                    try:
                        expected, info = env.reset(seed=seed)
                        assert info["product_id"] == product_id
                        assert initial_measurements and initial_measurements[-1] is not None
                        initial = initial_measurements[-1]
                        actual = real_advisor.build_observation(
                            product_id, env.measurement, MODEL_PATH,
                            initial_measurement=initial, start_state=_read_start_state(env),
                        )
                        estimated = real_advisor.build_observation(
                            product_id, env.measurement, MODEL_PATH, initial_measurement=initial,
                        )
                    except (ValueError, RuntimeError) as error:
                        rejected.append(f"{case}: {type(error).__name__}: {error}")
                        continue
                    assert expected.shape == actual.shape == (OBS_SIZE,)
                    compared += 1
                    try:
                        np.testing.assert_allclose(actual, expected, rtol=0, atol=OBS_ATOL)
                    except AssertionError:
                        for index in np.flatnonzero(~np.isclose(actual, expected, rtol=0, atol=OBS_ATOL)):
                            mismatches[index + 1].append((case, expected[index], actual[index]))
                    else:
                        passed += 1
                    # 이전 한 장 방식은 물건과 가상 TCP에 마지막 중심을 써서 X·Y 차이가 모두 0이었다.
                    single_shot_xy_errors_mm.append(np.linalg.norm(expected[XY_FIELDS]) * OBS_POSITION_TO_MM)
                    xy_delta = expected[XY_FIELDS] - estimated[XY_FIELDS]
                    two_shot_xy_errors_mm.append(np.linalg.norm(xy_delta) * OBS_POSITION_TO_MM)
                    estimated_matches += int(np.allclose(estimated, expected, rtol=0, atol=OBS_ATOL))
        finally:
            env.close()

    if mismatches or rejected:
        lines = [f"37칸 비교 실행 {compared}/{len(products) * len(SEEDS)}판, 전체 일치 {passed}판"]
        for index, cases in sorted(mismatches.items()):
            examples = [
                f"{case}: 시뮬 {expected:.8g}, advisor {actual:.8g}"
                for case, expected, actual in cases[:2]
            ]
            lines.append(f"{index}번 칸, {len(cases)}판 차이. " + " / ".join(examples))
        pytest.fail("\n".join(lines + rejected), pytrace=False)

    one_shot_mean = float(np.mean(single_shot_xy_errors_mm))
    two_shot_mean = float(np.mean(two_shot_xy_errors_mm))
    assert compared == passed == len(products) * len(SEEDS)
    assert two_shot_mean < one_shot_mean
    print(f"실측 시작 상태 37칸 일치 {passed}/{compared}판. 측정 두 장만 일치 {estimated_matches}/{compared}판.")
    print(f"평균 X·Y 거리 오차 {one_shot_mean:.3f} → {two_shot_mean:.3f} mm, "
          f"두 장 최대 {max(two_shot_xy_errors_mm):.3f} mm.")


def _read_start_state(env: ApproachGraspEnv) -> real_advisor.StartState:
    """기대 벡터를 재사용하지 않고 reset 직후 센서·팔 상태를 읽는다."""
    return real_advisor.StartState(
        tcp_mm=tuple(env.arm.tcp() * real_advisor.MM_PER_M),
        closing_yaw_deg=math.degrees(env.yaw),
        gripper_width_mm=env.gripper.width_mm(),
        wrist_force_n=tuple(wrist_force_n(env.model, env.data) - env._force_tare),
    )


def test_two_measurements_preserve_horizontal_offset():
    initial = Measurement((500.0, -150.0), 17.0, (125.0, 30.0), 44.5, 250)
    near = replace(initial, center_mm=(512.0, -154.0))
    obs = real_advisor.build_observation("P003", near, MODEL_PATH, initial_measurement=initial)
    np.testing.assert_allclose(obs[XY_FIELDS], [0.12, -0.04], rtol=0, atol=OBS_ATOL)


@pytest.mark.parametrize("missing", ("initial", "near"))
def test_missing_measurement_disables_advice(missing, monkeypatch):
    model_loader = Mock()
    monkeypatch.setattr(real_advisor, "_load_inference_policy", model_loader)
    measurement = Measurement((550.0, -150.0), 17.0, (125.0, 30.0), 44.5, 250)
    initial = None if missing == "initial" else measurement
    near = None if missing == "near" else measurement

    result = real_advisor.advise("P003", near, MODEL_PATH, initial_measurement=initial)

    assert not result.enabled
    assert result.offsets == real_advisor.RealOffsets()
    assert "첫 측정값과 재측정값이 모두 필요" in result.reason
    model_loader.assert_not_called()


@pytest.mark.parametrize("action", [
    (0, 0, 0, 0, 0, 0, 0),
    (1, 1, 1, 1, 1, 1, 1),
    (-1, -1, -1, -1, -1, -1, -1),
    (0.25, -0.8, 0.5, -0.5, 0.37, -0.7, 0.6),
    (-0.4, 0.7, -0.3, 0.2, -0.66, 0.23, -0.9),
    (2, -2, 0, 0, 2, -2, 0),
], ids=("zero", "positive-limit", "negative-limit", "mixed-positive-depth",
        "mixed-negative-depth", "action-clipping"))
def test_action_conversion_matches_training_ranges(action, training_settings, monkeypatch):
    action = np.array(action, dtype=np.float32)
    policy = Mock()
    policy.predict.return_value = action, None
    monkeypatch.setattr(real_advisor, "_load_inference_policy", Mock(return_value=policy))
    measurement = Measurement(
        center_mm=(550.0, -150.0), yaw_deg=17.0, size_mm=(125.0, 30.0),
        top_z_mm=44.5, points=250,
    )
    result = real_advisor.advise("P003", measurement, MODEL_PATH, initial_measurement=measurement)

    assert result.enabled, result.reason
    policy.predict.assert_called_once_with(result.observation, deterministic=True)
    assert result.offsets_raw == offsets_from_action(action, ResidualRanges(**training_settings["ranges"]))

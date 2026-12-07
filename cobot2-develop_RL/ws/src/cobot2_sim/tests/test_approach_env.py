"""접근 · 파지 환경과 결과 저장소 확인 (MUJOCO_GL=egl, PYTHONPATH 에 robot_control 필요)."""

from __future__ import annotations

from dataclasses import replace
import math
import tempfile
import unittest
from pathlib import Path

import mujoco
import numpy as np

from cobot2_sim.approach_config import FORCE_CEILING_N, ITEM_LIMITS, MIN_FORCE_N, ApproachConfig
from cobot2_sim.approach_grasp_env import ACTION_SIZE, ApproachGraspEnv
from cobot2_sim.approach_observation import OBS_SIZE
from cobot2_sim.approach_reward import Events, compute_reward
from cobot2_sim.grasp_frame import grasp_yaw, wrap
from cobot2_sim.environment import TABLE_Z
from cobot2_sim.gripper_fit import closed_tip_length_m
from cobot2_sim.grasp_plan import estimate_pose, grasp_depth_m, grasp_tilt_rad, grip_width_m, pose_heights
from cobot2_sim.grasp_items import STABLE_POSES, load_items
from cobot2_sim.multi_item_scene import world_quat

ITEMS = load_items()
from cobot2_sim.rl_store import EpisodeRow, RunStore


class ApproachEnvTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.env = ApproachGraspEnv(seed=0)

    @classmethod
    def tearDownClass(cls):
        cls.env.close()

    def test_reset_gives_observation_and_measurement(self):
        obs, info = self.env.reset(seed=1)
        self.assertEqual(obs.shape, (OBS_SIZE,))
        self.assertIn(info["product_id"], ITEM_LIMITS)
        self.assertIsNotNone(self.env.measurement)

    def test_force_never_exceeds_item_limit(self):
        self.env.reset(seed=2)
        action = np.zeros(ACTION_SIZE)
        action[5], action[6] = 1.0, 1.0           # 닫기, 가장 센 힘
        self.env.step(action)
        self.assertLessEqual(self.env.force_n, ITEM_LIMITS[self.env.product_id].max_force_n + 1e-9)
        self.assertLessEqual(self.env.force_n, FORCE_CEILING_N + 1e-9)
        self.assertGreaterEqual(self.env.force_n, MIN_FORCE_N)

    def test_tcp_stays_above_table(self):
        self.env.reset(seed=3)
        down = np.zeros(ACTION_SIZE)
        down[2] = -1.0
        for _ in range(25):
            _, _, terminated, truncated, _ = self.env.step(down)
            if terminated or truncated:
                break
        tip_z = self.env.arm.tcp()[2] - self.env.tcp_z_for_tip(0.0)
        self.assertGreater(tip_z, TABLE_Z + self.env.config.safety.tip_above_table_m - 0.001)

    def test_closed_fingertip_length_can_be_set(self):
        """시뮬 RG2 손끝 길이: 기본 206 mm (실물 TP TCP), 무작위화 범위 안 값으로 바꿀 수 있음."""
        for length in (0.206, 0.220, 0.234):
            self.env.scene.set_tip_length(length)
            self.assertAlmostEqual(closed_tip_length_m(self.env.model), length, delta=0.0005)

    def test_reset_starts_above_item_with_stage1_products(self):
        obs, info = self.env.reset(seed=4)
        self.assertIn(info["product_id"], self.env.config.products)
        self.assertGreater(self.env.start_tcp[2], self.env.start_center[2])

    def test_curriculum_level_0_starts_lower_than_last(self):
        heights = {}
        for level in (0, self.env.last_level):
            self.env.set_level(level)
            self.env.reset(seed=7)
            heights[level] = self.env.start_tcp[2]
        self.env.set_level(self.env.last_level)
        levels = self.env.config.start.above_grasp_levels_m
        self.assertAlmostEqual(heights[self.env.last_level] - heights[0], levels[-1] - levels[0], delta=0.003)

    def test_fence_limits_side_and_yaw_channel_is_ignored(self):
        self.env.reset(seed=5)
        push = np.zeros(ACTION_SIZE)
        push[0], push[3] = 1.0, 1.0                # 옆으로 계속 + yaw 칸 (1단계는 반영 안 함)
        for _ in range(6):
            _, _, terminated, truncated, _ = self.env.step(push)
            if terminated or truncated:
                break
        side_axis = np.array([math.cos(self.env.start_yaw), math.sin(self.env.start_yaw), 0.0])
        side = (self.env.arm.tcp() - self.env.start_tcp) @ side_axis
        self.assertLessEqual(abs(side), self.env.config.fence.side_m + 0.002)
        self.assertEqual(self.env.yaw, self.env.start_yaw)

    def test_closed_gripper_in_air_does_not_hide_pushing(self):
        """꼼수 막기: 닫은 채(손끝이 물건에 안 닿음) 물건이 밀리면 knocked."""
        self.env.reset(seed=8)
        self.env.closing = True
        self.assertFalse(self.env.scene.fingers_touch(self.env.data, self.env.product_id))
        joint = self.env.model.joint(f"item_{self.env.product_id}_free")
        self.env.data.qpos[joint.qposadr[0]] += 0.05
        mujoco.mj_forward(self.env.model, self.env.data)
        self.assertTrue(self.env._knocked())

    def test_lying_round_items_stay_put_while_robot_waits(self):
        """구름 마찰 · 멈춘 뒤 시작: 로봇이 가만히 있으면 누운 다이제 · 초코픽이 2 초 동안 1 mm 안에 있음."""
        lying = [s for s in range(600000, 600400) if self._is_lying_round(s)][:6]
        for seed in lying:
            self.env.reset(seed=seed)
            before, _ = self.env.scene.pose_of(self.env.data, self.env.product_id)
            self.env.arm.hold(2.0)
            after, _ = self.env.scene.pose_of(self.env.data, self.env.product_id)
            self.assertLess(np.linalg.norm((after - before)[:2]), 0.001, seed)

    def _is_lying_round(self, seed: int) -> bool:
        rng = np.random.default_rng(seed)
        product = str(rng.choice(list(self.env.config.products)))
        pose = str(rng.choice(list(ITEMS[product].poses)))
        return product in ("P004", "P007") and pose == "lying"

    def test_tilt_30_deg_closes_on_lying_hex_faces(self):
        """눕힌 초코비: 잡을 yaw + 30° 기울이면 닫힘 방향이 평평한 면 한 쌍에 수직 (꼭짓점이 아님)."""
        for item_yaw in (0.3, 1.7, -2.4):
            quat = world_quat(item_yaw, STABLE_POSES["P006"]["lying"])
            axis = _rotate(quat, np.array([0.0, 0.0, 1.0]))          # 위에서 본 긴 변 = 물건 축
            self.env.yaw = grasp_yaw(ITEMS["P006"], "lying", math.atan2(axis[1], axis[0]), 0.0)
            for tilt_deg in (30.0, -30.0):
                closing_world = self.env._rotation(tilt=math.radians(tilt_deg))[:, 0]
                closing_item = _rotate(quat, closing_world, inverse=True)
                self.assertAlmostEqual(closing_item[2], 0.0, places=6)      # 긴 축과 수직
                angle = math.degrees(math.atan2(closing_item[1], closing_item[0]))
                self.assertAlmostEqual(abs(wrap(math.radians(angle - 90), math.pi / 3)), 0.0, places=6)

    def test_seen_pose_from_measured_height_matches_truth(self):
        """실물처럼 잰 높이로 판단한 자세가 실제 자세와 90 % 넘게 같음 (4종, 30판).

        가끔 잰 높이가 크게 낮게 나옴 (세운 오레오 99 mm · 세운 다이제 80 mm, 100판 중 2판, 12-02) → 0 % 는 아님.
        """
        wrong = []
        for seed in range(700000, 700030):
            _, info = self.env.reset(seed=seed)
            if info["pose"] != self.env.seen_pose:
                wrong.append((seed, info["product_id"], info["pose"], self.env.seen_pose))
        self.assertLessEqual(len(wrong), 3, wrong)


class GraspYawTest(unittest.TestCase):
    def test_standing_round_items_keep_current_yaw(self):
        self.assertEqual(grasp_yaw(ITEMS["P004"], "standing", 1.0, 0.2), 0.2)

    def test_turn_is_at_most_half_symmetry(self):
        for measured_yaw in np.linspace(-math.pi / 2, math.pi / 2, 13):
            self.assertLessEqual(abs(grasp_yaw(ITEMS["P004"], "lying", measured_yaw, 0.0)), math.pi / 2 + 1e-9)
            self.assertLessEqual(abs(grasp_yaw(ITEMS["P006"], "standing", measured_yaw, 0.0)), math.pi / 6 + 1e-9)
            self.assertLessEqual(abs(grasp_yaw(ITEMS["P002"], "end", measured_yaw, 0.0)), math.pi / 4 + 1e-9)

    def test_closing_is_across_measured_long_side(self):
        for measured_yaw in (0.4, 1.2, -1.0):
            closing = grasp_yaw(ITEMS["P002"], "flat", measured_yaw, 0.0)
            self.assertAlmostEqual(abs(wrap(closing - measured_yaw, math.pi)), math.pi / 2, places=6)


class GraspPlanTest(unittest.TestCase):
    def test_pose_from_height_with_5mm_error(self):
        for pid in ("P002", "P004", "P006", "P007"):
            for pose, height in pose_heights(ITEMS[pid]).items():
                for error in (-0.005, 0.0, 0.005):
                    self.assertEqual(estimate_pose(ITEMS[pid], height + error), pose, (pid, pose, error))

    def test_lying_round_items_are_gripped_at_center_height(self):
        self.assertAlmostEqual(grasp_depth_m(ITEMS["P004"], "lying", 0.070, 0.02, 0.6), 0.035)
        self.assertAlmostEqual(grasp_depth_m(ITEMS["P004"], "standing", 0.106, 0.02, 0.6), 0.02)
        self.assertAlmostEqual(grasp_depth_m(ITEMS["P006"], "lying", 0.078, 0.02, 0.6), 0.02)

    def test_grip_width_from_db_size(self):
        self.assertAlmostEqual(grip_width_m(ITEMS["P001"], "flat"), 0.088)     # 빼빼로 164 × 88 × 25
        self.assertAlmostEqual(grip_width_m(ITEMS["P002"], "end"), 0.052)      # 세운 오레오 52 × 52

    def test_only_lying_hex_is_tilted(self):
        self.assertAlmostEqual(math.degrees(grasp_tilt_rad(ITEMS["P006"], "lying")), 30.0)
        for pid, pose in (("P006", "standing"), ("P004", "lying"), ("P007", "lying"), ("P002", "flat")):
            self.assertEqual(grasp_tilt_rad(ITEMS[pid], pose), 0.0)


class RewardTest(unittest.TestCase):
    def setUp(self):
        env = ApproachGraspEnv(seed=0)
        env.reset(seed=6)
        self.state, self.rewards = env._state, ApproachConfig().rewards
        env.close()

    def test_hovering_gives_only_step_penalty(self):
        reward = compute_reward(self.state, self.state, Events(), self.rewards)
        self.assertAlmostEqual(reward, self.rewards.per_step)

    def test_early_end_costs_more_than_full_episode_of_step_penalty(self):
        end = compute_reward(self.state, self.state, Events(unreachable=True, terminated=True), self.rewards)
        whole_episode = ApproachConfig().max_steps * self.rewards.per_step
        self.assertLess(end, whole_episode)

    def test_getting_closer_than_before_is_rewarded(self):
        closer = replace(self.state, closest_m=self.state.closest_m - 0.01)
        self.assertGreater(compute_reward(self.state, closer, Events(), self.rewards), self.rewards.per_step)


def _rotate(quat, vector, inverse: bool = False) -> np.ndarray:
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, np.asarray(quat, dtype=float))
    matrix = rotation.reshape(3, 3)
    return (matrix.T if inverse else matrix) @ vector


class RunStoreTest(unittest.TestCase):
    def test_eval_rows_are_grouped_per_item(self):
        with tempfile.TemporaryDirectory() as folder:
            store = RunStore(Path(folder) / "rl.sqlite")
            row = EpisodeRow("eval", 10, "P004", "lying", "success", 12.0, 30, 5.0, 0.0, 1.0, 2.0, 3.0)
            store.start_run("run", "train", {}, 0)
            store.add_eval("run", "eval", 10, [row, EpisodeRow(**{**row.__dict__, "reason": "dropped"})])
            self.assertEqual(store.query("SELECT successes, episodes FROM evals"), [(1, 2)])
            self.assertEqual(store.query("SELECT COUNT(*) FROM episodes"), [(2,)])
            store.close()


if __name__ == "__main__":
    unittest.main()

"""일반 PPO · 잔차 RL 설정이 따로 동작하는지 (MUJOCO_GL=egl, PYTHONPATH 에 robot_control 필요)."""

from __future__ import annotations

import unittest
from dataclasses import replace

import numpy as np

from cobot2_sim.approach_config import PPO_PRODUCTS, ResidualRanges, ppo_config, residual7_config, residual_config
from cobot2_sim.approach_grasp_env import ACTION_SIZE, ApproachGraspEnv
from cobot2_sim.approach_rule import RuleController, RuleOffsets
from cobot2_sim.grasp_items import load_items
from cobot2_sim.grasp_plan import grip_width_at_m
from cobot2_sim.gym_residual import ResidualGraspGym, offsets_from_action


class PresetTest(unittest.TestCase):
    def test_presets_are_separate(self):
        ppo, residual = ppo_config(), residual_config()
        self.assertEqual(ppo.products, PPO_PRODUCTS)
        self.assertEqual(ppo.limits.tilt_rad, 0.0)
        self.assertEqual(ppo.limits.move_m, 0.005)
        self.assertEqual(residual.products, PPO_PRODUCTS)           # 초코비는 둘 다 뺌 (12-02)
        self.assertGreater(residual.limits.tilt_rad, 0.0)           # 잔차는 기울기 보정 칸 있음

    def test_rule_runs_with_tilt_channel_off(self):
        env = ApproachGraspEnv(ppo_config(), seed=0)
        try:
            env.reset(seed=1)
            action = RuleController(env).action()
            self.assertTrue(np.all(np.isfinite(action)))
            self.assertEqual(action[4], 0.0)
        finally:
            env.close()

    def test_rule_keeps_closing_once_started(self):
        """v1.3: 닫기 시작 뒤 손이 떠도(깊이 조건이 깨져도) 다시 열지 않는다."""
        env = ApproachGraspEnv(residual_config(), seed=0)
        try:
            env.reset(seed=1)
            rule = RuleController(env)
            self.assertEqual(rule.action()[5], -1.0)     # 시작 자세(물건 위)에서는 아직 안 닫음
            rule.closing = True
            self.assertEqual(rule.action()[5], 1.0)      # 높이 조건이 거짓이어도 계속 닫음
        finally:
            env.close()


class TeamMethodTest(unittest.TestCase):
    """기본 규칙 = DB 높이 + 실물 robot_control 과 같은 손끝 보정(open, 12-02) + 누운 둥근 = 중심 높이 + 모양별 닫기 폭 (+30° 는 꺼 둠)."""

    def test_defaults(self):
        env = ApproachGraspEnv(residual_config(), seed=0)
        try:
            env.reset(seed=1)
            self.assertAlmostEqual(env.grasp_depth(env.scene.items["P004"], "lying", 0.070), 0.035)
            self.assertEqual(env.grasp_tilt(env.scene.items["P006"], "lying"), 0.0)   # +30° 는 꺼 둠
            self.assertEqual(env.config.grip.height_source, "db")
            self.assertEqual(env.config.grip.tip_compensation, "open")
        finally:
            env.close()

    def test_width_at_grasp_height(self):
        items = load_items()
        self.assertAlmostEqual(grip_width_at_m(items["P004"], "lying", 0.070, 0.035, False), 0.070)
        self.assertAlmostEqual(grip_width_at_m(items["P004"], "lying", 0.070, 0.020, False), 0.0632, places=4)
        self.assertAlmostEqual(grip_width_at_m(items["P007"], "standing", 0.121, 0.020, False), 0.0607, places=4)
        self.assertAlmostEqual(grip_width_at_m(items["P006"], "lying", 0.078, 0.020, False), 0.0681, places=4)
        self.assertAlmostEqual(grip_width_at_m(items["P006"], "lying", 0.078, 0.020, True), 0.078)
        self.assertAlmostEqual(grip_width_at_m(items["P001"], "flat", 0.025, 0.015, False), 0.088)


class ResidualTest(unittest.TestCase):
    def test_zero_action_is_the_rule(self):
        self.assertEqual(offsets_from_action(np.zeros(ACTION_SIZE), ResidualRanges()), RuleOffsets())

    def test_full_action_stays_in_range(self):
        ranges = ResidualRanges()
        deep = offsets_from_action(np.ones(ACTION_SIZE), ranges)
        shallow = offsets_from_action(-np.ones(ACTION_SIZE), ranges)
        self.assertAlmostEqual(deep.depth_m, ranges.deeper_m)
        self.assertAlmostEqual(shallow.depth_m, -ranges.shallower_m)
        self.assertAlmostEqual(deep.force_shift, ranges.force_ratio_span)

    def test_one_decision_finishes_the_episode(self):
        gym = ResidualGraspGym()
        try:
            gym.reset(seed=3)
            _, _, terminated, truncated, info = gym.step(np.zeros(ACTION_SIZE))
            self.assertTrue(terminated and not truncated)
            self.assertIn(info["reason"], ("success", "unstable", "dropped", "missed", "knocked", "wrist_force",
                                           "unreachable", "time_limit"))
        finally:
            gym.close()


class LockBeforeTiltTest(unittest.TestCase):
    """v1.4: 기울여 잡는 물건(누운 초코비)은 0° 에서 잰 값으로 잠근 뒤 기울인다."""

    LYING_CHOCOBI_SEED = 100002     # 7종 설정 · 초코비만일 때 누운 자세로 놓이는 seed (맥 진단 20 · 30판에서 씀)

    def test_lying_hex_starts_flat_and_locks(self):
        config = replace(residual7_config(), products=("P006",))
        env = ApproachGraspEnv(config, seed=0)
        try:
            env.reset(seed=self.LYING_CHOCOBI_SEED)
            self.assertEqual(env.seen_pose, "lying")
            self.assertEqual(env.tilt, 0.0)                         # 시작 자세는 기울이지 않음
            self.assertIsNotNone(env.start_lock)
            rule = RuleController(env)
            self.assertIs(rule.locked, env.start_lock)              # 0° 에서 잰 값으로 처음부터 잠금
            self.assertGreater(rule.action()[4], 0.0)               # 규칙이 +30° 쪽으로 기울이기 시작
        finally:
            env.close()

    def test_untilted_items_keep_old_lock(self):
        env = ApproachGraspEnv(residual_config(), seed=0)
        try:
            env.reset(seed=1)
            self.assertIsNone(env.start_lock)                       # 기울이지 않는 물건은 v1.3 과 같음
            self.assertIsNone(RuleController(env).locked)
        finally:
            env.close()


if __name__ == "__main__":
    unittest.main()


class FullViewTest(unittest.TestCase):
    """v1.6: 관찰 자세 화면에 물건이 다 보이는 배치만 쓴다 (실물은 잘 보이게 놓음, 사용자 12-02)."""

    def test_reset_keeps_only_fully_visible_items(self):
        env = ApproachGraspEnv(residual7_config(), seed=0)
        views: list[bool] = []
        check = env.item_fully_in_view
        env.item_fully_in_view = lambda: views.append(check()) or views[-1]   # reset 중 관찰 자세 검사 결과 기록
        try:
            for seed in range(100_000, 100_005):
                views.clear()
                env.reset(seed=seed)
                self.assertTrue(views[-1], f"seed {seed}: 쓴 배치가 잘려 보임")
        finally:
            env.close()

    def test_full_view_check_can_be_turned_off(self):
        config = residual7_config()
        config = replace(config, randomization=replace(config.randomization, require_full_view=False))
        env = ApproachGraspEnv(config, seed=0)
        env.item_fully_in_view = lambda: self.fail("끄면 검사하지 않아야 함")
        try:
            env.reset(seed=100_000)
        finally:
            env.close()


class ResidualRound2Test(unittest.TestCase):
    """잔차 2차 (12-02 23:40): 깊이 +20 mm, 작업대 + 3 mm 제약, 미끄러짐 벌점."""

    def test_depth_range_and_table_clip(self):
        from cobot2_sim.approach_rule import TIP_ABOVE_TABLE_M
        from cobot2_sim.environment import TABLE_Z
        self.assertAlmostEqual(ResidualRanges().deeper_m, 0.020)
        rule = RuleController.__new__(RuleController)
        rule.offsets = RuleOffsets(depth_m=0.020)
        top = TABLE_Z + 0.012                                        # 높이 12 mm 물건
        self.assertAlmostEqual(rule._depth(0.0072, top), 0.012 - TIP_ABOVE_TABLE_M)   # 잘림
        rule.offsets = RuleOffsets()
        self.assertAlmostEqual(rule._depth(0.0072, top), 0.0072)      # 보정 0 = 규칙 그대로

    def test_slip_penalty(self):
        from cobot2_sim.gym_residual import residual_reward
        self.assertAlmostEqual(residual_reward(10.0, {"hand_change": (0.002, 1.0)}), 8.0)
        self.assertAlmostEqual(residual_reward(-3.0, {"hand_change": (float("nan"), float("nan"))}), -3.0)

    def test_time_limit_penalty(self):
        from cobot2_sim.gym_residual import TIME_LIMIT_PENALTY, residual_reward
        info = {"hand_change": (float("nan"), float("nan")), "reason": "time_limit"}
        self.assertAlmostEqual(residual_reward(-0.7, info), -0.7 - TIME_LIMIT_PENALTY)

    def test_tilt_offset_only_for_tilted_items(self):
        rule = RuleController.__new__(RuleController)
        rule.offsets = RuleOffsets(tilt_rad=0.17)
        self.assertEqual(rule._tilt_offset(0.0), 0.0)               # 안 기울이는 물건: 보정 무시
        self.assertAlmostEqual(rule._tilt_offset(0.52), 0.17)       # 누운 초코비 (+30°): 보정 적용

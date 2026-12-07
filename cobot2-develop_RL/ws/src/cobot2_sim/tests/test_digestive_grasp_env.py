import unittest

import numpy as np

from cobot2_sim.digestive_grasp_env import (DECIDE_AFTER_TEST, DECIDE_GRASP, OBS_SIZE,
                                            DigestiveGraspEnv, GraspConfig)
from cobot2_sim.grasp_scene import DIGESTIVE_MASS_G

KEEP = np.zeros(3)
REGRASP = np.array([-1.0, 0, 0])


def run(env: DigestiveGraspEnv, first_action) -> dict:
    env.step(first_action)
    _, _, terminated, _, info = env.step(KEEP)
    assert terminated
    return info


class DigestiveGraspEnvTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.nominal = DigestiveGraspEnv(GraspConfig(randomization=None))
        cls.random = DigestiveGraspEnv(GraspConfig())

    def test_observation_uses_db_values_and_starts_open_above_item(self):
        obs, _ = self.random.reset(seed=3)
        self.assertEqual(obs.shape, (OBS_SIZE,))
        np.testing.assert_allclose(obs[:3], [0.70, 1.06, DIGESTIVE_MASS_G / 1000], atol=1e-6)
        self.assertEqual(obs[3], DECIDE_GRASP)
        self.assertGreater(obs[5] * 110, 100.0)   # 최대 열림
        self.assertEqual(obs[6], 0.0)             # 안 잡힘

    def test_randomized_mass_stays_within_twenty_percent(self):
        for seed in range(5):
            self.random.reset(seed=seed)
            self.assertLessEqual(abs(self.random.actual.mass_kg / .225 - 1), 0.2 + 1e-9)

    def test_rule_baseline_succeeds_without_randomization(self):
        self.nominal.reset(seed=0)
        info = run(self.nominal, self.nominal.baseline_action())
        self.assertEqual(info["reason"], "success")

    def test_target_wider_than_item_is_not_gripped_and_not_lifted(self):
        self.nominal.reset(seed=0)
        width_d_plus_0 = np.array([0.0, 1.0, 0.0])
        info = run(self.nominal, width_d_plus_0)
        self.assertEqual(info["reason"], "not_gripped")

    def test_regrasp_returns_to_first_decision_at_most_twice(self):
        env = self.nominal
        env.reset(seed=0)
        for expected_regrasps in (1, 2):
            env.step(env.baseline_action())
            obs, reward, terminated, _, _ = env.step(REGRASP)
            self.assertFalse(terminated)
            self.assertEqual(obs[3], DECIDE_GRASP)
            self.assertEqual(env.regrasps, expected_regrasps)
        env.step(env.baseline_action())
        self.assertEqual(env.phase, DECIDE_AFTER_TEST)
        _, _, terminated, _, _ = env.step(REGRASP)   # 세 번째는 유지로 처리
        self.assertTrue(terminated)


if __name__ == "__main__":
    unittest.main()

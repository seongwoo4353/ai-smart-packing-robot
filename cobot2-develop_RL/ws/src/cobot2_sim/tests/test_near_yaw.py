"""기준선 v1.2: 시작 자세에서 다시 잰 윤곽으로 잡는 yaw 다시 맞추기 (MUJOCO_GL=cgl/egl, PYTHONPATH 에 robot_control 필요)."""

from __future__ import annotations

from dataclasses import replace
import math
import unittest

import mujoco
import numpy as np

from cobot2_sim.approach_config import PRESETS
from cobot2_sim.approach_grasp_env import ApproachGraspEnv
from cobot2_sim.grasp_frame import trusts_near_yaw, wrap
from cobot2_sim.grasp_items import load_items
from cobot2_sim.grasp_plan import top_view_size_m

ITEMS = load_items()
# residual · 오레오만에서 세운 오레오가 나오는 seed (v1.1 에서 처음 관찰 yaw 가 44° 틀려 time_limit, 12-02 맥 진단).
# v1.6 (화면에 다 보이는 배치만 · 물건 자세는 판마다 한 번) 에서도 세운 자세 [확인됨 12-02 23:08]. 배치는 바뀜
STANDING_OREO_SEED = 100005


class TrustsNearYawTest(unittest.TestCase):
    def test_standing_oreo_top_view_is_square(self):
        long_m, short_m = top_view_size_m(ITEMS["P002"], "end")
        self.assertAlmostEqual(long_m, short_m, places=3)

    def test_box_with_matching_outline_is_trusted(self):
        self.assertTrue(trusts_near_yaw(ITEMS["P002"], "end", (55.0, 53.0)))

    def test_half_seen_outline_is_not_trusted(self):
        self.assertFalse(trusts_near_yaw(ITEMS["P002"], "end", (75.0, 41.0)))   # 윗면 반쪽 (대각선)

    def test_hex_is_never_realigned(self):
        long_m, short_m = top_view_size_m(ITEMS["P006"], "standing")
        self.assertFalse(trusts_near_yaw(ITEMS["P006"], "standing", (long_m * 1000, short_m * 1000)))


class RealignInEnvTest(unittest.TestCase):
    def test_standing_oreo_grasp_faces_side_after_reset(self):
        env = ApproachGraspEnv(replace(PRESETS["residual"](), products=("P002",)))
        try:
            env.reset(seed=STANDING_OREO_SEED)
            self.assertEqual(env.pose, "end")
            self.assertLess(face_error_deg(env), 5.0)
        finally:
            env.close()


def face_error_deg(env: ApproachGraspEnv) -> float:
    """닫는 방향과 가장 가까운 상자 옆면 법선 사이 각 (0 = 면에 수직, 45 = 모서리)."""
    _, quat = env.scene.pose_of(env.data, env.product_id)
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, quat)
    close_dir = env.yaw + math.pi / 2
    return min(abs(math.degrees(wrap(close_dir - math.atan2(axis[1], axis[0]), math.pi)))
               for axis in rotation.reshape(3, 3).T if abs(axis[2]) < 0.5)


if __name__ == "__main__":
    unittest.main()

import unittest

import numpy as np

from cobot2_sim.check_plan import evaluate
from cobot2_sim.environment import scene_xml


class BoxSelectionTest(unittest.TestCase):
    def test_same_plan_coordinates_cross_different_walls_and_rims(self):
        # 아이셔츄의 바깥 끝은 x=273, y=115.5, z=102 mm.
        item = {"instance_id": "chew", "product_id": "P003",
                "place_center_mm": {"x": 210, "y": 100, "z": 90}}
        for box, outside in (("B001", [62, 0, 12]), ("B002", [13, 0, 0]),
                             ("B003", [0, 0, 2])):
            with self.subTest(box=box):
                result = evaluate({"box_id": box, "items": [item]}, seconds=0)
                self.assertEqual(result["box_id"], box)
                np.testing.assert_allclose(result["items"][0]["initial_outside_mm"],
                                           outside, atol=.001)

    def test_invalid_or_conflicting_box_selection(self):
        for plan, box in (({}, None), ({"box_id": "B000"}, None), ({"box_id": "B001"}, "B003")):
            with self.subTest(plan=plan, box=box), self.assertRaises(ValueError):
                scene_xml(plan=plan, box_id=box)


if __name__ == "__main__":
    unittest.main()

"""가상 학습을 실제 계획 설정(planner.yaml + 상자 자리)과 같게 (2026-12-01). ROS 없이 동작."""
from __future__ import annotations

import math
import os
from dataclasses import dataclass

from .bin_packing import Box, GripperSpec, PackingConfig
from .box_frame import box_poses_from_specs
from .grasp import MotionConfig, SceneObj, plan_item_motion
from .ontology import load_box_seed, seed_paths
from .planner import TippingConfig
from .transforms import BoxPose

PICK_M = (0.50, -0.15)           # 집는 자리(대표값). 놓는 자리의 도달 거리만 걸러지게 닿는 곳으로 둔다


@dataclass
class RealSetup:
    boxes: tuple
    grip: GripperSpec
    config: PackingConfig
    motion: MotionConfig
    poses: dict
    default_pose: BoxPose
    path: str

    def accept(self, box):
        """놓는 자리가 로봇이 닿는 곳인지 (계획 노드와 같은 계산)."""
        pose = self.poses.get(box.box_id, self.default_pose)
        tipping = TippingConfig(enabled=False)

        def ok(p, index):
            obj = SceneObj(p.item.instance_id, p.item.product_id, 1.0, *PICK_M, 0.05, 0.0)
            return plan_item_motion(index, p, obj, box, pose, self.grip, self.motion, 60.0, tipping).reachable
        return ok


def _flat(d, prefix=""):
    for k, v in d.items():
        if isinstance(v, dict):
            yield from _flat(v, f"{prefix}{k}.")
        else:
            yield prefix + k, v


def config_file():
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "planner.yaml")
    return os.path.normpath(here) if os.path.isfile(here) else os.path.join(os.path.dirname(seed_paths()[0]), "planner.yaml")


def real_setup(path=None):
    """planner.yaml 값. 파일이 없으면 예외 (다른 값으로 조용히 학습하지 않게)."""
    import yaml
    path = str(path) if path else config_file()
    seed = os.path.join(os.path.dirname(path), "mongo_seed.json")
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    p = dict(_flat(next(iter(data.values()))["ros__parameters"]))

    def pick(cls, prefix, names):
        return {n: p[f"{prefix}.{n}"] for n in names if f"{prefix}.{n}" in p and n in cls.__dataclass_fields__}
    grip = GripperSpec(**pick(GripperSpec, "gripper", ("max_open_mm", "min_grip_mm", "open_margin_mm", "finger_clearance_mm",
                                                      "finger_need_mm", "finger_width_mm", "grasp_depth_mm", "tool_gap_mm")))
    config = PackingConfig(**pick(PackingConfig, "packing", ("tolerance_mm", "height_margin_mm", "min_support_ratio",
                                                             "fragile_threshold")))
    m = pick(MotionConfig, "motion", ("table_z_m", "transit_clearance_mm", "release_gap_mm", "finger_axis", "reach_max_mm",
                                      "reach_min_mm", "enforce_negative_y"))
    if "motion.robot_base_in_shelf_m" in p:
        m["robot_base_in_shelf_m"] = tuple(p["motion.robot_base_in_shelf_m"])
    specs = load_box_seed(seed)
    boxes = tuple(sorted((Box(s.box_id, tuple(float(v) for v in (s.length, s.width, s.height))) for s in specs),
                         key=lambda b: (b.volume, b.box_id)))
    default = BoxPose(p["box_pose.x"], p["box_pose.y"], p["box_pose.z"], math.radians(p["box_pose.yaw_deg"]))
    return RealSetup(boxes, grip, config, MotionConfig(**m), box_poses_from_specs(specs), default, path)

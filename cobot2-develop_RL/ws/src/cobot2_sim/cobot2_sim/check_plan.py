"""Measure settling of a PackingPlan with the robot held at home (no renderer)."""

import argparse
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from .environment import box_inner_size, scene_xml, step_arm_servo, restore_home_after_viewer_reset
from .layout import bounds_in_box, outside_box_mm


def evaluate(plan, seconds=2.0):
    if not math.isfinite(seconds) or seconds < 0:
        raise ValueError("seconds must be finite and >= 0")
    xml, _, box_pose = scene_xml(plan=plan)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    restore_home_after_viewer_reset(model, data)
    dims = box_inner_size(model)
    keys = [row["instance_id"] for row in plan["items"]]

    def snapshot(key):
        lower, upper = bounds_in_box(model, data, key, box_pose)
        return outside_box_mm(lower, upper, dims)

    item_geoms = {model.geom(f"item_{key}_geom").id for key in keys}
    overlaps = {}
    for c in data.contact:
        if (c.geom1 in item_geoms or c.geom2 in item_geoms) and c.dist < -.001:
            pair = tuple(sorted(model.geom(g).name or f"geom_{g}" for g in (c.geom1, c.geom2)))
            overlaps[pair] = max(overlaps.get(pair, 0), -c.dist * 1000)
    before = {k: snapshot(k) for k in keys}
    initial = {k: data.body(f"item_{k}").xpos.copy() for k in keys}
    dofs = [model.joint(f"joint_{i}").dofadr[0] for i in range(1, 7)]
    step_arm_servo(model, data, dofs, round(seconds / model.opt.timestep))
    mujoco.mj_forward(model, data)
    items = []
    for key in keys:
        after = snapshot(key)
        delta = (data.body(f"item_{key}").xpos - initial[key]) * 1000
        items.append(dict(instance_id=key, initial_outside_mm=before[key].tolist(),
                          final_outside_mm=after.tolist(), center_xy_shift_mm=float(np.linalg.norm(delta[:2])),
                          center_z_shift_mm=float(delta[2])))
    return dict(box_id=plan["box_id"], box_inner_mm=(dims * 1000).tolist(), time_s=float(data.time), items=items,
                initial_penetrations_over_1mm=[dict(geoms=pair, depth_mm=float(depth))
                                                for pair, depth in sorted(overlaps.items())])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", required=True, type=Path)
    parser.add_argument("--seconds", type=float, default=2.0)
    args = parser.parse_args()
    print(json.dumps(evaluate(json.loads(args.plan.read_text()), args.seconds), indent=2))


if __name__ == "__main__":
    main()

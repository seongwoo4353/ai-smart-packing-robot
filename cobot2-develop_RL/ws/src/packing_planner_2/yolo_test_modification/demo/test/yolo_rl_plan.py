#!/usr/bin/env python3
"""저장한 YOLO 검출 데이터 → 강화학습 주문(JSONL) 만들기 / PPO 적재 계획 (로봇 · ROS 없이).

  yolo_rl_plan.py orders --detections d.json --output train.jsonl
  yolo_rl_plan.py plan   --detections d.json --checkpoint ppo_5mm.pt --output plan.json
"""
import argparse
import itertools
import json
import math
import os
import sys
import time
from dataclasses import replace
from pathlib import Path

PKG = Path(__file__).resolve().parents[2] / "ws/src/packing_planner"
sys.path.insert(0, str(PKG))
os.environ.setdefault("PACKING_PLANNER_CONFIG", str(PKG / "config"))

import yaml                                                                     # noqa: E402

from packing_planner.box_frame import box_poses_from_specs                      # noqa: E402
from packing_planner.grasp import SceneObj                                      # noqa: E402
from packing_planner.load_verify import spoken_name                             # noqa: E402
from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths  # noqa: E402
from packing_planner.perception_map import resolve_class                        # noqa: E402
from packing_planner.planner import PlannerConfig, plan_in_boxes                # noqa: E402
from packing_planner.transforms import BoxPose, yaw_from_quat                   # noqa: E402

PRODUCTS, BOXES = load_product_seed(*seed_paths()), load_box_seed(seed_paths()[0])
Y = yaml.safe_load((PKG / "config/planner.yaml").read_text())["planner"]["ros__parameters"]
CLASS_MAP = dict(zip(Y["perception"]["class_keys"], Y["perception"]["class_values"]))


def load(path):
    """YOLO 검출 JSON → 작업대 물건. 신뢰도가 낮거나 DB 에 없는 물건은 이유를 알리고 뺀다."""
    scene = []
    for o in json.loads(path.read_text())["objects"]:
        pid, _name, _note = resolve_class(o["class_name"] or o["product_id"], PRODUCTS, CLASS_MAP)
        if not pid or pid not in PRODUCTS:
            print(f"  제외 {o['class_name']}: DB 에 없음")
            continue
        if o["confidence"] < Y["min_confidence"]:
            print(f"  제외 {o['class_name']}: 점수 {o['confidence']} < {Y['min_confidence']}")
            continue
        q = tuple(o["quat_xyzw"])
        scene.append(SceneObj(o["instance_id"], pid, o["confidence"], *o["position_m"], yaw_from_quat(q),
                              tuple(o["measured_m"]), q, "YOLO"))
    if not scene:
        sys.exit("쓸 수 있는 YOLO 검출이 없습니다")
    return scene


def config(checkpoint="", mode="ppo"):
    g, m, b = Y["gripper"], Y["motion"], Y["box_pose"]
    c = PlannerConfig(mode=mode, phase=2, ppo_checkpoint=str(checkpoint), ppo_fallback=False,
                      box_poses=box_poses_from_specs(BOXES),
                      box_pose=BoxPose(b["x"], b["y"], b["z"], math.radians(b["yaw_deg"])))
    keep = lambda d, o: {k: v for k, v in d.items() if hasattr(o, k) and isinstance(v, (int, float, str, bool))}  # noqa: E731
    return replace(c, gripper=replace(c.gripper, **keep(g, c.gripper)), motion=replace(c.motion, **keep(m, c.motion)),
                   packing=replace(c.packing, **keep(Y["packing"], c.packing)), min_confidence=Y["min_confidence"])


def orders(args):
    scene = load(args.detections)
    lines = []
    for n in range(1, len(scene) + 1):
        for group in itertools.combinations(scene, n):      # 검출된 물건의 모든 부분 조합
            lines.append(json.dumps({"items": [{"instance_id": o.instance_id, "product_id": o.product_id, "shape": "box",
                                                "dims_mm": list(PRODUCTS[o.product_id].local_dims()),
                                                "weight_g": PRODUCTS[o.product_id].weight_g} for o in group]}))
    args.output.write_text("\n".join(lines) + "\n")
    print(f"YOLO 검출 {len(scene)}개 → 강화학습 주문 {len(lines)}개 ({args.output})")


def plan(args):
    scene = load(args.detections)
    order = {}
    for o in scene:
        order[o.product_id] = order.get(o.product_id, 0) + 1
    result = {}
    for label, cfg in (("강화학습(PPO)", config(args.checkpoint)), ("기존 알고리즘", config(mode="exact"))):
        t = time.monotonic()
        r = plan_in_boxes(order, scene, PRODUCTS, BOXES, cfg)
        sec = time.monotonic() - t
        print(f"\n[{label}] {'성공' if r.success else '실패'} {r.message} ({sec:.2f}초)")
        for it in r.items:
            p = it.placement
            print(f"  {it.sequence}. {spoken_name(PRODUCTS[it.product_id].product_name)}: 상자 {r.box.box_id} 자리 "
                  f"({', '.join(f'{v:.0f}' for v in p.pos_mm)}) 크기 ({', '.join(f'{v:.0f}' for v in p.size_mm)}) mm")
        for w in (r.box_traces if not r.success else []):
            print("   ", w)
        result[label] = {"success": r.success, "message": r.message, "seconds": round(sec, 3), "box": r.box.box_id if r.box else "",
                         "items": [{"instance_id": i.instance_id, "product_id": i.product_id, "pos_mm": list(i.placement.pos_mm),
                                    "size_mm": list(i.placement.size_mm)} for i in r.items]}
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=1))
    print(f"\n저장: {args.output}")
    return 0 if result["강화학습(PPO)"]["success"] else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("orders", "plan"):
        s = sub.add_parser(name)
        s.add_argument("--detections", type=Path, required=True)
        s.add_argument("--output", type=Path, required=True)
        if name == "plan":
            s.add_argument("--checkpoint", type=Path, required=True)
    args = ap.parse_args()
    return orders(args) if args.cmd == "orders" else plan(args)


if __name__ == "__main__":
    sys.exit(main())

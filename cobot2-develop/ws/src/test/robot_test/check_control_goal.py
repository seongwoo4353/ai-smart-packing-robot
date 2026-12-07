#!/usr/bin/env python3
"""계획 goal 이 제어(robot_control)에 받아지는지 로봇 없이 확인 (2026-11-29, 계획 파트).

계획이 주문마다 /pack goal(PackingPlan)을 만들고, 제어 robot_control.pack_plan.plan_goal 에 그대로 넣어 본다.
로봇 · ROS 노드 · MongoDB 없이 돈다 (상품 · 상자는 packing_planner config/mongo_seed.json).

  source /opt/ros/jazzy/setup.bash && source ~/cobot2/ws/install/setup.bash
  python3 check_control_goal.py                                   # 기본 주문 4개
  python3 check_control_goal.py --order 빼빼로:1 오레오:1 마이쮸:1 [--box B003]
  python3 check_control_goal.py --robot-yaml ~/cobot2/ws/src/robot_control/config/robot.yaml

결과: 주문마다 계획 상자 · 물건(세움 · 놓는 방법 · 벌림 · 쥐는 폭) · 제어 OK / FAIL 이유 · 상자 좌표계 · 경고
"""
import argparse
import json
import os
import sys
from dataclasses import replace
from types import SimpleNamespace as NS

KO = {"빼빼로": "P001", "오레오": "P002", "마이쮸": "P003", "몽쉘": "P004"}
DEFAULT_ORDERS = [   # (주문, 상자 고정 "" = 계획이 고름)
    ({"빼빼로": 1, "마이쮸": 1}, ""),                         # → 1호(B001), DB corners 로 더한 B001
    ({"빼빼로": 1, "오레오": 1, "마이쮸": 1}, ""),            # → 2호(B002)
    ({"빼빼로": 1, "오레오": 1, "마이쮸": 1}, "B003"),        # → 2-1호(B003) 상자 확인용 (상자 고정)
    ({"빼빼로": 1, "오레오": 1, "마이쮸": 1, "몽쉘": 1}, ""), # → B003, 몽쉘 밀어 놓기(push_down): 제어 동작 추가 전엔 FAIL
]


def parse_order(tokens):
    out = {}
    for t in tokens:
        name, _, n = t.partition(":")
        if name not in KO:
            sys.exit(f"모르는 물건: {name} (가능: {', '.join(KO)})")
        out[name] = int(n or 1)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--order", nargs="*", help="예: 빼빼로:1 마이쮸:1 (없으면 기본 주문 3개)")
    ap.add_argument("--robot-yaml", default="", help="제어 설정 (기본: 설치된 robot_control share)")
    ap.add_argument("--box", default="", help="상자 고정 (B001 | B002 | B003). 없으면 계획이 가장 작은 상자를 고름")
    ap.add_argument("--no-db-boxes", action="store_true",
                    help="robot.yaml 에 없는 상자(B001)를 DB corners 로 더하지 않음 (제어 원래 설정 그대로)")
    ap.add_argument("--box-frame", choices=["", "config", "plan"], default="",
                    help="robot.yaml pack.box_frame 을 이 값으로 바꿔서 시험 (파일은 안 바꿈)")
    a = ap.parse_args()

    try:
        from builtin_interfaces.msg import Time
        from packing_planner.box_frame import box_pose_from_corners
        from packing_planner.grasp import SceneObj
        from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
        from packing_planner.packing_planner_node import PlannerNode
        from packing_planner.planner import PlannerConfig, create_plan, plan_in_boxes
        from packing_planner.sim_scene import inventory_to_scene
        from packing_planner.transforms import yaw_from_quat
    except ImportError as e:
        sys.exit(f"packing_planner 를 못 찾음 ({e}) → source ~/cobot2/ws/install/setup.bash")
    try:
        from robot_control.config import default_config_path, load_config
        from robot_control.pack_plan import plan_goal
    except ImportError as e:
        sys.exit(f"robot_control 을 못 찾음 ({e}) → robot_control 빌드 후 source")

    products = load_product_seed(*seed_paths())
    boxes = load_box_seed(seed_paths()[0])
    seed = json.load(open(seed_paths()[0], encoding="utf-8"))
    poses = {b["box_id"]: box_pose_from_corners([(c["x"], c["y"], c["z"]) for c in b["corners"]],
                                                b["length"], b["width"])
             for b in (seed.get("Box") or seed.get("boxes")) if b.get("corners")}
    cfg = PlannerConfig(box_poses=poses, box_pose=next(iter(poses.values())))
    cfg = replace(cfg, motion=replace(cfg.motion, table_z_m=0.0348, finger_axis="x", enforce_negative_y=False))

    path = os.path.expanduser(a.robot_yaml) if a.robot_yaml else default_config_path()
    rc = load_config(path)
    if not a.no_db_boxes:
        from pack_control_sim.control_pack_server import add_missing_boxes, db_boxes_for_robot_yaml
        rc = add_missing_boxes(rc, db_boxes_for_robot_yaml(seed_paths()[0]))
    if a.box_frame:
        rc["pack"]["box_frame"] = a.box_frame
    print(f"제어 설정: {path} (box_frame={rc['pack']['box_frame']})")

    fake = NS(_cfg=cfg, _frame="shelf", get_clock=lambda: NS(now=lambda: NS(to_msg=Time)))
    fake._pick_pose = lambda o, s: PlannerNode._pick_pose(fake, o, s)

    orders = [(parse_order(a.order), a.box)] if a.order else DEFAULT_ORDERS
    bad = 0
    for inv, fixed in orders:
        objs, _ = inventory_to_scene(inv, products)
        scene = [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, yaw_from_quat(o.quat),
                          (0.0, 0.0, 0.0), o.quat, "PR-CHECK") for o in objs]
        want = {KO[k]: v for k, v in inv.items()}
        res = (create_plan(want, scene, products, boxes, cfg, "simple", fixed) if fixed
               else plan_in_boxes(want, scene, products, boxes, cfg))
        title = " + ".join(f"{k}{'' if v == 1 else f'×{v}'}" for k, v in inv.items()) + (f" (상자 {fixed} 고정)" if fixed else "")
        print(f"\n== {title} → 계획 {res.error_code} {res.box.box_id if res.box else '-'}")
        if not res.success:
            print(f"   {res.message}")
            bad += 1
            continue
        msg = PlannerNode._to_plan_msg(fake, res, "CHECK", "simple")
        for it in msg.items:
            print(f"   {it.sequence}. {it.product_id} 세움={it.tipped} 방법={it.place_method or '보통'} "
                  f"벌림={it.gripper_open_width_mm:.0f} 쥐는폭={it.gripper_grip_width_mm:.0f} mm")
        g = plan_goal(msg, rc, vision=False)
        if g.failure is None:
            print("   제어: OK")
        else:
            bad += 1
            print(f"   제어: FAIL {g.failure.reason_code} — {g.failure.message}")
        if g.box_frame is not None:
            print(f"   상자 좌표계: {g.box_frame.describe()}")
        for w in g.warnings:
            print(f"   경고: {w}")
    print(f"\n{len(orders) - bad}/{len(orders)} 주문을 제어가 받음")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())

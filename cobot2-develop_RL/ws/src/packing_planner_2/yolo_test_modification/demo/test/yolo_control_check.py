#!/usr/bin/env python3
"""저장한 YOLO 검출 → 강화학습 계획 → /pack 메시지 → 제어(robot_control) 검사 · 모의 실행. 로봇은 움직이지 않는다.

live 와 같은 코드(계획의 _to_plan_msg, check_tasks, 제어의 plan_goal · GoalRunner)를 쓰고 물건을 하나씩 보낸다.
"""
import argparse
import copy
import sys
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parent))
import yolo_rl_plan as Y                                                  # noqa: E402

from rclpy.serialization import serialize_message                          # noqa: E402
import rclpy.clock                                                        # noqa: E402
from packing_planner.motion_tasks import check_tasks, tasks_from_plan     # noqa: E402
from packing_planner.packing_planner_node import PlannerNode              # noqa: E402
from packing_planner.planner import plan_in_boxes                         # noqa: E402
from robot_control.config import load_config                              # noqa: E402
from robot_control.pack_plan import plan_goal                             # noqa: E402
from robot_control.pack_server import GoalRunner                          # noqa: E402


def check(label, cfg, scene, order, robot_cfg):
    r = plan_in_boxes(order, scene, Y.PRODUCTS, Y.BOXES, cfg)
    print(f"\n[{label}] 계획: {'성공' if r.success else '실패'} {r.message}")
    if not r.success:
        return False
    errs = check_tasks(tasks_from_plan(r, cfg.pose_for(r.box)), r.box.inner_mm, cfg.gripper, [],
                       enforce_negative_y=cfg.motion.enforce_negative_y)
    print(f"  계획 쪽 /pack 약속 검사: {'통과' if not errs else errs[:3]}")
    fake = NS(_cfg=cfg, _frame="shelf", get_clock=lambda: rclpy.clock.Clock())
    fake._pick_pose = lambda *a: PlannerNode._pick_pose(fake, *a)
    ok = not errs
    for it in r.items:
        one = copy.copy(r)
        one.items = [it]
        msg = PlannerNode._to_plan_msg(fake, one, "CHECK", "simple")
        serialize_message(msg)                                            # 실제로 보낼 때와 같은 변환
        goal = plan_goal(msg, robot_cfg)
        out = GoalRunner(robot_cfg, robot=None, gripper=None, camera=None).run(goal, lambda: False, lambda *a: None).result
        ok = ok and bool(out["success"])
        x, y = it.pick_obj.x_m * 1000, it.pick_obj.y_m * 1000
        print(f"  제어 {it.sequence}. {it.product_id} 집기 ({x:.0f}, {y:.0f}) → 상자 {tuple(round(v) for v in it.placement.pos_mm)}: "
              f"{'받아들임' if out['success'] else '거부 ' + str({k: v for k, v in out.items() if v and k != 'success'})[:300]}")
        for w in goal.warnings:
            print("     주의:", str(w)[:200])
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--detections", type=Path, required=True)
    ap.add_argument("--checkpoint", type=Path, required=True)
    args = ap.parse_args()
    scene, order = Y.load(args.detections), {}
    for o in scene:
        order[o.product_id] = order.get(o.product_id, 0) + 1
    robot_cfg = load_config(None)
    rl = check("강화학습(PPO)", Y.config(args.checkpoint), scene, order, robot_cfg)
    ex = check("기존 알고리즘", Y.config(mode="exact"), scene, order, robot_cfg)
    print(f"\n제어 연결: 강화학습 {'통과' if rl else '실패'} · 기존 알고리즘 {'통과' if ex else '실패'}")
    return 0 if rl else 1


if __name__ == "__main__":
    sys.exit(main())

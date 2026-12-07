#!/usr/bin/env python3
"""Capture a Phase 2 training order and check the Doosan control code in dry-run."""
import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import subprocess
import sys
from time import monotonic
from uuid import uuid4


def save_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    # Prevent overwriting captures or controller results from previous runs.
    with path.open("x", encoding="utf-8") as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2)
        stream.write("\n")


def build_order(order, scene, products, min_confidence=.6):
    from packing_planner.grasp import SceneObj
    from packing_planner.order_json import parse_order, resolve_order
    from packing_planner.perception_map import resolve_class
    from packing_planner.phase2 import SHAPES
    from packing_planner.planner import PlannerConfig, _prepare_items
    from packing_planner.transforms import yaw_from_quat

    if not scene["success"]:
        raise ValueError(scene["message"])
    objects, seen = [], set()
    frame = scene["header"]["frame_id"]
    for det in scene["objects"]:
        if det["confidence"] < min_confidence:
            continue
        label = det["product_id"] if det["product_id"] in products else det["class_name"]
        pid, _, _ = resolve_class(label, products, fuzzy_cutoff=1.)
        if not pid:  # Excludes box markers and products absent from the catalogue.
            continue
        ident = det["instance_id"]
        if not ident or ident in seen:
            raise ValueError(f"missing or duplicate instance ID: {ident!r}")
        seen.add(ident)
        if (det.get("frame_id") or frame) != "shelf":
            raise ValueError("expected detections in shelf frame; check camera-to-shelf calibration")
        p, q = det["pose"]["position"], det["pose"]["orientation"]
        quat = tuple(q[a] for a in ("x", "y", "z", "w"))
        dims = tuple(det["dimensions_m"][a] for a in ("x", "y", "z"))
        objects.append(SceneObj(ident, pid, det["confidence"], p["x"], p["y"], p["z"],
                                yaw_from_quat(quat), dims, quat))
    parsed = parse_order(order)
    counts, warnings = resolve_order(parsed, objects, {k: v.product_name for k, v in products.items()},
                                     min_confidence=min_confidence)
    if not counts:
        raise ValueError("no eligible items detected")
    items, _, notes = _prepare_items(counts, objects, products, PlannerConfig(
        phase=2, min_confidence=min_confidence))
    for item in items:
        if item.shape not in SHAPES or item.push_down:
            raise ValueError(f"{item.instance_id}: unsupported shape or push-down requires a separate test")
    # Keep only the fields the Phase 2 JSONL input contract understands.
    result = [{"instance_id": it.instance_id, "product_id": it.product_id,
               "dims_mm": it.dims_mm, "shape": it.shape, "weight_g": it.weight_g}
              for it in items]
    return {"order_id": parsed.order_id, "items": result}, warnings + notes


@contextmanager
def ros_node():
    import rclpy
    rclpy.init(args=[])
    node = rclpy.create_node("phase2_robot_test")
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def service(node, kind, name, request, timeout):
    import rclpy
    client = node.create_client(kind, name)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f"{name} not available")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError(f"{name} did not respond")
        result = future.result()
        if result is None:
            raise RuntimeError(f"{name} returned no result")
        return result
    finally:
        node.destroy_client(client)


def get_params(node, target, names, timeout):
    from rcl_interfaces.srv import GetParameters
    return service(node, GetParameters, f"{target}/get_parameters",
                   GetParameters.Request(names=names), timeout).values


def capture(args):
    from rcl_interfaces.msg import ParameterType
    from rosidl_runtime_py.convert import message_to_ordereddict
    from packing_interfaces.srv import PerceptionObjects
    from packing_planner.mongo_source import load_catalog
    from std_srvs.srv import Trigger

    for path in (args.output, args.capture_output):
        if path.exists():
            raise FileExistsError(path)
    if args.output.resolve() == args.capture_output.resolve():
        raise ValueError("capture and training outputs must be separate files")
    catalog = load_catalog(str(args.mongo_seed), str(args.ontology_seed))
    with ros_node() as node:
        observe, model, factory = get_params(
            node, "/perception", ["observe", "model_path", "detector_factory"], args.timeout)
        if observe.type != ParameterType.PARAMETER_BOOL or observe.bool_value:
            raise RuntimeError("start /perception with observe:=false; park the robot before collecting")
        if Path(model.string_value).name != "checkpoint_best_total.pth" or not factory.string_value:
            raise RuntimeError("configure checkpoint_best_total.pth and detector_factory on /perception")
        scan_id = f"TEST-{uuid4().hex[:12]}"
        scan = service(node, PerceptionObjects, "/perception/objects",
                       PerceptionObjects.Request(order_id=scan_id), args.timeout)
        if not scan.success:
            raise RuntimeError(scan.message)
        if args.microphone:
            for topic in ("/order", "/voice/command"):
                if node.get_subscriptions_info_by_topic(topic):
                    raise RuntimeError(f"{topic} has subscribers: use an isolated capture ROS domain")
            auto, = get_params(node, "/voice_order_node", ["auto_listen"], args.timeout)
            if auto.type != ParameterType.PARAMETER_BOOL or auto.bool_value:
                raise RuntimeError("start voice_order with auto_listen:=false")
            reply = service(node, Trigger, "/voice/order", Trigger.Request(), args.timeout)
            order = json.loads(reply.message)
            if order.get("order_status") != "ok":
                raise RuntimeError("microphone conversation did not produce an accepted order")
        elif args.order:
            order = json.loads(args.order.read_text(encoding="utf-8"))
        else:
            order = {"order_id": scan_id, "items": []}
    scene = message_to_ordereddict(scan)
    result, notes = build_order(order, scene, catalog.products)
    save_json(args.capture_output, {"order": order, "scene": scene, "notes": notes})
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        stream.write(json.dumps(result, ensure_ascii=False) + "\n")


def train(args):
    command = [sys.executable, "-m", "packing_planner.phase2_cli",
               "--train-orders", str(args.orders), "--output", str(args.output),
               "--updates", str(args.updates), "--batch", str(args.batch)]
    if args.eval_orders:
        command += ["--eval-orders", str(args.eval_orders)]
    else:
        command.append("--train-only")
    subprocess.run(command, check=True)


def preview(args):
    import rclpy
    from packing_interfaces.msg import PackingPlan
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rosidl_runtime_py.convert import message_to_ordereddict

    with ros_node() as node:
        plans = []
        node.create_subscription(PackingPlan, "/plan/preview", plans.append,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        end = monotonic() + args.timeout
        while monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(.25, max(0., end-monotonic())))
            if plans:
                plan = plans.pop()
                if plan.order_id != args.order_id:
                    continue
                if plan.method != "ppo" or not plan.items:
                    raise RuntimeError(f"order {plan.order_id} did not produce a complete PPO preview")
                save_json(args.output, message_to_ordereddict(plan))
                return
    raise TimeoutError(f"no preview received for {args.order_id}")


def control_check(args):
    from packing_interfaces.msg import PackingPlan
    from rosidl_runtime_py.set_message import set_message_fields
    from robot_control.config import load_config
    from robot_control.pack_plan import plan_goal
    from robot_control.pack_server import GoalRunner

    plan = PackingPlan()
    set_message_fields(plan, json.loads(args.plan.read_text(encoding="utf-8")))
    if plan.method != "ppo" or not plan.items:
        raise ValueError("expected a nonempty PPO PackingPlan")
    cfg = load_config(str(args.robot_config) if args.robot_config else None)
    goal = plan_goal(plan, cfg)
    feedback = []
    runner = GoalRunner(cfg, robot=None, gripper=None, camera=None)
    checked = runner.run(goal, lambda: False,
                         lambda item, count, stage: feedback.append(
                             {"instance_id": item, "completed": count, "stage": stage}))
    save_json(args.output, {"mode": "doosan_dry_run", "order_id": plan.order_id,
                            "result": checked.result, "warnings": goal.warnings, "feedback": feedback})
    return 0 if checked.result["success"] else 1


def positive(value):
    value = int(value)
    if value < 1:
        raise argparse.ArgumentTypeError("must be positive")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("capture", help="record hand-eye RGB-D and an optional microphone order")
    inputs = p.add_mutually_exclusive_group()
    inputs.add_argument("--order", type=Path)
    inputs.add_argument("--microphone", action="store_true")
    p.add_argument("--mongo-seed", type=Path, required=True)
    p.add_argument("--ontology-seed", type=Path, required=True)
    p.add_argument("--capture-output", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--timeout", type=positive, default=120)
    p.set_defaults(run=capture)
    p = sub.add_parser("train", help="train PPO offline on captured JSONL orders")
    p.add_argument("--orders", type=Path, required=True)
    p.add_argument("--eval-orders", type=Path)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--updates", type=positive, default=10)
    p.add_argument("--batch", type=positive, default=4)
    p.set_defaults(run=train)
    p = sub.add_parser("preview", help="save one known order's PPO plan from ROS2")
    p.add_argument("--order-id", required=True)
    p.add_argument("--timeout", type=positive, default=120)
    p.add_argument("--output", type=Path, required=True)
    p.set_defaults(run=preview)
    p = sub.add_parser("control-check", help="exercise Doosan planning and controller dry-run")
    p.add_argument("--plan", type=Path, required=True)
    p.add_argument("--robot-config", type=Path)
    p.add_argument("--output", type=Path, required=True)
    p.set_defaults(run=control_check)
    args = parser.parse_args()
    try:
        return args.run(args)
    except (RuntimeError, ValueError, OSError, subprocess.CalledProcessError) as exc:
        raise SystemExit(str(exc)) from exc


if __name__ == "__main__":
    sys.exit(main())

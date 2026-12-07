"""Reproducible CPU training and five-way evaluation, without ROS."""
import argparse
import csv
import json
from math import exp, isfinite, log
from pathlib import Path
from random import Random
from time import monotonic, perf_counter

import torch

from .bin_packing import Box, GripperSpec, Item, PackingConfig
from .ems_packing import ems_pack_best
from .exact_packing import exact_pack
from .phase2_baseline import fits, reference_plan
from . import phase2_reward as points
from .phase2 import PackingEnv, SHAPES, center_offset, objectives, occupied_volume
from .phase2_ppo import (TwoPolicy, episode_returns, load_policy, load_state, policy_parameters,
                         reset_critic, rollout, update, value_parameters)
from .phase2_setup import real_setup

BOXES = (Box("B001", (211, 180, 90)), Box("B002", (260, 170, 150)),
         Box("B003", (340, 245, 100)))
# 실제 계획 설정(planner.yaml)과 같게: 벌림 여유 15, 손가락 여유 15 (2026-11-30)
GRIP = GripperSpec(open_margin_mm=15.0, finger_clearance_mm=15.0)
CONFIG = PackingConfig(tolerance_mm=0)
EPISODE_SECONDS = 5.      # 학습 한 번이 이보다 오래 걸리면 못 담은 것으로 침
MAX_INVALID = 30          # 되짚기를 이만큼 하면 못 담은 것으로 침


def sample_order(rng, count):
    items = []
    for i in range(count):
        shape = rng.choice(SHAPES)
        x, y, z = (rng.randint(25, 75) for _ in range(3))
        if shape != "box":
            y = x
        items.append(Item(str(i), shape, (x, y, z), weight_g=rng.randint(30, 250), shape=shape))
    return items



def load_orders(path):
    """Read JSONL orders containing DB/CV-derived instance records."""
    orders = []
    for lineno, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        try:
            order = json.loads(line)
            items = []
            ids = set()
            for record in order["items"]:
                instance_id, product_id = record["instance_id"], record["product_id"]
                dims = tuple(float(d) for d in record["dims_mm"])
                shape = record.get("shape", "box")
                weight = float(record.get("weight_g", 0))
                if (not all(isinstance(key, str) and key.strip()
                            for key in (instance_id, product_id))
                        or instance_id in ids or len(dims) != 3
                        or not all(isfinite(d) and d > 0 for d in dims)
                        or shape not in SHAPES or not isfinite(weight) or weight < 0):
                    raise ValueError("invalid or duplicate item")
                ids.add(instance_id)
                items.append(Item(instance_id, product_id, dims, weight_g=weight, shape=shape))
            if not items:
                raise ValueError("empty order")
            orders.append(items)
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"{path}:{lineno}: {exc}") from exc
    if not orders:
        raise ValueError(f"{path}: no orders")
    return orders

def step_stats(policy, episodes):
    """(엔트로피, 무작위일 때 엔트로피, 고른 확률이 무작위의 몇 배인지)."""
    ent, uni, ratio = [], [], []
    with torch.no_grad():
        for s in (s for e in episodes for s in e):
            a, b, _, _ = policy.distributions(s[0], selected=s[1])
            ent.append(float(a.entropy()+b.entropy()))
            uni.append(log(len(s[0]))+log(len(s[0][int(s[1])])))
            ratio.append(float(a.log_prob(s[1])+b.log_prob(s[2]))+uni[-1])
    n = max(1, len(ent))
    return sum(ent)/n, sum(uni)/n, exp(sum(ratio)/n)


def train(args, orders=None):
    rng = Random(args.seed)
    torch.manual_seed(args.seed)
    setup = real_setup(getattr(args, "planner_yaml", None))
    policy = TwoPolicy()
    if getattr(args, "resume", None):          # 이전 모델에서 이어서 배움 (2026-12-01)
        data = torch.load(args.resume, map_location="cpu", weights_only=True)
        load_state(policy, data["model"])
        if data.get("reward") != points.VERSION:             # 점수 크기가 다른 모델의 가치망은 버린다
            reset_critic(policy)
    optimizer = torch.optim.Adam([{"params": policy_parameters(policy), "lr": args.lr},
                                  {"params": value_parameters(policy), "lr": 1e-3}])
    cache = {}                                  # 목적함수 개선 보상의 기준 배치 (주문 · 상자마다 한 번)

    def reference(items, box):
        return reference_plan(items, box, setup.grip, setup.config, setup.accept(box), cache=cache, objective=args.objective)
    fresh = True
    for grid in (10, 5):
        for epoch in range(args.updates):
            episodes, failed, done = [], [], []
            rewards = []
            invalid_actions = skipped = 0
            for _ in range(args.batch):
                items = rng.choice(orders) if orders else sample_order(rng, rng.randint(2, 4))
                # 쌓아야만 담기는 조합도 넣는다. 담을 수 있는지 확인되지 않은 조합은 --all-boxes 일 때만 (2026-12-01)
                boxes = [b for b in setup.boxes if (fits(items, b) if args.all_boxes else reference(items, b) is not None)]
                if not boxes:
                    skipped += 1
                    continue
                box = rng.choice(boxes)
                env = PackingEnv(items, box, setup.grip, setup.config, grid, accept=setup.accept(box))
                env.deadline = monotonic() + EPISODE_SECONDS
                env.objective, env.floor_first = args.objective, args.objective == "floor_j4"
                if args.improvement:
                    env.baseline = reference(items, box)
                history = rollout(env, policy, unloaded_penalty=points.FAIL/points.SCALE, max_invalid=MAX_INVALID)
                invalid_actions += env.invalid_actions
                if not history:
                    skipped += 1
                    continue
                episodes.append(history)
                done.append(not env.remaining)
                failed.append([bool(env.remaining) or not row["kept"] for row in env.trace])   # 막다른 길로 간 선택도 실패
                rewards.append(env.total_reward)
            result = None
            if episodes:
                if fresh and not getattr(args, "resume", None):       # 가치망을 실제 점수 크기에서 시작
                    flat = [g for e in episodes for g in episode_returns(e)]
                    reset_critic(policy, sum(flat)/len(flat))
                fresh = False
                result = update(policy, optimizer, episodes, epochs=args.ppo_epochs, recompute=True, critic_epochs=10,
                                failed=failed, target_kl=.05, push_failed=args.push_failed)
            loss, value_loss = result if result is not None else (None, None)
            entropy, uniform, times = step_stats(policy, episodes)
            early_stop = args.early_stop and value_loss is not None and value_loss <= 0.5
            yield {"data_source": "jsonl" if orders else "synthetic", "grid_mm": grid, "update": epoch+1,
                   "success": sum(done)/max(1, len(done)),
                   "reward": sum(rewards)/max(1, len(rewards)), "skipped": skipped, "loss": loss, "value_loss": value_loss,
                   "failed_choices": sum(map(sum, failed)), "choices": sum(map(len, failed)),
                   "invalid_actions": invalid_actions, "entropy": entropy, "entropy_uniform": uniform,
                   "times_uniform": times, "early_stop": early_stop}
            if (epoch+1) % 25 == 0 or epoch+1 == args.updates or early_stop:       # 중간에 멈춰도 남게
                save_model(policy, args, grid)
            if early_stop:
                break


def save_model(policy, args, grid):
    path = args.output / f"ppo_{grid}mm.pt"
    torch.save({"model": policy.state_dict(), "grid_mm": grid, "objective": args.objective, "reward": points.VERSION},
               path.with_suffix(".tmp"))
    path.with_suffix(".tmp").replace(path)


def evaluate(args, orders=None):
    rng = Random(args.seed+1)
    policies = {grid: load_policy(args.output / f"ppo_{grid}mm.pt") for grid in (10, 5)}
    rows, scenes = [], []
    setup = real_setup(getattr(args, "planner_yaml", None))
    if orders is None:
        orders = [sample_order(rng, 2 + index % 3) for index in range(args.orders)]
    for index, items in enumerate(orders):
        for method, grid, offset in (("EMS+B&B", 0, False), ("EMS+B&B+Offset", 0, True),
                                     ("PPO 10mm", 10, False), ("PPO 10→5mm", 5, False),
                                     ("PPO 10→5mm+Offset", 5, True)):
            start = perf_counter()
            row = {"order": index, "method": method, "success": False, "box": "",
                   "violations": 0, "j1": "", "j2": "", "j3": "", "j4": "", "void_ratio": ""}
            for box in setup.boxes:
                env = PackingEnv(items, box, setup.grip, setup.config, grid or 5, accept=setup.accept(box))
                env.objective, env.floor_first = args.objective, args.objective == "floor_j4"
                if grid:
                    rollout(env, policies[grid], greedy=True)
                    if env.remaining:
                        continue
                else:
                    # Use the same conservative gripper filter while searching.
                    grip = GripperSpec(finger_clearance_mm=setup.grip.finger_need_mm+setup.grip.open_margin_mm/2)
                    initial = ems_pack_best(items, box, grip, setup.config)
                    def accept(placements):
                        return all(env.verify(p, placements[:i]) for i, p in enumerate(placements))

                    if initial.complete and accept(initial.placements):
                        incumbent = initial
                    else:
                        incumbent = None
                    def errors(placements, _box):
                        return [] if accept(placements) else ["placement constraints"]

                    sol = exact_pack(items, box, grip, setup.config, incumbent, .2, accept=errors)
                    if sol is None:
                        continue
                    env.placed = sol.placements
                placed = center_offset(env) if offset else env.placed
                if not all(env.verify(p, placed[:i]) for i, p in enumerate(placed)):
                    row["violations"] += 1
                    continue
                j1, j2, j3, j4 = objectives(placed)
                row.update(success=True, box=box.box_id, j1=j1, j2=j2, j3=j3, j4=j4,
                           void_ratio=max(0., 1-sum(map(occupied_volume, placed))/box.volume))
                if offset and index == 0:
                    scenes.append({"method": method, "box": box.inner_mm, "grid": grid or 5,
                                   "before": [geometry(p) for p in env.placed],
                                   "after": [geometry(p) for p in placed]})
                break
            row["seconds"] = perf_counter()-start
            rows.append(row)
    return rows, scenes


def geometry(p):
    from .phase2 import footprint
    return {"id": p.item.instance_id, "xy": list(footprint(p).exterior.coords),
            "bottom": p.pos_mm[2], "top": p.top}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--updates", type=int, default=500)
    parser.add_argument("--lr", type=float, default=1e-3, help="정책 학습률")
    parser.add_argument("--ppo-epochs", type=int, default=8, help="모은 데이터로 갱신하는 횟수")
    parser.add_argument("--push-failed", type=int, default=0, help="실패한 선택이 내려갈 때까지 더 내리는 최대 횟수. 가상 학습에서는 학습을 막아 기본 끔 (2026-12-01 비교)")
    parser.add_argument("--planner-yaml", type=Path, help="실제 설정 파일 (기본: 패키지 config/planner.yaml)")
    parser.add_argument("--objective", choices=("floor_j4", "j1234"), default="floor_j4")
    parser.add_argument("--resume", type=Path, help="continue from this checkpoint")
    parser.add_argument("--batch", type=int, default=32)
    parser.add_argument("--orders", type=int, default=6, help="number of synthetic evaluation orders")
    parser.add_argument("--train-orders", type=Path, help="training order JSONL")
    parser.add_argument("--eval-orders", type=Path, help="held-out order JSONL")
    parser.add_argument("--early-stop", action="store_true", help="가치망 오차 0.5 이하면 멈춤 (기본 끔: 정책이 배우기 전에 멈출 수 있음)")
    parser.add_argument("--all-boxes", action="store_true", help="담을 수 있는지 확인되지 않은 (주문, 상자)도 학습에 넣음")
    parser.add_argument("--no-improvement", dest="improvement", action="store_false", help="목적함수 개선 보상 끔 (비교용)")
    parser.add_argument("--train-only", action="store_true", help="skip five-way evaluation")
    args = parser.parse_args()
    if min(args.updates, args.batch, args.orders) < 1:
        parser.error("counts must be positive")
    try:
        training = load_orders(args.train_orders) if args.train_orders else None
        evaluation = load_orders(args.eval_orders) if args.eval_orders else None
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(1)
    with (args.output / "training.jsonl").open("w") as log:
        for metrics in train(args, training):
            log.write(json.dumps(metrics) + "\n")
            log.flush()
    if args.train_only:
        return
    rows, scenes = evaluate(args, evaluation)
    with (args.output / "evaluation.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.output / "scenes.json").write_text(json.dumps(scenes))


if __name__ == "__main__":
    main()

"""Bridge the PPO planner into the existing PlanResult and motion contracts."""
import os
from contextlib import nullcontext
from dataclasses import replace
from time import monotonic

from .planner import INVALID_PLAN, OK, PlanResult


def model_id(path):
    """모델 파일 내용의 짧은 번호 (어느 모델로 돌렸는지 기록)."""
    import hashlib
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()[:12]


def tall_ok(p, box, pose, cfg):
    """상자 벽을 넘을 때 손끝 높이가 그 거리의 팔 높이 한도 안인지 (제어 pack_plan 과 같은 한도, 2026-12-01 시뮬에서 확인).
    키 큰 물건은 가까운 자리에만 놓을 수 있다. 제어 패키지가 없으면 검사하지 않는다."""
    try:
        from robot_control.config import load_config
        from robot_control.reach import ArmModel, horizontal_distance_mm, max_tcp_z_mm
    except ImportError:
        return True
    if not hasattr(tall_ok, "cache"):
        import os
        c = load_config(os.environ.get("ROBOT_CONFIG") or None)     # 시뮬: 제어와 같은 robot_sim.yaml (실행 스크립트가 넘김, 2026-12-02)
        tall_ok.cache = (ArmModel.from_config(c), float(c["approach"]["clearance_mm"]), float(c["approach"]["reach_margin_mm"]),
                         float(c["gripper"]["grasp_depth_max_mm"]), float(c["gripper"]["grasp_depth_ratio"]))
    arm, clearance, margin, depth, ratio = tall_ok.cache
    from .transforms import box_to_shelf
    x, y, _ = box_to_shelf(pose, (p.pos_mm[0] + p.size_mm[0]/2, p.pos_mm[1] + p.size_mm[1]/2, 0.0))
    h = p.item.dims_mm[2]
    need = pose.z*1000 + box.inner_mm[2] + h - min(depth, ratio*h) + clearance
    return need <= max_tcp_z_mm(horizontal_distance_mm(x*1000, y*1000), arm) - margin


def record_episode(folder, history, box, planned, env, cfg, left=()):
    """이번에 고른 자리(정책의 선택)를 저장한다. 로봇 결과가 나오면 demo/test/real_rl_update.py 가 이것으로 배운다."""
    import time
    from pathlib import Path

    import torch
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"ep_{time.time_ns()}.pt"
    rows = [(s, t) for s, t in zip(history, env.trace) if t["kept"]]      # 되짚어 버린 선택은 로봇 결과가 없으므로 빼고 남김
    torch.save({"box": box.box_id, "inner_mm": list(box.inner_mm), "greedy": bool(cfg.ppo_greedy), "objective": cfg.ppo_objective,
                "model": model_id(cfg.ppo_checkpoint), "improvement_used": env.baseline is not None,
                "ids": [it.instance_id for it in planned], "trace": [t for _, t in rows],
                "left": [it.instance_id for it in left],        # 상자에 다 안 들어가 계획하지 못한 물건 (못 담음 벌점, 2026-12-02)
                "sizes": [[float(v) for v in it.placement.size_mm] for it in planned], "items": [it.product_id for it in planned],
                "positions": [[float(v) for v in it.placement.pos_mm] for it in planned],
                "steps": [{"rows": rows, "i": int(i), "j": int(j), "logp": logp, "value": value, "reward": float(reward)}
                          for rows, i, j, logp, value, reward in (s for s, _ in rows)]}, path.with_suffix(".tmp"))
    path.with_suffix(".tmp").replace(path)


def plan_ppo(items, objects, boxes, cfg, warnings, table_height, preferred_box, fixed=(), in_box=0, explore=False):
    """fixed: 상자에 이미 있는 배치 + 막힌 자리 (다시 적재 · 재계획). in_box: 그중 실제 물건 수.
    explore: 실제 로봇 학습. 정책에서 자리를 뽑고(제약을 통과한 자리 중에서만) 그 선택을 cfg.ppo_learn_dir 에 남긴다."""
    if not cfg.ppo_checkpoint:
        return PlanResult(False, INVALID_PLAN, "PPO 체크포인트 경로가 필요합니다", warnings=warnings)
    try:
        import torch

        from .phase2 import PackingEnv, center_offset, cost, dependencies, floor_j4, occupied_volume
        from .phase2_baseline import reference_plan
        from .phase2_ppo import load_policy, rollout
        policy = load_policy(cfg.ppo_checkpoint)
    except (ImportError, OSError, RuntimeError, KeyError, ValueError) as exc:
        return PlanResult(False, INVALID_PLAN, f"PPO 초기화 실패: {exc}", warnings=warnings)

    from .grasp import plan_item_motion
    from .planner import PPO_TIP_SHAPES, _items_for_box, tip_eligible
    # 눕힌 배치 후보 (2026-12-02 A): PPO_LYING=on 이고 planner.yaml tipping.enabled 일 때만 (실물 기본 off, 시뮬 스크립트가 켬)
    lying = os.environ.get("PPO_LYING", "off") == "on" and cfg.tipping.enabled
    packing_cfg = replace(cfg.packing, allow_tipping=True) if lying else cfg.packing
    from .validator import validate_plan

    fixed = list(fixed)
    budget = cfg.ppo_time_budget_s / max(1, len(boxes))      # 상자마다 나눠 쓴다
    traces = []
    partial = []        # 어느 상자에도 다 안 들어갈 때: (담은 수, 바닥 · J4, 상자, 환경, 선택 기록) → 가장 많이 담는 배치로 일부만 적재
    for box in sorted(boxes, key=lambda b: (b.volume, b.box_id)):
        box_items = _items_for_box(items, objects, cfg, box)
        pose = cfg.pose_for(box)
        tipping = cfg.tipping if lying else replace(cfg.tipping, enabled=False)
        if lying:                                        # 눕힌 배치도 후보로 (2026-12-02 A, 제어가 밀어 눕힘)
            # 작업대에 누운 물건(2026-12-03)은 누운 채로만: 제어가 지금 자세 그대로 집어 놓음 (다시 세우는 동작 없음)
            box_items = [replace(i, allow_tipping=tip_eligible(i, cfg.packing, PPO_TIP_SHAPES) and not i.table_lying)
                         for i in box_items]

        def motion(p, sequence):
            return plan_item_motion(sequence, p, objects[p.item.instance_id], box, pose,
                                    cfg.gripper, cfg.motion, table_height, tipping)

        try:
            deadline = monotonic() + budget
            lexi = cfg.ppo_objective == "floor_j4"

            def attempt(greedy, floor, stuck=False):
                env = PackingEnv(box_items, box, cfg.gripper, packing_cfg, cfg.ppo_grid_mm,
                                 accept=lambda p, index: tall_ok(p, box, pose, cfg) and motion(p, index).reachable)
                env.objective, env.floor_first = cfg.ppo_objective, floor
                env.start_from(fixed)
                env.deadline, env.real_scale = (monotonic() + max(1.0, budget / 3)) if stuck else deadline, explore
                env.baseline = base
                return env, rollout(env, policy, greedy=greedy, stop_when_stuck=stuck)

            base = None                                 # 실제 로봇 학습: 목적함수 개선 보상의 기준 배치 (못 구하면 개선 보상 없음)
            if explore and not fixed:
                try:
                    base = reference_plan(box_items, box, cfg.gripper, cfg.packing,
                                          lambda p, index: tall_ok(p, box, pose, cfg) and motion(p, index).reachable,
                                          objective=cfg.ppo_objective, seconds=min(1.0, budget / 3))
                except Exception as exc:                # 보상 계산 때문에 계획이 멈추지 않게
                    traces.append(f"{box.box_id}: 기준 배치 없음 ({exc})")
            found = []                                  # (목적함수, 환경, 선택 기록, 배치)
            plans = ([(cfg.ppo_greedy, lexi), *[(False, lexi)]*5, *[(False, False)]*4] if explore else
                     [(True, True), (False, True), (False, True), (False, True), (True, False)] if lexi else [(True, False)])
            with (nullcontext() if explore else torch.random.fork_rng(devices=[])):
                if not explore:
                    torch.manual_seed(0)                # 로봇을 다시 움직일 때 같은 장면이면 같은 배치
                for greedy, floor in plans:
                    try:
                        env, history = attempt(greedy, floor)
                        if env.remaining:
                            continue
                        # 이미 담긴 물건이 있으면 자리를 옮기지 않는다
                        placements = center_offset(env) if cfg.ppo_offset and not fixed and not explore \
                            else env.placed[len(fixed):]
                    except ValueError as exc:           # 시간 제한 → 지금까지 찾은 것으로
                        traces.append(f"{box.box_id}: {exc}")
                        break
                    found.append((floor_j4([*fixed, *placements], box), env, history, placements))
                    if explore:
                        break
            if not found:
                traces.append(f"{box.box_id}: 후보 탐색 한도 내 전체 적재 해 미발견")
                if not fixed:                           # 일부 적재 후보: 놓을 자리가 없으면 멈추고 거기까지 (학습 · 평가 모두)
                    try:
                        with (nullcontext() if explore else torch.random.fork_rng(devices=[])):
                            if not explore:
                                torch.manual_seed(0)
                            env, history = attempt(cfg.ppo_greedy or not explore, lexi, stuck=True)
                        if env.placed:
                            partial.append((len(env.placed), floor_j4(env.placed, box), box, env, history))
                    except ValueError as exc:
                        traces.append(f"{box.box_id}: 일부 적재 탐색 실패 ({exc})")
                continue
            (cells, j4), env, history, placements = min(found, key=lambda f: f[0]) if lexi else found[0]
            env.deadline = None
            planned = [motion(p, in_box + i) for i, p in enumerate(placements, 1)]
            errors = validate_plan(planned, box, cfg.gripper, cfg.packing, cfg.motion,
                                   fixed, placement_ok=env.verify)
            if errors:
                traces.extend(errors)
                continue
            if explore:
                record_episode(cfg.ppo_learn_dir, history, box, planned, env, cfg)
            if preferred_box and preferred_box != box.box_id:
                warnings = [*warnings, f"요청 상자 {preferred_box} 대신 {box.box_id} 선택"]
            return PlanResult(True, OK, f"[PPO] {box.box_id}: {len(planned)}개 적재 (바닥 {-cells}칸, J4 {j4:.3f})",
                              box=box, items=planned, method="ppo", warnings=warnings,
                              box_traces=traces, support_dependencies=dependencies([*fixed, *placements]),
                              validation=["배치 형상, 지지, 수직 접근, 파지 여유 및 기존 도달 범위 통과"],
                              utilization=sum(map(occupied_volume, [*fixed[:in_box], *placements]))/box.volume,
                              score=cost([*fixed, *placements], box))
        except (ArithmeticError, ValueError) as exc:
            traces.append(f"{box.box_id}: PPO 검증 실패: {exc}")
    if partial:                                         # 다 담는 상자가 없음 → 가장 많이 담는 배치 (남는 물건은 못 담음 벌점)
        for count, (cells, j4), box, env, history in sorted(partial, key=lambda f: (-f[0], f[1])):
            pose = cfg.pose_for(box)
            tipping = cfg.tipping if lying else replace(cfg.tipping, enabled=False)
            placements = env.placed
            planned = [plan_item_motion(in_box + i, p, objects[p.item.instance_id], box, pose, cfg.gripper, cfg.motion,
                                        table_height, tipping) for i, p in enumerate(placements, 1)]
            env.deadline = None
            if validate_plan(planned, box, cfg.gripper, cfg.packing, cfg.motion, fixed, placement_ok=env.verify):
                continue
            left = list(env.remaining)
            if explore:
                record_episode(cfg.ppo_learn_dir, history, box, planned, env, cfg, left)
            leftover = {}
            for it in left:
                leftover[it.product_id] = leftover.get(it.product_id, 0) + 1
            return PlanResult(True, OK, f"[PPO] {box.box_id}: {len(planned)}개 적재, {len(left)}개는 상자에 안 들어감 (바닥 {-cells}칸)",
                              box=box, items=planned, method="ppo", warnings=[*warnings, f"상자에 안 들어가는 물건 {len(left)}개"],
                              box_traces=traces, support_dependencies=dependencies(placements), leftover=leftover,
                              validation=["일부 적재: 배치 형상, 지지, 수직 접근, 파지 여유 통과"],
                              utilization=sum(map(occupied_volume, placements))/box.volume, score=cost(placements, box))
    return PlanResult(False, INVALID_PLAN, "PPO 탐색에서 전체 주문의 검증된 배치를 찾지 못했습니다",
                      method="ppo", warnings=warnings, box_traces=traces, validation=traces[:])

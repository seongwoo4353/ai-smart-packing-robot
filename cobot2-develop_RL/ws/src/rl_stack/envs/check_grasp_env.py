#!/usr/bin/env python3
"""GraspEnv(v4 · v5 · v6) 점검 (학습 전): Gym 형식 · 규칙 스크립트 · 무작위 동작 점수와 물품별 성공률.

규칙 스크립트 = 비교 기준. 실물처럼 인식값(env.p_*)만 씀 — 진짜 위치 · 방향은 모름.
  인식 중심까지 길이 방향으로 앞뒤 이동 + 인식 방향에 맞춰 회전 → 닫았을 때 손끝이 윗면 30mm 아래(낮은 물품은 높이 − 4mm)인 높이로 →
  잡는 높이의 인식 폭 − SQUEEZE_MM 로 쥐기 → 들기 → 유지
강화학습은 이 규칙보다 성공률 · 점수가 높아야 의미가 있음.
실행: cd rl_stack && env -u PYTHONPATH ~/rl_venv/bin/python -m envs.check_grasp_env [--n 5]
"""
from __future__ import annotations

import argparse
import math
import time
from collections import defaultdict

import numpy as np

from envs.grasp_env import DEPTH_MAX, NAMES, GraspEnv
from sim.scene import TCP_Z
from envs.grasp_env import MOVE_STEP
from sim.tcp_controller import MAX_DPOS, MAX_DYAW

SQUEEZE_MM = 4.0


def scripted(obs, env: GraspEnv):
    """규칙 동작 (인식값만 사용). 반환 action (4,), v6 은 회전 칸 뺀 (3,)."""
    a = _scripted4(obs, env)
    return a[[0, 1, 3]] if env.v6 else a


def _scripted4(obs, env: GraspEnv):
    s = env._measure()
    a0 = float(np.clip(-s["s"] / MOVE_STEP, -1.0, 1.0)) if env.stage == 0 else 0.0   # 인식 중앙으로 앞뒤 이동
    goal = env.p_yaw + math.pi / 2                          # 손가락 닫히는 축 = 인식 폭 방향
    dyaw = s["tcp_yaw"] - goal
    dyaw = math.atan2(math.sin(2 * dyaw), math.cos(2 * dyaw)) / 2      # 180° 대칭 → 가까운 쪽
    a2 = float(np.clip(-dyaw / MAX_DYAW, -1, 1))
    depth = min(DEPTH_MAX, env.p_size[2] - 0.004)
    w_c = env.contact_width(depth)                          # 잡는 높이의 인식 폭 (m)
    tcp_goal = env.p_top - depth + (env.tip_len(w_c * 1000) - TCP_Z)
    w_open = 1.0
    w_grip = env.width_to_action(w_c * 1000 - SQUEEZE_MM)       # v6 은 행동 범위가 인식 폭 − 10mm 부터
    z = float(s["tcp"][2])
    if env.t == 0:
        env._closing = False                               # 판마다 초기화 (한 번 쥐기 시작하면 다시 안 엶)
    if env.stage == 0:
        if not env._closing:
            if abs(s["s"]) > 0.0015 or (abs(dyaw) > math.radians(2) and not env.v6):   # 먼저 중앙으로 · 방향 맞추기 (v6 회전 없음)
                return np.array([a0, 0.0, a2, w_open])
            if z > tcp_goal + 0.0005:                       # 내려가기 (가까우면 천천히)
                return np.array([a0, -float(np.clip((z - tcp_goal) / MAX_DPOS, 0.05, 1.0)), a2, w_open])
            env._closing = True
        return np.array([a0, 0.0, 0.0, w_grip])             # 쥐기 (계속)
    if env.v5:                                             # v5: 목표 높이까지만 들고 그 높이에서 유지
        z_goal = env.tcp_z_grasp + env.lift_target
        gain = 1.0 if env.stage == 1 else 0.3             # 유지 중엔 차이의 30% 씩 (한 번에 맞추면 팔이 늦게 따라와 출렁임)
        return np.array([a0, float(np.clip(gain * (z_goal - z) / MAX_DPOS, -1.0, 1.0)), 0.0, w_grip])
    if env.stage == 1:
        return np.array([a0, 1.0, 0.0, w_grip])             # 들기
    return np.array([a0, 0.0, 0.0, w_grip])                 # 유지


def run(env, policy, n, seed0, product=None):
    out = []
    rng = np.random.default_rng(seed0)
    for k in range(n):
        obs, info = env.reset(seed=seed0 + k, options={"product": product} if product else None)
        ret = 0.0
        while True:
            a = policy(obs, env) if policy else rng.uniform(-1, 1, env.action_space.shape[0])
            obs, r, term, trunc, info = env.step(a)
            ret += r
            if term or trunc:
                break
        out.append(dict(pid=info["product"], ret=ret, ok=info["success"], stage=info["stage"], steps=env.t,
                        rw=info["episode_rewards"]))
    return out


def report(name, out):
    rets = [o["ret"] for o in out]
    print(f"\n[{name}] 평균 점수 {np.mean(rets):6.1f} (최소 {min(rets):.1f}, 최대 {max(rets):.1f}), "
          f"성공 {sum(o['ok'] for o in out)}/{len(out)}, 평균 길이 {np.mean([o['steps'] for o in out]):.0f}스텝")
    keys = sorted({k for o in out for k in o["rw"]})
    print("   보상 내역(평균): " + ", ".join(f"{k} {np.mean([o['rw'].get(k, 0) for o in out]):+.2f}" for k in keys))
    by = defaultdict(list)
    for o in out:
        by[o["pid"]].append(o)
    print("   물품별: " + " | ".join(f"{NAMES[p]} {sum(o['ok'] for o in v)}/{len(v)} ({np.mean([o['ret'] for o in v]):.0f}점)"
                                  for p, v in sorted(by.items())))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=5, help="물품별 판 수 (규칙)")
    ap.add_argument("--env", default="v4", choices=("v4", "v5", "v6"), help="환경 버전")
    args = ap.parse_args()
    from stable_baselines3.common.env_checker import check_env
    env = GraspEnv(version=args.env)
    check_env(env, warn=True)
    print(f"① Gym 형식 검사 통과 ({args.env}: State {env.observation_space.shape[0]}, Action {env.action_space.shape[0]})")
    if env.v6:
        print("   v6 시작 방향 어긋남 최대: " + " · ".join(f"{NAMES[p]} ±{math.degrees(env.yaw_max(p)):.1f}°" for p in env.products))
    t = time.time()
    good = []
    for i, pid in enumerate(env.products):
        good += run(env, scripted, args.n, 1000 + 100 * i, product=pid)
    el = time.time() - t
    report(f"② 규칙 스크립트 (물품별 {args.n}판)", good)
    rand = run(env, None, 12, 5000)
    report("③ 무작위 동작 (12판)", rand)
    print(f"\n속도: {sum(o['steps'] for o in good) / el:.0f} 스텝/s (1코어, 이동 시간 포함)")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""(v4 GraspEnv) 학습과 따로, 중간 저장본(models/checkpoints/ppo_lift_*_steps.zip)이 생길 때마다 자동으로 시험 · 재생.

학습 중인 프로세스는 건드리지 않음 (저장된 파일만 읽음). 다른 터미널에서 실행:
  env -u PYTHONPATH ~/rl_venv/bin/python -m envs.watch_checkpoints                # 새 저장본마다 시험 5판
  env -u PYTHONPATH ~/rl_venv/bin/python -m envs.watch_checkpoints --watch        # + MuJoCo 창에서 한 판
  env -u PYTHONPATH ~/rl_venv/bin/python -m envs.watch_checkpoints --once         # 지금 있는 저장본만 시험하고 끝
옵션: --n 10 (시험 판 수), --slow 2 (창 재생 느리게), --dir 다른폴더
Ctrl+C 로 종료.
"""
from __future__ import annotations

import argparse
import re
import time
from pathlib import Path

from envs.grasp_env import GraspEnv

ROOT = Path(__file__).resolve().parents[1]
PATTERN = re.compile(r"ppo_lift_(\d+)_steps\.zip$")


def list_ckpts(folder: Path):
    out = []
    for p in folder.glob("ppo_lift_*_steps.zip"):
        m = PATTERN.search(p.name)
        if m:
            out.append((int(m.group(1)), p))
    return sorted(out)


def load(path: Path, tries=5):
    """학습 쪽이 파일을 쓰는 중일 수 있어 실패하면 잠깐 기다렸다 다시."""
    from stable_baselines3 import PPO
    for k in range(tries):
        try:
            return PPO.load(path, device="cpu")
        except Exception as e:                       # 쓰는 중인 zip → 읽기 오류
            if k == tries - 1:
                raise
            print(f"   (읽기 실패, 저장 중일 수 있어 3초 후 재시도: {type(e).__name__})")
            time.sleep(3)


def play(env, model, viewer, steps_k, slow):
    from envs.watch_lift import show_text
    obs, info = env.reset()
    ret, t = 0.0, 0
    while viewer.is_running():
        t0 = time.time()
        obs, r, term, trunc, info = env.step(model.predict(obs, deterministic=True)[0])
        ret, t = ret + r, t + 1
        show_text(viewer, env, obs, ret, info, t, f"[checkpoint {steps_k}k]")
        viewer.sync()
        time.sleep(max(0.0, env.ctl.dt * slow - (time.time() - t0)))
        if term or trunc:
            why = "성공" if info["success"] else ("시간 초과" if trunc else "실패")
            print(f"   창 재생: {why}, 점수 {ret:+.1f}, 단계 {info['stage']}", flush=True)
            return


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default=str(ROOT / "models/checkpoints"))
    ap.add_argument("--n", type=int, default=5, help="저장본마다 시험 판 수")
    ap.add_argument("--watch", action="store_true", help="시험 후 MuJoCo 창에서 한 판 재생")
    ap.add_argument("--slow", type=float, default=1.0)
    ap.add_argument("--once", action="store_true", help="지금 있는 저장본만 시험하고 종료")
    ap.add_argument("--poll", type=float, default=10.0, help="폴더 확인 간격 (초)")
    args = ap.parse_args()

    from train.train_lift import evaluate
    folder = Path(args.dir)
    seen = set()
    env = viewer = None
    print(f"감시 폴더: {folder}  (새 저장본이 생기면 시험 {args.n}판{', 창 재생' if args.watch else ''})")
    try:
        while True:
            for steps, path in list_ckpts(folder) if folder.exists() else []:
                if path in seen:
                    continue
                seen.add(path)
                model = load(path)
                ev = evaluate(model, args.n, seed=20_000)
                print(f"[{round(steps / 1000)}k 저장본] 시험 {args.n}판: 성공 {ev['success']*100:.0f}%, "
                      f"평균 점수 {ev['ret']:+.1f}, 평균 길이 {ev['length']:.0f}스텝, 판별 도달 단계 {ev['stages']} "
                      f"| 물품별 {ev['by_product']}",
                      flush=True)
                if args.watch:
                    if viewer is None:
                        from mujoco import viewer as mjv
                        from train.train_lift import env_version_of
                        env = GraspEnv(version=env_version_of(model))
                        viewer = mjv.launch_passive(env.m, env.d)
                        from envs.watch_lift import attach_viewer, use_camera
                        attach_viewer(env, viewer, args.slow)
                        use_camera(viewer, env, "overview")
                    if viewer.is_running():
                        play(env, model, viewer, round(steps / 1000), args.slow)
            if args.once:
                break
            time.sleep(args.poll)
    except KeyboardInterrupt:
        print("\n종료")
    if viewer is not None and viewer.is_running():
        viewer.close()


if __name__ == "__main__":
    main()

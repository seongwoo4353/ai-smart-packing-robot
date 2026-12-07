#!/usr/bin/env python3
"""여러 물품 잡기 · 들기 PPO 학습 · 평가 (stable-baselines3) — 환경 envs/grasp_env.py (v4).

  env -u PYTHONPATH ~/rl_venv/bin/python -m train.train_lift --steps 50000       # 짧은 학습 (원인 확인용)
  env -u PYTHONPATH ~/rl_venv/bin/python -m train.train_lift --steps 200000      # 학습 → models/ppo_lift.zip
  env -u PYTHONPATH ~/rl_venv/bin/python -m train.train_lift --eval-only          # 저장한 모델 평가만
  ~/rl_venv/bin/tensorboard --logdir logs                                         # 학습 그래프 (브라우저)
  env -u PYTHONPATH ~/rl_venv/bin/python -m train.train_lift --steps 3000000     # v4 추천 (물품 6종 · 무작위)
  ... --env v5 --steps 2000000                     # v5 (유지 중 가만히 · 부드러운 동작 · 목표 높이 3~12cm 입력)
  ... --env v6 --steps 2000000 --curriculum none   # v6 (v5 + 회전 없음, 처음부터)
  ... --resume --steps 2000000                     # 멈춘 곳(가장 최근 저장본)부터 이어서 전체 200만까지 (버전 자동)
  ... --resume models/checkpoints/ppo_lift_500000_steps.zip --steps 2000000   # 저장본 직접 지정
  ... --check-every 100000 --check-n 10            # 확인 간격 · 시험 판 수 바꾸기 (0 = 끔)
  ... --curriculum 0.3,0.6                         # 자동 커리큘럼 (기본). none = 처음부터 최종 벌점

학습 중 화면에 "단계 기록" 한 줄씩 출력: 최근 판들이 어느 단계까지 갔는지 · 성공률 · 받은 보상 내역.
  단계: 0 잡기 전 · 1 들기 · 2 유지 (3초 유지하면 성공). 물품별 성공률도 함께 출력
중간 저장: models/checkpoints/ (5만 스텝마다), Ctrl+C 로 멈추면 models/ppo_lift_interrupted.zip
이어서 하기 (--resume): 스텝 수 · 커리큘럼 · 저장본 이름 · TensorBoard 그래프가 끊기지 않고 이어짐. --steps = 전체 목표.
  --init 은 다른 학습의 출발점으로 쓰기 (스텝 0 부터 다시 셈). 학습 중 영상 재생은 느려서 뺌 → envs/watch_* 로 따로 보기
결과(학습 시간 · 성공률)는 results.md 에 한 줄씩 추가.
"""
from __future__ import annotations

import argparse
import datetime
import time
from collections import deque
from pathlib import Path

import numpy as np
from stable_baselines3.common.callbacks import BaseCallback

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "models/ppo_lift.zip"
CKPT = ROOT / "models/checkpoints"
LOGS = ROOT / "logs"
RESULTS = ROOT / "results.md"
N_STAGES = 3
STAGE_LABELS = ("0 잡기 전", "1 들기", "2 유지")     # 판이 끝났을 때 있던 단계 (성공한 판은 2 유지)
NAMES = {"P002": "오레오", "P003": "아이셔츄", "P004": "다이제", "P005": "초코송이", "P006": "초코비", "P007": "초코픽"}


def per_product(pids, oks):
    """물품별 성공률 문자열 (예: 오레오 3/4 · 다이제 1/2)."""
    out = {}
    for p, ok in zip(pids, oks):
        a = out.setdefault(p, [0, 0]); a[0] += int(ok); a[1] += 1
    return " · ".join(f"{NAMES.get(p, p)} {a}/{b}" for p, (a, b) in sorted(out.items()))


def env_version_of(model) -> str:
    """모델 입력 크기로 환경 버전 판단 (v4 = 27, v5 = 28, v6 = 26)."""
    return {26: "v6", 27: "v4", 28: "v5"}[int(model.observation_space.shape[0])]


def make_env(rank, seed, version="v4"):
    def _f():
        from stable_baselines3.common.monitor import Monitor
        from envs.grasp_env import GraspEnv
        return Monitor(GraspEnv(seed=seed + rank, version=version), info_keywords=("success", "stage", "product"))
    return _f


class StageLogger(BaseCallback):
    """끝난 판들의 도달 단계 · 성공 · 보상 내역을 모아 롤아웃마다 출력 + TensorBoard 기록."""

    def __init__(self, window=100):
        super().__init__()
        self.stages = deque(maxlen=window)
        self.success = deque(maxlen=window)
        self.rewards = deque(maxlen=window)
        self.products = deque(maxlen=window)

    def _on_step(self) -> bool:
        for done, info in zip(self.locals["dones"], self.locals["infos"]):
            if done and "episode_rewards" in info:
                self.stages.append(info["stage"])
                self.success.append(float(info["success"]))
                self.rewards.append(info["episode_rewards"])
                self.products.append(info.get("product", "?"))
        return True

    def _on_rollout_end(self) -> None:
        if not self.stages:
            return
        st = np.array(self.stages)
        frac = [float(np.mean(st == k)) for k in range(N_STAGES)]
        keys = sorted({k for r in self.rewards for k in r})
        mean_r = {k: float(np.mean([r.get(k, 0.0) for r in self.rewards])) for k in keys}
        self.logger.record("stage/success_rate", float(np.mean(self.success)))
        self.logger.record("stage/mean", float(st.mean()))
        for k in range(N_STAGES):
            self.logger.record(f"stage/frac_{k}", frac[k])
        for k, v in mean_r.items():
            self.logger.record(f"reward/{k}", v)
        top = ", ".join(f"{k} {v:+.1f}" for k, v in mean_r.items() if abs(v) >= 0.05)
        lines = [f"\n[단계 기록] {self.num_timesteps:>7d}스텝 | 최근 {len(st)}판 성공률 {np.mean(self.success)*100:3.0f}%"]
        lines += [f"   {STAGE_LABELS[k]:8s}: {f*100:3.0f}%  {'■' * int(round(f * 20))}" for k, f in enumerate(frac)]
        lines += [f"   보상: {top}",
                  f"   물품별 성공: {per_product(self.products, self.success)}"]
        print("\n".join(lines), flush=True)


def evaluate(model, n=20, seed=10_000):
    from envs.grasp_env import GraspEnv
    env = GraspEnv(version=env_version_of(model))
    rets, succ, lens, stages, pids, oks = [], 0, [], [], [], []
    info = {}
    for k in range(n):
        obs, _ = env.reset(seed=seed + k)
        ret, steps = 0.0, 0
        while True:
            a, _ = model.predict(obs, deterministic=True)
            obs, r, term, trunc, info = env.step(a)
            ret, steps = ret + r, steps + 1
            if term or trunc:
                break
        rets.append(ret); lens.append(steps); stages.append(info["stage"]); succ += int(info["success"])
        pids.append(info["product"]); oks.append(info["success"])
    return dict(success=succ / n, ret=float(np.mean(rets)), length=float(np.mean(lens)), stages=stages,
                last_rewards=info.get("episode_rewards", {}), by_product=per_product(pids, oks))


class Curriculum(BaseCallback):
    """자동 커리큘럼: 학습 진행률 p 에 따라 모든 환경의 벌점 비율을 바꿈.
    p < start → 0, start ~ end → 0 에서 1 로 직선 증가, p > end → 1 (최종 규칙)."""

    def __init__(self, total_steps, start, end):
        super().__init__()
        self.total, self.start, self.end = total_steps, start, end
        self.shown = -1.0

    def scale(self):
        p = self.num_timesteps / self.total
        return float(np.clip((p - self.start) / max(self.end - self.start, 1e-9), 0.0, 1.0))

    def _on_rollout_start(self) -> None:
        x = self.scale()
        self.training_env.env_method("set_penalty_scale", x)
        self.logger.record("curriculum/penalty_scale", x)
        if x - self.shown >= 0.1 or (x == 1.0 and self.shown < 1.0):
            print(f"[커리큘럼] {self.num_timesteps:>7d}스텝: 부서짐 벌점 비율 {x:.1f}", flush=True)
            self.shown = x

    def _on_step(self) -> bool:
        return True


class PeriodicCheck(BaseCallback):
    """every 스텝마다 학습을 잠깐 멈추고 지금 실력으로 n_eval 판 시험 (영상 재생은 느려서 뺌)."""

    def __init__(self, every, n_eval=5):
        super().__init__()
        self.every, self.n_eval = every, n_eval
        self.next_at = float("inf")

    def _on_training_start(self) -> None:
        # 이어서 할 때(--resume) 는 지금 스텝 다음 배수부터
        self.next_at = (self.num_timesteps // self.every + 1) * self.every if self.every > 0 else float("inf")

    def _on_step(self) -> bool:
        if self.num_timesteps >= self.next_at:
            self.next_at += self.every
            self.check()
        return True

    def check(self):
        ev = evaluate(self.model, self.n_eval, seed=20_000)
        self.logger.record("check/success_rate", ev["success"])
        self.logger.record("check/mean_return", ev["ret"])
        print(f"[{self.num_timesteps // 1000}k 확인] 시험 {self.n_eval}판: 성공 {ev['success']*100:.0f}%, "
              f"평균 점수 {ev['ret']:+.1f}, 평균 길이 {ev['length']:.0f}스텝, 판별 도달 단계 {ev['stages']} "
              f"| 물품별 {ev['by_product']}", flush=True)


def latest_saved():
    """models/ 의 최종본 · 중단 저장본 · 5만 저장본 중 가장 최근 파일."""
    files = [p for p in [MODEL, MODEL.with_name("ppo_lift_interrupted.zip"), *CKPT.glob("ppo_lift_*_steps.zip")]
             if p.exists()]
    if not files:
        raise FileNotFoundError(f"{MODEL.parent} 에 이어서 할 저장본이 없음")
    return max(files, key=lambda p: p.stat().st_mtime)


def train(args):
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import CallbackList, CheckpointCallback
    from stable_baselines3.common.vec_env import SubprocVecEnv
    if args.resume:                                          # 이어서 하기: 저장본의 환경 버전을 따름
        resume_path = latest_saved() if args.resume == "latest" else Path(args.resume)
        ver = env_version_of(PPO.load(resume_path, device="cpu"))
        if ver != args.env:
            print(f"저장본이 {ver} 모델 → 환경을 {ver} 로 맞춤 (--env {args.env} 무시)", flush=True)
            args.env = ver
    print(f"환경 버전: {args.env}", flush=True)
    venv = SubprocVecEnv([make_env(i, args.seed, args.env) for i in range(args.n_envs)])
    done = 0
    if args.resume:
        # 같은 학습 이어서: 저장된 스텝 수에서 계속 (커리큘럼 · 저장본 이름 · TensorBoard 그래프 이어짐)
        path = resume_path
        model = PPO.load(path, env=venv, device="cpu", tensorboard_log=str(LOGS),
                         verbose=1 if args.verbose else 0)
        done = int(model.num_timesteps)
        if done >= args.steps:
            raise SystemExit(f"{path} 이(가) 이미 {done}스텝 → --steps({args.steps}) 를 더 크게 주세요")
        print(f"이어서 하기: {path} ({done}스텝) → 전체 {args.steps}스텝까지 {args.steps - done}스텝 더", flush=True)
    elif args.init:
        # 이어서 학습: 저장된 모델(신경망 · 설정)을 불러와 새 규칙의 환경에서 계속 학습
        model = PPO.load(args.init, env=venv, device="cpu", tensorboard_log=str(LOGS),
                         ent_coef=args.ent_coef, verbose=1 if args.verbose else 0)
        if model.observation_space.shape != venv.observation_space.shape:
            raise ValueError(f"{args.init} 입력 크기 {model.observation_space.shape} ≠ 환경 {venv.observation_space.shape}")
        print(f"이어서 학습: {args.init} 에서 출발 (--log-std-init 은 무시, 불러온 모델 값 사용)")
    else:
        model = PPO("MlpPolicy", venv, n_steps=512, batch_size=256, n_epochs=10, learning_rate=3e-4,
                    gamma=0.99, gae_lambda=0.95, clip_range=0.2, ent_coef=args.ent_coef, seed=args.seed,
                    policy_kwargs=dict(log_std_init=args.log_std_init),
                    tensorboard_log=str(LOGS), verbose=1 if args.verbose else 0)
    cbs = []
    if args.curriculum != "none":
        c0, c1 = (float(v) for v in args.curriculum.split(","))
        cbs.append(Curriculum(args.steps, c0, c1))
    cbs += [
        StageLogger(),
        CheckpointCallback(save_freq=max(1, 50_000 // args.n_envs), save_path=str(CKPT), name_prefix="ppo_lift"),
    ]
    if args.check_every > 0:
        cbs.append(PeriodicCheck(args.check_every, n_eval=args.check_n))
    callbacks = CallbackList(cbs)
    MODEL.parent.mkdir(parents=True, exist_ok=True)
    t = time.time()
    interrupted = False
    try:
        model.learn(total_timesteps=args.steps - done, tb_log_name="ppo_lift_init" if args.init else "ppo_lift",
                    callback=callbacks, reset_num_timesteps=not args.resume)
    except KeyboardInterrupt:
        interrupted = True
        path = MODEL.with_name("ppo_lift_interrupted.zip")
        model.save(path)
        print(f"\nCtrl+C → {model.num_timesteps}스텝까지 학습한 모델 저장: {path}")
        print(f"   이어서 하기: env -u PYTHONPATH ~/rl_venv/bin/python -m train.train_lift --resume --steps {args.steps}")
    elapsed = time.time() - t
    if not interrupted:
        model.save(MODEL)
        print(f"\n모델 저장: {MODEL}")
    venv.close()
    args.trained = int(model.num_timesteps) - done           # 이번 실행에서 학습한 스텝 (기록용)
    return model, elapsed, interrupted


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=200_000)
    ap.add_argument("--n-envs", type=int, default=6)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--ent-coef", type=float, default=0.0, help="탐험 보너스 (0 = 기본)")
    ap.add_argument("--check-every", type=int, default=50_000, help="이 스텝마다 시험 (0 = 끔)")
    ap.add_argument("--check-n", type=int, default=5, help="확인 때 시험 판 수")
    ap.add_argument("--log-std-init", type=float, default=-1.0,
                    help="처음 행동 흔들림 log(표준편차). 0 → 1.0 (SB3 기본, v1 에서 그리퍼가 0↔104mm 요동), −1 → 0.37")
    ap.add_argument("--verbose", action="store_true", help="SB3 기본 표도 출력")
    ap.add_argument("--curriculum", default="0.3,0.6",
                    help="벌점 비율 일정 '시작,끝' (학습 진행률). 예 0.3,0.6 = 30%%까지 0, 60%%부터 1. none = 끔")
    ap.add_argument("--env", default="v4", choices=("v4", "v5", "v6"),
                    help="환경 버전. v5 = 유지 중 움직임 · 행동 변화 벌점 + 목표 높이(3~12cm, State 28칸). "
                         "v6 = v5 + 회전 없음(행동 3칸, State 26칸) + 잡을 수 있는 각도 안 무작위 시작")
    ap.add_argument("--resume", nargs="?", const="latest", default=None,
                    help="같은 학습 이어서 하기. 경로 없이 쓰면 가장 최근 저장본. --steps 는 전체 목표")
    ap.add_argument("--init", default=None, help="이어서 학습할 모델 .zip (예: models_v3a/ppo_lift.zip)")
    ap.add_argument("--eval-only", action="store_true")
    ap.add_argument("--eval-n", type=int, default=20)
    args = ap.parse_args()
    if args.resume and args.init:
        ap.error("--resume 과 --init 은 같이 쓸 수 없음")

    from stable_baselines3 import PPO
    if args.eval_only:
        model, elapsed, interrupted = PPO.load(MODEL), None, False
    else:
        model, elapsed, interrupted = train(args)
    ev = evaluate(model, args.eval_n)
    msg = (f"평가 {args.eval_n}판: 성공률 {ev['success']*100:.0f}%, 평균 점수 {ev['ret']:.1f}, "
           f"평균 길이 {ev['length']:.0f}스텝, 도달 단계 {ev['stages']}")
    print("\n" + msg)
    print(f"물품별 성공: {ev['by_product']}")
    print(f"마지막 판 보상 내역: { {k: round(v, 2) for k, v in ev['last_rewards'].items()} }")
    if elapsed is not None and not interrupted:
        print(f"이번 실행 {args.trained}스텝, {elapsed/60:.1f}분 ({args.trained/elapsed:.0f} 스텝/s, 환경 {args.n_envs}개), "
              f"누적 {int(model.num_timesteps)}스텝")
        new = not RESULTS.exists() or RESULTS.stat().st_size == 0
        with RESULTS.open("a", encoding="utf-8") as f:
            if new:
                f.write("# 학습 기록\n\n| 날짜 | 과제 | 스텝 | 시간(분) | 성공률 | 평균 점수 | 평균 길이 | 비고 |\n"
                        "|---|---|---|---|---|---|---|---|\n")
            f.write(f"| {datetime.datetime.now():%Y-%m-%d %H:%M} | grasp {env_version_of(model)} | {args.steps} | {elapsed/60:.1f} | "
                    f"{ev['success']*100:.0f}% | {ev['ret']:.1f} | {ev['length']:.0f} | ent_coef={args.ent_coef}, "
                    f"log_std_init={args.log_std_init}, curriculum={args.curriculum}, 물품별 {ev['by_product']}"
                    + (f", init={args.init}" if args.init else "")
                    + (f", resume(이번 {args.trained}스텝)" if args.resume else "") + " |\n")


if __name__ == "__main__":
    main()

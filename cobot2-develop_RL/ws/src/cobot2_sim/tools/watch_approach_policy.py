"""학습 중인 접근 · 파지 정책을 MuJoCo 창으로 실시간 본다 (맥 전용 보기 도구, 학습에는 영향 없음).

학습 프로세스와 따로 돈다. 학습 폴더의 최신 체크포인트(model_*_steps.zip)를 불러 한 판씩 보여 주고,
판이 끝날 때마다 새 체크포인트가 생겼는지 보고 바꿔 끼운다. 시작 높이 단계는 학습이 지금 쓰는 단계
(curriculum.txt 마지막 줄)를 따른다. 창 왼쪽 위에 모델 · 단계 · 직전 판 결과를 띄운다 (MuJoCo 글꼴이 한글을 못 써서 영어).

실행 (저장소 최상위, 맥은 창을 띄우려면 python 대신 mjpython):
  export PYTHONPATH=ws/src/cobot2_sim:ws/src/robot_control MUJOCO_GL=cgl
  ~/cobot2_sim_venv/bin/mjpython ws/src/cobot2_sim/tools/watch_approach_policy.py            # 가장 최근 *_ppo 폴더
  ... watch_approach_policy.py --run 2026-12-02_1110_ppo --speed 2    # 폴더 지정, 2배속
  ... watch_approach_policy.py --level eval                           # 평가와 같은 단계(+100 mm)로 보기
  ... watch_approach_policy.py --rule                                 # 규칙 컨트롤러 (비교용)
  ... watch_approach_policy.py --residual                             # 잔차 RL (가장 최근 *_residual* 폴더, 7종)
      판 시작에 정책이 보정 1번 → 규칙이 끝까지. 창에 고른 보정(깊이 · 옆 · 기울기 · 힘)을 띄움 (12-02 23:59 추가)
  ... watch_approach_policy.py --residual --model ~/cobot2_rl_runs/2026-12-03_0023_residual7/best/best_model.zip \
      --seeds 100013,100002 --compare
      고른 판(seed)만, 같은 판을 규칙 → 정책 순서로 번갈아 본다. 평가 seed = 100000 + 판 번호 (12-03 01:20 추가:
      깊이 보정이 상한 +20 mm 에 붙은 판을 눈으로 확인하려고). 목록이 끝나면 처음부터 다시
창을 닫으면 끝난다.
"""

from __future__ import annotations

import argparse
import re
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np
from stable_baselines3 import PPO

from cobot2_sim.approach_config import PRESETS, ResidualRanges
from cobot2_sim.approach_grasp_env import ApproachGraspEnv
from cobot2_sim.approach_rule import RuleController
from cobot2_sim.gym_residual import offsets_from_action

RUNS_DIR = Path.home() / "cobot2_rl_runs"
CHECKPOINT_PATTERN = re.compile(r"model_(\d+)_steps\.zip$")
WATCH_SEED_BASE = 200_000   # 평가 seed(100000~) · 학습 seed 와 겹치지 않게. 판마다 +1


def main() -> None:
    args = parse_args()
    env = ApproachGraspEnv(PRESETS[args.preset or ("residual7" if args.residual else "ppo")]())
    source = make_source(args)
    try:
        with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
            env.observers = [RealTimeSync(viewer, env.config.control_dt / args.speed)]
            if args.seeds:
                watch_chosen_seeds(env, viewer, source, episode_plan(args.seeds, args.compare))
            else:
                watch_forever(env, viewer, source, args.level)
    finally:
        env.close()


def watch_forever(env: ApproachGraspEnv, viewer, source: "PolicySource", level_choice: str) -> None:
    """창이 열려 있는 동안 판을 계속 돌린다. 판 사이에 모델 · 단계를 새로 읽는다."""
    last_result, episode = "-", 0
    while viewer.is_running():
        source.refresh()
        header = source.label
        if not source.residual:     # 잔차 학습은 시작 높이 단계를 안 씀 (규칙이 시작 자세부터)
            level = choose_level(env, source.folder, level_choice)
            env.set_level(level)
            header = f"{header} | level {level}"
        show_text(viewer, header, f"last: {last_result}")
        info = play_one_episode(env, source.actor(env), WATCH_SEED_BASE + episode)
        last_result = f"{info['product_id']} {info['pose']} -> {info['reason']}{source.offsets_text()}"
        print(f"[보기] {header} | {last_result}", flush=True)
        episode += 1


def make_source(args: argparse.Namespace) -> "PolicySource":
    if args.rule:
        return PolicySource(None)
    if args.model:
        return PolicySource.fixed(args.model.expanduser(), args.residual)
    return PolicySource(find_run_folder(args.run, args.residual), args.residual)


def episode_plan(seeds: list[int], compare: bool) -> list[tuple[int, bool]]:
    """(seed, 규칙으로 볼지) 목록. compare 면 같은 seed 를 규칙 → 정책 순서로 두 번."""
    modes = (True, False) if compare else (False,)
    return [(seed, use_rule) for seed in seeds for use_rule in modes]


def watch_chosen_seeds(env: ApproachGraspEnv, viewer, source: "PolicySource", plan: list[tuple[int, bool]]) -> None:
    """고른 판만 돌린다. 창이 열려 있으면 목록을 처음부터 다시 (같은 seed = 같은 물건 · 자세 · 자리)."""
    last_result, index = "-", 0
    while viewer.is_running():
        seed, use_rule = plan[index % len(plan)]
        header = f"seed {seed} | {'rule' if use_rule else source.label}"
        show_text(viewer, header, f"last: {last_result}")
        actor = (lambda: _rule_actor(env)) if use_rule else source.actor(env)
        info = play_one_episode(env, actor, seed)
        offsets = "" if use_rule else source.offsets_text()
        last_result = f"seed {seed} {'rule' if use_rule else 'policy'} {info['product_id']} {info['pose']} -> {info['reason']}{offsets}"
        print(f"[보기] {last_result}", flush=True)
        index += 1


def play_one_episode(env: ApproachGraspEnv, act, seed: int) -> dict:
    obs, info = env.reset(seed=seed)
    act = act()
    while True:
        obs, _, terminated, truncated, info = env.step(act(obs))
        if terminated or truncated:
            return info


class PolicySource:
    """학습 폴더의 최신 체크포인트를 들고 있다가, 더 새 것이 생기면 바꿔 끼운다. 폴더가 없으면 규칙."""

    def __init__(self, folder: Path | None, residual: bool = False):
        self.folder, self.model, self.steps = folder, None, -1
        self.residual, self.last_offsets = residual, None
        self.fixed_name: str | None = None   # --model 로 zip 하나를 고정했을 때 그 이름

    @classmethod
    def fixed(cls, model_path: Path, residual: bool) -> "PolicySource":
        """정해진 zip 하나만 쓴다 (best_model.zip 처럼 이름에 스텝이 없는 것도). 새 체크포인트로 안 바꿈."""
        source = cls(model_path.parent, residual)
        source.model, source.steps = PPO.load(model_path, device="cpu"), 0
        source.fixed_name = model_path.name
        return source

    @property
    def label(self) -> str:
        if self.folder is None:
            return "rule"
        if self.model is None:
            return f"{self.folder.name} (no checkpoint yet -> rule)"
        if self.fixed_name:
            return f"{self.folder.name}/{self.fixed_name}"
        return f"{self.folder.name} {self.steps:,} steps"

    def refresh(self) -> None:
        if self.folder is None or self.fixed_name:
            return
        newest = newest_checkpoint(self.folder)
        if newest is None or newest[0] <= self.steps:
            return
        try:
            self.model, self.steps = PPO.load(newest[1], device="cpu"), newest[0]
        except Exception as error:   # 학습이 아직 쓰는 중인 zip 일 수 있음 → 다음 판에 다시
            print(f"[보기] 체크포인트 읽기 실패, 다음 판에 다시: {error}", flush=True)

    def actor(self, env: ApproachGraspEnv):
        """판마다 새 행동 함수를 만드는 함수 (규칙은 판마다 상태가 있음)."""
        self.last_offsets = None
        if self.model is None:
            return lambda: _rule_actor(env)
        if self.residual:
            return lambda: self._residual_actor(env)
        model = self.model
        return lambda: (lambda obs: model.predict(obs, deterministic=True)[0])

    def _residual_actor(self, env: ApproachGraspEnv):
        """첫 관측으로 보정을 1번 고르고 그 보정으로 규칙을 끝까지 (gym_residual · 기준선 --model 과 같음)."""
        model, rule = self.model, None

        def act(obs):
            nonlocal rule
            if rule is None:
                self.last_offsets = offsets_from_action(model.predict(obs, deterministic=True)[0], ResidualRanges())
                rule = RuleController(env, self.last_offsets)
            return rule.action()
        return act

    def offsets_text(self) -> str:
        offsets = self.last_offsets
        if offsets is None:
            return ""
        return (f" | depth {offsets.depth_m * 1000:+.1f}mm side {offsets.side_m * 1000:+.1f}mm"
                f" tilt {np.degrees(offsets.tilt_rad):+.1f}deg force {offsets.force_shift:+.2f}")


def _rule_actor(env: ApproachGraspEnv):
    rule = RuleController(env)
    return lambda _obs: rule.action()


class RealTimeSync:
    """env.observers 에 넣는다. 매 제어 주기(20 ms)마다 창을 갱신하고 실제 시간에 맞춰 기다린다."""

    def __init__(self, viewer, wall_dt: float):
        self.viewer, self.wall_dt, self.next_time = viewer, wall_dt, time.perf_counter()

    def __call__(self, _dt: float) -> None:
        self.viewer.sync()
        self.next_time = max(self.next_time + self.wall_dt, time.perf_counter() - self.wall_dt)
        delay = self.next_time - time.perf_counter()
        if delay > 0:
            time.sleep(delay)


def find_run_folder(run_name: str | None, residual: bool = False) -> Path:
    if run_name:
        return RUNS_DIR / run_name
    pattern = "*_residual*" if residual else "*_ppo"
    folders = sorted(path for path in RUNS_DIR.glob(pattern) if path.is_dir())
    if not folders:
        raise SystemExit(f"{RUNS_DIR} 에 {pattern} 폴더가 없습니다. 학습을 먼저 시작하세요.")
    return folders[-1]


def newest_checkpoint(folder: Path) -> tuple[int, Path] | None:
    found = [(int(m.group(1)), path) for path in folder.glob("model_*_steps.zip")
             if (m := CHECKPOINT_PATTERN.search(path.name))]
    return max(found) if found else None


def choose_level(env: ApproachGraspEnv, folder: Path | None, level_choice: str) -> int:
    """'train' = 학습이 지금 쓰는 단계 (curriculum.txt 마지막 줄), 'eval' = 마지막 단계, 숫자 = 그 단계."""
    if level_choice == "eval" or folder is None:
        return env.last_level
    if level_choice != "train":
        return int(level_choice)
    return training_level(folder / "curriculum.txt")


def training_level(curriculum_log: Path) -> int:
    if not curriculum_log.exists():
        return 0
    lines = curriculum_log.read_text(encoding="utf-8").strip().splitlines()
    match = re.search(r"단계 (\d+)", lines[-1]) if lines else None
    return int(match.group(1)) if match else 0


def show_text(viewer, top_line: str, bottom_line: str) -> None:
    viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                      top_line, bottom_line))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--run", default=None, help="~/cobot2_rl_runs 안 폴더 이름 (없으면 가장 최근 *_ppo)")
    parser.add_argument("--rule", action="store_true", help="정책 대신 규칙 컨트롤러로 보기")
    parser.add_argument("--level", default="train", help="train (학습 단계 따라감) · eval (마지막 단계) · 0/1/2")
    parser.add_argument("--speed", type=float, default=1.0, help="재생 배속 (1 = 실제 시간)")
    parser.add_argument("--residual", action="store_true", help="잔차 RL 학습 폴더 보기 (*_residual*)")
    parser.add_argument("--preset", choices=sorted(PRESETS), default=None,
                        help="학습 때와 같은 설정 (기본: ppo, --residual 이면 residual7)")
    parser.add_argument("--model", type=Path, default=None, help="정책 zip 하나 고정 (예: best/best_model.zip)")
    parser.add_argument("--seeds", type=parse_seeds, default=None, help="고른 판만 보기, 쉼표로 (예: 100013,100002)")
    parser.add_argument("--compare", action="store_true", help="--seeds 판을 규칙 → 정책 순서로 번갈아 보기")
    return parser.parse_args()


def parse_seeds(text: str) -> list[int]:
    return [int(part) for part in text.split(",") if part.strip()]


if __name__ == "__main__":
    np.set_printoptions(precision=3)
    main()

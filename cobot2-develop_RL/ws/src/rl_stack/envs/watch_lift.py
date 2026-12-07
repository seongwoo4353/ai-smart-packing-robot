#!/usr/bin/env python3
"""GraspEnv(v4 · v5 · v6) 한 판씩 MuJoCo 창으로 보기 (학습과 별개, 실제 속도 재생).

  env -u PYTHONPATH ~/rl_venv/bin/python -m envs.watch_lift --policy scripted          # 규칙 동작 (비교 기준)
  env -u PYTHONPATH ~/rl_venv/bin/python -m envs.watch_lift --policy random            # 무작위 동작
  env -u PYTHONPATH ~/rl_venv/bin/python -m envs.watch_lift --policy models/ppo_lift.zip   # 학습된 모델
  env -u PYTHONPATH ~/rl_venv/bin/python -m envs.watch_lift --policy latest          # 가장 최근에 저장된 모델
시작: 관찰 자세(카메라 촬영 위치) → 규칙 이동으로 물품 위 → 강화학습/규칙 동작 (이동도 창에 보임)
옵션: --episodes N (기본 3), --slow 2 (2배 느리게), --product P004 (그 물품만), --headless (창 없이 터미널 출력만)
창: 시점은 overview 고정. ] / [ = 카메라 바꾸기(overview ↔ follow 손끝 따라보기), Esc = 마우스 자유 시점, 창 닫으면 종료.
    창 안 글자는 기본으로 끔 (SHOW_TEXT). 단계 · 점수 등은 터미널에 한글로 출력.
데스크톱 터미널에서 실행 (SSH 등 화면 없는 곳에서는 창이 안 뜸).
"""
from __future__ import annotations

import argparse
import math
import time
from pathlib import Path

import numpy as np

from envs.check_grasp_env import scripted
from envs.grasp_env import NAMES, GraspEnv

STAGE_NAMES = ["0 잡기 전", "1 들기", "2 유지"]
STAGE_EN = ["0 approach", "1 lift", "2 hold"]
PRODUCT_EN = {"P002": "oreo", "P003": "ichew", "P004": "digestive", "P005": "chocosongi",
              "P006": "chocobi(hex)", "P007": "chocopick(cone)"}


def latest_model():
    """models/ 아래 최종본 · 중단 저장본 · 중간 저장본 중 가장 최근에 저장된 파일."""
    root = Path(__file__).resolve().parents[1] / "models"
    files = [p for p in [root / "ppo_lift.zip", root / "ppo_lift_interrupted.zip",
                         *root.glob("checkpoints/ppo_lift_*_steps.zip")] if p.exists()]
    if not files:
        raise FileNotFoundError(f"{root} 에 저장된 모델이 없음 (학습을 먼저 돌려야 함)")
    return max(files, key=lambda p: p.stat().st_mtime)


def make_policy(name, env):
    if name == "latest":
        name = str(latest_model())
        print(f"가장 최근 모델: {name}")
    if name == "scripted":
        return lambda obs: scripted(obs, env)
    if name == "random":
        rng = np.random.default_rng()
        return lambda obs: rng.uniform(-1, 1, env.action_space.shape[0])
    from stable_baselines3 import PPO
    model = PPO.load(name, device="cpu")
    return lambda obs: model.predict(obs, deterministic=True)[0]


def _read(obs):
    """관측에서 사람이 볼 값 꺼내기 (grasp_env State 순서)."""
    dyaw = math.degrees(math.atan2(obs[14], obs[15]) / 2)           # 그리퍼 − 물품 방향 (180° 대칭)
    k = 1 if len(obs) == 26 else 0                                  # v6: 회전 명령량 칸(16) 없음 → 한 칸씩 앞
    return dict(tip=obs[10] * 100, s=obs[12] * 50, lat=obs[13] * 50, dyaw=dyaw, width=obs[17 - k] * 110,
                grasp=obs[19 - k] > 0.5, hold=obs[21 - k] * 45)


def overlay(env, obs, ret, info, t, header=""):
    """MuJoCo 창 글자 (영어 · ASCII 만). (이름 칸, 값 칸) 두 문자열 — 작게 · 짧게 (화면 가림 줄이기)."""
    v = _read(obs)
    rows = [("item", f"{PRODUCT_EN.get(env.pid, env.pid)}  {header}".strip()),
            ("stage", f"{STAGE_EN[info.get('stage', 0)]}  t{t}  hold {int(v['hold'])}/45"),
            ("score", f"{ret:+.1f}"),
            ("grip", f"{v['width']:.0f}mm  {'GRASP' if v['grasp'] else 'open'}  tip {v['tip']:+.0f}mm  yaw {v['dyaw']:+.0f}"),
            ("view", "] [ change   Esc free")]
    return "\n".join(r[0] for r in rows), "\n".join(r[1] for r in rows)


SHOW_TEXT = False      # 창 안 글자 표시 (사용자 결정: 끔. 정보는 터미널에 한글로 나옴). True 면 왼쪽 아래 작은 글자


def show_text(viewer, env, obs, ret, info, t, header=""):
    """작은 글꼴로 화면 왼쪽 아래에 표시 (SHOW_TEXT 일 때만). 오래된 mujoco 는 글자 미지원 → 무시."""
    if not SHOW_TEXT:
        return
    import mujoco
    left, right = overlay(env, obs, ret, info, t, header)
    try:
        viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, left, right))
    except (AttributeError, TypeError):
        pass


def use_camera(viewer, env, name="overview"):
    """장면의 고정 카메라로 시점 고정 (창에서 ] / [ 로 다른 카메라, Esc 로 자유 시점)."""
    import mujoco
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
    viewer.cam.fixedcamid = env.m.camera(name).id


def status(env, obs, ret, info, t):
    v = _read(obs)
    return (f"스텝 {t:3d} | {NAMES.get(env.pid, env.pid)} | 단계 {STAGE_NAMES[info.get('stage', 0)]} | 점수 {ret:+6.1f} | "
            f"손끝 {v['tip']:+6.1f}mm | 지점 {v['s']:+5.1f}% | 회전차 {v['dyaw']:+5.1f}° | "
            f"폭 {v['width']:5.1f}mm (목표 {info.get('target_w', 0):5.1f}) | 잡음 {'O' if v['grasp'] else 'X'} | "
            f"유지 {int(v['hold'])}/45")


def look_at(env):
    return [*env.p_center, env.p_top - 0.03]


AREA_CENTER = [0.52, -0.16, 0.10]      # 관찰 자세에서 보이는 작업대 영역 가운데 (규칙 이동이 보이도록)


def attach_viewer(env, viewer, slow=1.0):
    """reset 안의 규칙 이동(관찰 자세 → 물품 위)도 실제 속도로 화면에 보이게 연결."""
    def hook(dt):
        if viewer.is_running():
            viewer.sync()
            time.sleep(dt * slow)
    env.viewer_hook = hook


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default="scripted", help="scripted | random | latest | 모델 .zip 경로")
    ap.add_argument("--episodes", type=int, default=3)
    ap.add_argument("--slow", type=float, default=1.0, help="재생 배속의 역수 (2 = 2배 느리게)")
    ap.add_argument("--product", default=None, help="이 물품만 (P002 ~ P007)")
    ap.add_argument("--target", type=float, default=None, help="v5 목표 높이 cm 고정 (예: 3). 없으면 매 판 3~12cm 무작위")
    ap.add_argument("--env", default="v4", choices=("v4", "v5", "v6"), help="scripted · random 일 때 환경 버전 (모델은 자동)")
    ap.add_argument("--headless", action="store_true", help="창 없이 터미널 출력만 (동작 확인용)")
    args = ap.parse_args()

    name = str(latest_model()) if args.policy == "latest" else args.policy
    if args.policy == "latest":
        print(f"가장 최근 모델: {name}")
    if name in ("scripted", "random"):
        version, model = args.env, None
    else:                                                  # 모델 입력 크기로 버전 자동 (v4 = 27, v5 = 28, v6 = 26)
        from stable_baselines3 import PPO
        from train.train_lift import env_version_of
        model = PPO.load(name, device="cpu")
        version = env_version_of(model)
    env = GraspEnv(version=version)
    print(f"환경 버전: {version}")
    policy = make_policy(name, env) if model is None else (lambda obs: model.predict(obs, deterministic=True)[0])
    viewer = None
    if not args.headless:
        from mujoco import viewer as mjv
        viewer = mjv.launch_passive(env.m, env.d)
        use_camera(viewer, env, "overview")         # 처음 시점 고정. 판이 바뀌어도 시점은 안 바뀜
        attach_viewer(env, viewer, args.slow)
    for ep in range(args.episodes):
        obs, info = env.reset(options={"product": args.product} if args.product else None)
        if args.target is not None and env.v5:                 # 목표 높이 고정 (State 의 목표 높이도 같이 바뀜)
            env.lift_target = args.target / 100.0
            obs = env._obs(env._measure())
        if viewer is not None:
            if not viewer.is_running():
                return
        ret, t = 0.0, 0
        print(f"\n=== {ep + 1}번째 판 ({args.policy}) · {NAMES.get(env.pid)} · 무게 {env.mass*1000:.0f}g · "
              f"마찰 {env.friction:.2f} ===")
        while True:
            t0 = time.time()
            obs, r, term, trunc, info = env.step(policy(obs))
            ret, t = ret + r, t + 1
            if viewer is not None:
                if not viewer.is_running():
                    return
                show_text(viewer, env, obs, ret, info, t)
                viewer.sync()
                time.sleep(max(0.0, env.ctl.dt * args.slow - (time.time() - t0)))
            if t % 5 == 0 or term or trunc:
                print(status(env, obs, ret, info, t))
            if term or trunc:
                why = "성공" if info["success"] else ("시간 초과" if trunc else "실패(놓침/넘어짐)")
                print(f"→ 끝: {why}, 점수 {ret:+.1f}, 보상 내역 "
                      f"{ {k: round(v, 1) for k, v in info['episode_rewards'].items()} }")
                if viewer is not None:
                    time.sleep(1.0)
                break
    if viewer is not None:
        print("\n창을 닫으면 종료")
        while viewer.is_running():
            viewer.sync()
            time.sleep(0.05)


if __name__ == "__main__":
    main()

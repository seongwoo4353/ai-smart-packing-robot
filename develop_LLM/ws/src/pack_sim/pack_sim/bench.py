"""개루프 · 폐루프(스위치 켬/끔) 비교: 무작위 고장을 넣고 성공률과 인식 횟수를 센다.

  python3 -m pack_sim.bench --n 60      (pack_core 가 경로에 있어야 함: colcon 빌드 뒤 또는 PYTHONPATH)
"""
from __future__ import annotations

import argparse

import numpy as np

from pack_core.world.scene import Obj, Scene

from .episode import EpisodeConfig, run_pick
from .world import Fault, SimWorld

OREO = Obj("OREO#1", dims=(66.0, 52.0, 50.0), x=0.0, y=0.0)
JELLY = Obj("JELLY#1", dims=(126.0, 31.0, 12.0), x=0.0, y=110.0)
KINDS = ("none", "push", "remove", "hand", "late_push")
GOOD = {"none": "ok", "push": "ok", "hand": "ok", "remove": "target_gone", "late_push": "changed_during_commit"}


def sample_fault(kind: str, rng) -> list[Fault]:
    if kind == "push":
        ang = rng.uniform(0, 2 * np.pi)
        r = rng.uniform(10.0, 22.0)
        return [Fault("move", obj="OREO#1", at_height_mm=rng.uniform(110, 200), dx=r * np.cos(ang),
                      dy=r * np.sin(ang), dyaw=rng.uniform(-0.15, 0.15))]
    if kind == "remove":
        return [Fault("remove", obj="OREO#1", at_height_mm=rng.uniform(110, 200))]
    if kind == "hand":
        side = rng.choice([-1.0, 1.0])
        hand = Obj("hand", (50.0, 50.0, 100.0), -90.0, side * rng.uniform(45, 70))
        t_in = rng.uniform(0.3, 1.0)
        return [Fault("hand_in", at_time_s=t_in, hand=hand), Fault("hand_out", at_time_s=t_in + rng.uniform(0.5, 1.5))]
    if kind == "late_push":
        return [Fault("move", obj="OREO#1", at_height_mm=rng.uniform(35, 80), dx=rng.choice([-1, 1]) * 25.0)]
    return []


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=40, help="고장 종류마다 시행 수")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args(argv)
    modes = {"개루프": dict(mode="open"), "폐루프+스위치": dict(mode="closed", gate_enabled=True),
             "폐루프 10Hz 고정": dict(mode="closed", gate_enabled=False)}
    print(f"{'고장':<10}{'방식':<18}{'바른 결과':>10}{'손목 인식(평균)':>16}{'헛집기':>8}")
    for kind in KINDS:
        rng = np.random.default_rng(a.seed)
        faults = [sample_fault(kind, rng) for _ in range(a.n)]
        for name, kw in modes.items():
            good = frames = missed = 0
            for i, fl in enumerate(faults):
                w = SimWorld(Scene(0.0, [OREO, JELLY]), fl, seed=a.seed + i)
                r = run_pick(w, Scene(0.0, [OREO, JELLY]), "OREO#1", EpisodeConfig(**kw))
                good += (r.reason == GOOD[kind]) or (kind != "none" and r.success and GOOD[kind] == "ok")
                frames += r.frames
                missed += r.reason == "missed"
            print(f"{kind:<10}{name:<18}{good / a.n:>10.0%}{frames / a.n:>16.1f}{missed:>8d}")


if __name__ == "__main__":
    main()

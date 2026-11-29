"""가상 로봇 · 가상 관측 (폐루프 시험용).

실제 로봇이 없을 때 '놓았더니 조금 밀렸다 · 떨어뜨렸다 · 돌아갔다'를 일부러 만들어
에이전트가 확인 → 다시 놓기 · 부분 재계획을 제대로 하는지 본다.

fault 형식 (CLI --fault): "<step>:offset:<dx>:<dy>" · "<step>:drop" · "<step>:rotate"
  fault 는 그 단계의 첫 시도에만 일어난다 (다시 놓으면 정상). 끝에 ":always" 를 붙이면 매번 일어난다
  (예: "2:offset:15:0:always" → 다시 놓아도 계속 밀림 → 인정 + 부분 재계획 경로 시험).
"""
from __future__ import annotations

import random
from dataclasses import replace

from core.bin_packing import Placement


def parse_faults(specs: list[str] | None) -> dict[int, tuple]:
    out: dict[int, tuple] = {}
    for s in specs or []:
        parts = s.split(":")
        always = parts[-1] == "always"
        if always:
            parts = parts[:-1]
        step, kind = int(parts[0]), parts[1]
        if kind == "offset":
            out[step] = ("offset", float(parts[2]), float(parts[3]) if len(parts) > 3 else 0.0)
        elif kind in ("drop", "rotate"):
            out[step] = (kind,)
        else:
            raise ValueError(f"모르는 fault: {s}")
        out[step] = out[step] + (("always",) if always else ())
    return out


class SimRobot:
    def __init__(self, faults: dict[int, tuple] | None = None, noise_mm: float = 1.5, seed: int = 0):
        self.faults = faults or {}
        self.noise_mm = noise_mm
        self.rng = random.Random(seed)
        self.attempts: dict[int, int] = {}

    def place(self, step: int, target: Placement) -> Placement | None:
        """목표 자리에 놓기. 실제로 놓인 자리를 돌려준다 (None = 상자에 안 들어감 · 떨어뜨림)."""
        n = self.attempts.get(step, 0)
        self.attempts[step] = n + 1
        f = self.faults.get(step)
        if f and n > 0 and f[-1] != "always":
            f = None
        x, y, z = target.pos_mm
        size = target.size_mm
        if f and f[0] == "drop":
            return None
        if f and f[0] == "offset":
            x, y = x + f[1], y + f[2]
        if f and f[0] == "rotate":
            # 90° 돌아가 놓임: 가로 · 세로가 바뀐다 (중심은 그대로)
            cx, cy = x + size[0] / 2, y + size[1] / 2
            size = (size[1], size[0], size[2])
            x, y = cx - size[0] / 2, cy - size[1] / 2
            axes = (target.axes[1], target.axes[0], target.axes[2])
            target = replace(target, axes=axes)
        x += self.rng.gauss(0, self.noise_mm)
        y += self.rng.gauss(0, self.noise_mm)
        return replace(target, pos_mm=(round(x, 1), round(y, 1), z), size_mm=size)


class SimObserver:
    """가상 관측: 로봇이 실제로 놓은 자리를 측정 잡음과 함께 돌려준다 (손목 카메라 확인 흉내)."""

    def __init__(self, noise_mm: float = 1.0, seed: int = 1):
        self.noise_mm = noise_mm
        self.rng = random.Random(seed)

    def observe(self, actual: Placement | None) -> dict:
        if actual is None:
            return {"found": False}
        cx = actual.pos_mm[0] + actual.size_mm[0] / 2 + self.rng.gauss(0, self.noise_mm)
        cy = actual.pos_mm[1] + actual.size_mm[1] / 2 + self.rng.gauss(0, self.noise_mm)
        return {"found": True, "center_mm": [round(cx, 1), round(cy, 1)],
                "footprint_mm": [actual.size_mm[0], actual.size_mm[1]],
                "top_z_mm": actual.pos_mm[2] + actual.size_mm[2]}

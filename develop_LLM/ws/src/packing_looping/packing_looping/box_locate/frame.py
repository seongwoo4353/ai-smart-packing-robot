"""상자 좌표계 (docs/2026-12-03-상자찾기-설계.md '좌표').

BoxPose = 상자 → BASE 변환. 원점 = 안쪽 바닥 꼭짓점 A, x 축 = 긴 변. 단위 mm · rad.
상자 안의 것(계획 자리 · 넣은 물건의 믿는 자리)은 상자 좌표로 두고, BASE 가 필요할 때만 이 함수들로 바꾼다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class BoxPose:
    x: float
    y: float
    yaw: float


def wrap_pi(a: float) -> float:
    """(−π, π] 로 접기."""
    return -((-a + math.pi) % (2 * math.pi) - math.pi)


def to_base(p: BoxPose, xb: float, yb: float) -> tuple[float, float]:
    c, s = math.cos(p.yaw), math.sin(p.yaw)
    return p.x + c * xb - s * yb, p.y + s * xb + c * yb


def to_box(p: BoxPose, x: float, y: float) -> tuple[float, float]:
    c, s = math.cos(p.yaw), math.sin(p.yaw)
    dx, dy = x - p.x, y - p.y
    return c * dx + s * dy, -s * dx + c * dy


def yaw_to_base(p: BoxPose, yaw_b: float) -> float:
    return yaw_b + p.yaw


def yaw_to_box(p: BoxPose, yaw: float) -> float:
    return yaw - p.yaw


def delta(a: BoxPose, b: BoxPose) -> tuple[float, float, float, float]:
    """a → b: (dx, dy, 거리 mm, |dyaw| deg)."""
    dx, dy = b.x - a.x, b.y - a.y
    return dx, dy, math.hypot(dx, dy), abs(math.degrees(wrap_pi(b.yaw - a.yaw)))


def move_point(a: BoxPose, b: BoxPose, x: float, y: float, yaw: float) -> tuple[float, float, float]:
    """a 기준 BASE 자리를, 상자 좌표는 그대로 두고 b 기준 BASE 자리로 (상자와 함께 움직인 물건)."""
    xb, yb = to_box(a, x, y)
    nx, ny = to_base(b, xb, yb)
    return nx, ny, yaw_to_base(b, yaw_to_box(a, yaw))


def rect_aabb(p: BoxPose, inner: tuple[float, float], margin: float) -> tuple[float, float, float, float]:
    """돌아간 상자 안쪽 사각형을 감싸는 축 나란한 사각형 (x0, x1, y0, y1) + margin."""
    pts = [to_base(p, xb, yb) for xb in (0.0, inner[0]) for yb in (0.0, inner[1])]
    xs, ys = [q[0] for q in pts], [q[1] for q in pts]
    return min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin

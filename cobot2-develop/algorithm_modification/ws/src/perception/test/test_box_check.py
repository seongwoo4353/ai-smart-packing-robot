"""상자 보기(box_check) · 이미 관찰 자세인지(same_pose) 시험 (2026-11-30). 카메라 · 로봇 없이."""
import math
import os
import sys

import numpy as np
import pytest

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
for pkg in ("robot_control", "perception", "packing_planner"):
    if os.path.join(SRC, pkg) not in sys.path:
        sys.path.insert(0, os.path.join(SRC, pkg))

from perception.box_check import check_placed   # noqa: E402

ORIGIN, YAW = (409.4, 148.7, 36.0), math.radians(-0.19)      # 2호 (11-30 로그)
CORNER, SIZE = (15.0, 60.0, 0.0), (222.0, 52.0, 52.0)        # 오레오 자리


def cloud(top_mm, n=40):
    """상자 바닥 전체 점. 오레오 자리만 top_mm 높이."""
    x, y = np.meshgrid(np.linspace(0, 260, n * 2), np.linspace(0, 170, n))
    z = np.zeros_like(x)
    on = (x >= CORNER[0]) & (x <= CORNER[0] + SIZE[0]) & (y >= CORNER[1]) & (y <= CORNER[1] + SIZE[1])
    z[on] = top_mm
    b = np.stack([x.ravel(), y.ravel(), z.ravel()], axis=1)
    c, s = math.cos(YAW), math.sin(YAW)
    return np.stack([ORIGIN[0] + c * b[:, 0] - s * b[:, 1], ORIGIN[1] + s * b[:, 0] + c * b[:, 1], ORIGIN[2] + b[:, 2]], 1)


@pytest.mark.parametrize("top, want", [(52.0, True), (48.0, True), (0.0, False), (5.0, False)])
def test_placed_by_height(top, want):
    assert check_placed(cloud(top), ORIGIN, YAW, CORNER, SIZE)[0] is want


def test_cannot_judge_without_points():
    ok, text = check_placed(np.zeros((0, 3)), ORIGIN, YAW, CORNER, SIZE)
    assert ok is None and "관찰 자세" in text


def test_same_pose():
    pytest.importorskip("rclpy")
    pytest.importorskip("packing_interfaces.srv")
    from perception.perception_node import same_pose
    t = [568.2, -108.3, 287.6, 180.0, 180.0, 0.0]
    assert same_pose(t, t)
    assert same_pose([568.9, -108.0, 287.0, -90.0, 180.0, 90.0], t)      # B 180: A − C 가 같으면 같은 자세
    assert not same_pose([571.0, -108.3, 287.6, 180.0, 180.0, 0.0], t)   # 2.8 mm 떨어짐
    assert not same_pose([568.2, -108.3, 287.6, 90.0, 180.0, 0.0], t)    # 손목 90° 다름

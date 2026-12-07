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


def test_box_grid_and_flat():
    """5 mm 격자에서 물건 칸 수 = 물건 바닥 넓이, 기울면 평평하지 않음."""
    from perception.box_check import box_grid, flat_check
    grid = box_grid(cloud(52.0, n=170), ORIGIN, YAW, (260, 170, 150))
    assert grid.shape == (52, 34)
    cells = int((np.nan_to_num(grid, nan=0) > 8).sum())
    assert abs(cells - 222 * 52 / 25) < 40
    ok, info = flat_check(cloud(52.0), ORIGIN, YAW, CORNER, SIZE)
    assert ok is True and info["tilt_deg"] < 1
    assert flat_check(cloud(35.0), ORIGIN, YAW, CORNER, SIZE)[0] is False            # 어느 변과도 안 맞는 높이
    tilted = cloud(52.0)
    p = tilted - np.array(ORIGIN)
    on = p[:, 2] > 5
    tilted[on, 2] += (p[on, 1] - p[on, 1].mean()) * math.tan(math.radians(15))
    assert flat_check(tilted, ORIGIN, YAW, CORNER, SIZE)[0] is False
    assert flat_check(np.zeros((0, 3)), ORIGIN, YAW, CORNER, SIZE)[0] is None


def test_empty_table_is_checked_by_depth():
    from perception.table_view import table_clear
    x, y = np.meshgrid(np.linspace(300, 700, 200), np.linspace(-300, 0, 150))
    table = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, 34.8)])
    assert table_clear(table, 34.8)[0] is True
    thing = table.copy()
    thing[:2000, 2] += 30                                                            # 물건
    assert table_clear(thing, 34.8)[0] is False
    assert table_clear(table[:100], 34.8)[0] is None                                 # 가려짐


def test_reach_is_drawn_and_checked():
    from perception.table_view import reach_lines, reach_problem
    from types import SimpleNamespace as NS
    cam = np.eye(4)
    cam[:3, :3] = np.diag([1.0, -1.0, -1.0])                                         # 아래를 봄
    cam[:3, 3] = [600, 0, 500]
    lines = reach_lines(NS(fx=606., fy=606., ppx=320., ppy=240.), cam, 34.8, 210, 705, (640, 480))
    assert lines and all(l.shape[1] == 2 for l in lines)
    assert not reach_problem(500, -150, 200, 715)
    assert "너무 멂" in reach_problem(690, -157, 200, 715)                            # 708 mm (10번 때 오레오 자리)
    assert "너무 가까움" in reach_problem(150, 0, 200, 715)

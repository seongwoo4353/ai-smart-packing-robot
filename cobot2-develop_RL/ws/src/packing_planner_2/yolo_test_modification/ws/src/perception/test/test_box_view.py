"""상자 위 촬영 자세 자동 계산 (box_view.py). 로봇 · 카메라 없이."""
import math
import os
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
for pkg in ("robot_control", "perception"):
    if os.path.join(SRC, pkg) not in sys.path:
        sys.path.insert(0, os.path.join(SRC, pkg))

from perception.box_view import (MIN_CAMERA_MM, TIP_CLEARANCE_MM, box_corners, choose_joint_goal,  # noqa: E402
                                 joint_path_min_z, view_poses)
from robot_control.config import load_config                                               # noqa: E402
from robot_control.dsr_safe import SafetyLimits, pose_problems                              # noqa: E402
from robot_control.transforms import posx_to_matrix                                         # noqa: E402
from robot_control.vision_refine import VisionConfig                                        # noqa: E402

CFG = load_config(None)
VCFG, LIM = VisionConfig.from_config(CFG), SafetyLimits.from_config(CFG)
INTR = NS(fx=606.0, fy=606.0, ppx=320.0, ppy=240.0)
B002 = ((409.4, 148.7, 36.0), math.radians(-0.19), (260.0, 170.0, 150.0))


def test_optical_axis_hits_box_center_and_floor_is_visible():
    poses, why = view_poses(*B002, VCFG, LIM, INTR, (640, 480))
    assert poses, why
    for q in poses:
        cam = posx_to_matrix(q.posx) @ VCFG.tcp_to_camera
        hit = cam[:3, 3] + cam[:3, 2] * (36.0 - cam[2, 3]) / cam[2, 2]
        assert np.allclose(hit[:2], box_corners(*B002, 36.0).mean(axis=0)[:2], atol=0.2)
        assert all(0 < u < 640 and 0 < v < 480 for u, v in q.corners_px)
        assert q.posx[2] >= 186.0 + TIP_CLEARANCE_MM and q.camera_to_floor_mm >= MIN_CAMERA_MM
        assert not pose_problems(q.posx, LIM)


def test_follows_the_box_when_it_moves():
    a = view_poses(*B002, VCFG, LIM, INTR, (640, 480))[0]
    b = view_poses((399.4, 138.7, 36.0), *B002[1:], VCFG, LIM, INTR, (640, 480))[0]
    b = {q.posx[3]: q.posx for q in b}
    same = [(q.posx, b[q.posx[3]]) for q in a if q.posx[3] in b and b[q.posx[3]][2] == q.posx[2]]
    assert same
    for p, q in same:
        assert q[0] - p[0] == pytest.approx(-10.0, abs=0.2) and q[1] - p[1] == pytest.approx(-10.0, abs=0.2)


def test_refuses_out_of_reach_box():
    poses, why = view_poses((700.0, 300.0, 36.0), 0.0, (260.0, 170.0, 150.0), VCFG, LIM, INTR, (640, 480))
    assert not poses and why


# 가짜 로봇: 관절 1 = x, 관절 3 = z (중간이 아래로 처지는 경로도 만들 수 있게 관절 2 사용)
def fk(j):
    return [j[0], 0.0, j[2] - j[1] * (100.0 - j[1]) / 25.0, 0.0, 180.0, 0.0]


def test_path_dip_is_found_and_rejected():
    start = [0.0, 0.0, 300.0, 0.0, 0.0, 0.0]
    straight, dip = [50.0, 0.0, 280.0, 0, 0, 0], [10.0, 100.0, 280.0, 0, 0, 0]
    assert joint_path_min_z(start, straight, fk) == pytest.approx(280.0)
    assert joint_path_min_z(start, dip, fk) < 226.0
    ik = {1: straight, 2: dip}
    pose = lambda k: NS(posx=k)                                                             # noqa: E731
    args = (start, 186.0, ik.get, fk)
    assert choose_joint_goal([pose(2), pose(1)], *args, lambda *_: True)[1] == straight
    assert choose_joint_goal([pose(2)], *args, lambda *_: True)[0] is None
    assert choose_joint_goal([pose(1)], *args, lambda *_: False)[0] is None

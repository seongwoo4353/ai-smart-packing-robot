"""상자 찾기 — 12-03 실물 원자료 회귀 (box_locate dump → 1 mm 칸 최대 높이로 줄임).
17:43 넣은 뒤 확인: 오레오(222 × 52, 높이 52)를 넣었더니 y 벽을 훑는 선 48 개가 모두 오레오 바닥 사각형(+20)을
지나 통째로 버려짐 → y0 · y1 = 0 → '맞닿은 두 변을 못 찾음'. 고침: 물건 칸만 건너뛰고 계속 훑음."""
import math
import os

import numpy as np
import pytest

from packing_looping.box_locate.depth import DepthFrame, depth_points
from packing_looping.box_locate.frame import BoxPose
from packing_looping.box_locate.locator import BoxLocateConfig, locate
from packing_looping.world.camera import Intrinsics, look_down

DATA = os.path.join(os.path.dirname(__file__), "data")
CFG = BoxLocateConfig(enabled=True)


def _load(mode):
    d = np.load(os.path.join(DATA, f"box_locate_real_20261203_{mode}.npz"))
    p = d["pose0"]
    return d["points"].astype(float), BoxPose(p[0], p[1], math.radians(p[2])), tuple(d["inner"]), float(d["wall_top"])


@pytest.mark.parametrize("mode", ["start", "place"])
def test_real_box_found_without_items(mode):
    pts, pose, inner, top = _load(mode)
    f = locate(pts, pose, inner, top, [], CFG)
    assert f.status == "ok" and all(v > 0 for v in f.sides.values())
    assert f.size == pytest.approx((260.0, 170.0), abs=5.0)


@pytest.mark.parametrize("rect", [(19.0, 241.0, 20.0, 72.0), (19.0, 241.0, 100.0, 152.0), (100.0, 152.0, 0.0, 170.0)])
def test_real_place_found_with_low_item_across_box(rect):
    """오레오가 상자 폭 전체를 가로질러 놓여도 (x · y 방향 둘 다) 네 변을 찾음."""
    pts, pose, inner, top = _load("place")
    f = locate(pts, pose, inner, top, [rect], CFG)
    assert f.status == "ok", (f.why, f.sides)
    assert f.size == pytest.approx((260.0, 170.0), abs=5.0)


# ---------------------------------------------------------------- 손가락 (12-03 원자료: 모든 프레임 화면 아래 깊이 150 ~ 200 mm)
INTR = Intrinsics(600.0, 600.0, 320.0, 240.0, 640, 480)


def test_depth_points_drop_too_close_pixels():
    d = np.full((480, 640), 430.5)
    d[447:, 400:480] = 170.0                                   # 손가락
    f = DepthFrame(1.0, 0.0, d, look_down(500.0, 0.0, 465.0), INTR)
    roi = (0.0, 1000.0, -500.0, 500.0)
    assert (depth_points(f, roi)[:, 2] > 250.0).any()         # 지금: 손가락이 z ~295 로 들어옴
    pts = depth_points(f, roi, min_depth_mm=250.0)
    assert len(pts) > 0 and pts[:, 2].max() < 40.0


def test_config_min_depth_default():
    assert BoxLocateConfig().min_depth_mm == 250.0


# ---------------------------------------------------------------- 비뚤어진 상자 (12-03 17:51 '두 변이 직각이 아님 (3.0°)')
# B002 는 짧은 벽(x0 · x1)이 긴 벽보다 2 ~ 3° 더 돌아 있음 (원자료 5개 일관, 11-28 손끝 실측 A→D 3.0°).
def _shear(pts, pose, deg):
    """상자 좌표에서 x += y · tan(deg) → 짧은 벽만 deg 더 기욺 (긴 벽 그대로)."""
    from packing_looping.box_locate.frame import to_base, to_box
    out = pts.copy()
    for i, (x, y) in enumerate(pts[:, :2]):
        xb, yb = to_box(pose, x, y)
        out[i, :2] = to_base(pose, xb + yb * math.tan(math.radians(deg)), yb)
    return out


def test_real_skewed_box_within_6deg_is_found():
    pts, pose, inner, top = _load("start")
    sub = pts[::3]
    f = locate(_shear(sub, pose, -2.0), pose, inner, top, [], CFG)    # 짧은 벽 +2.9 → +4.9°, 긴 벽 +0.2°
    assert f.status == "ok", f.why
    assert CFG.perp_tol_deg == 6.0


def test_real_yaw_follows_long_walls():
    """긴 벽(y0 · y1, 점 길이 182 mm) +0.2° · 짧은 벽(x0 · x1, 119 mm) +2.9° → 상자 각도는 긴 벽 쪽 (반반 섞으면 +1.5°)."""
    pts, pose, inner, top = _load("start")
    f = locate(pts, pose, inner, top, [], CFG)
    assert f.status == "ok"
    assert abs(math.degrees(f.pose.yaw - pose.yaw)) < 0.8


def test_real_1751_place_found():
    pts, pose, inner, top = _load("place2")
    f = locate(pts, pose, inner, top, [], CFG)
    assert f.status == "ok" and f.size == pytest.approx((260.0, 170.0), abs=5.0)

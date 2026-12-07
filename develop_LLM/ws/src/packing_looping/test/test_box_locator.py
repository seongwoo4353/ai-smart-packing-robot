"""상자 찾기 순수 함수 (docs/2026-12-03-상자찾기-설계.md C · B-1)."""
import json
import math
import time
from pathlib import Path

import numpy as np
import pytest

from packing_looping.box_locate.frame import BoxPose, to_base
from packing_looping.box_locate.locator import BoxLocateConfig, Found, decide, identify, locate, reach_check

CFG = BoxLocateConfig()
EXPECT = BoxPose(333.65, 74.22, 0.0)
TRUE = BoxPose(321.0, 66.0, math.radians(-1.8))
INNER = (340.0, 245.0)
TOP = 139.5
SEED = json.loads((Path(__file__).resolve().parents[1] / "config" / "mongo_seed.json").read_text(encoding="utf-8"))["boxes"]


def make_cloud(pose=TRUE, inner=INNER, wall=3.0, wall_top=TOP, table=34.5, outside=None, flaps=None,
               items=(), drop_side=None, step=2.0, wall_dz=None):
    """상자 좌표로 점을 만들어 BASE 로. outside: 변별 바깥 높이 {side: z | None(점 없음)}.
    flaps: 'flat' (벽 높이, 바깥 80 mm) · 'stand' (벽선이 80 mm 더 높음). items: (x0, x1, y0, y1, top_z).
    wall_dz: 변별 벽 윗면 높이 더함 {side: dz}."""
    L, W = inner
    outside, wall_dz = outside or {}, wall_dz or {}
    xs = np.arange(-120.0, L + 120.0, step)
    ys = np.arange(-120.0, W + 120.0, step)
    X, Y = np.meshgrid(xs, ys)
    X, Y = X.ravel(), Y.ravel()
    Z = np.full(X.shape, table + 1.0)
    out = (X < -wall) | (X > L + wall) | (Y < -wall) | (Y > W + wall)
    Z[out] = table
    keep = np.ones(X.shape, bool)
    for side, m in (("x0", X < -wall), ("x1", X > L + wall), ("y0", Y < -wall), ("y1", Y > W + wall)):
        if side in outside:
            if outside[side] is None:
                keep &= ~m
            else:
                Z[m] = outside[side]
    walls = {"x0": (X >= -wall) & (X < 0) & (Y >= -wall) & (Y <= W + wall),
             "x1": (X > L) & (X <= L + wall) & (Y >= -wall) & (Y <= W + wall),
             "y0": (Y >= -wall) & (Y < 0) & (X >= -wall) & (X <= L + wall),
             "y1": (Y > W) & (Y <= W + wall) & (X >= -wall) & (X <= L + wall)}
    for side, m in walls.items():
        Z[m] = wall_top + wall_dz.get(side, 0.0) + (80.0 if flaps == "stand" else 0.0)
        keep |= m
    if flaps == "flat":
        fl = ((X >= -wall - 80) & (X < -wall)) | ((X > L + wall) & (X <= L + wall + 80)) | \
             ((Y >= -wall - 80) & (Y < -wall)) | ((Y > W + wall) & (Y <= W + wall + 80))
        Z[fl & keep] = wall_top
    for x0, x1, y0, y1, top in items:
        Z[(X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)] = top
    X, Y, Z = X[keep], Y[keep], Z[keep]
    bx, by = to_base(pose, X, Y)
    return np.column_stack([bx, by, Z])


def run(points, items_box=(), expect=EXPECT, inner=INNER):
    return locate(points, expect, inner, TOP, list(items_box), CFG)


def close(f: Found, pose=TRUE, tol_mm=2.0, tol_deg=0.3):
    assert f.status == "ok", f.why
    assert math.hypot(f.pose.x - pose.x, f.pose.y - pose.y) <= tol_mm
    assert abs(math.degrees(f.pose.yaw - pose.yaw)) <= tol_deg


def test_finds_shifted_rotated_box():
    f = run(make_cloud())
    close(f)
    assert f.size == pytest.approx(INNER, abs=2.0)


def test_drop_outside_and_nan_same_result():
    close(run(make_cloud(outside={"y1": -200.0})))
    close(run(make_cloud(outside={"y1": None})))


def test_flaps_flat_or_standing_ignored():
    close(run(make_cloud(flaps="flat")))
    close(run(make_cloud(flaps="stand")))


def test_tall_item_against_wall_not_taken_as_wall():
    item = (0.0, 60.0, 20.0, 225.0, 34.5 + 120.0)
    pts = make_cloud(items=[item])
    close(run(pts, items_box=[item[:4]]))
    assert run(pts).status == "not_found"


def test_two_adjacent_sides_enough():
    pts = make_cloud(pose=EXPECT)
    xb = pts[:, 0] - EXPECT.x
    yb = pts[:, 1] - EXPECT.y
    pts = pts[~((xb > 300) | (yb > 200))]
    f = run(pts)
    close(f, pose=EXPECT)
    assert f.sides.get("x1", 0) == 0 and f.sides.get("y1", 0) == 0


def test_one_side_only_not_found():
    pts = make_cloud(pose=EXPECT)
    xb = pts[:, 0] - EXPECT.x
    pts = pts[xb < 100]
    yb = pts[:, 1] - EXPECT.y
    pts = pts[(yb > 30) & (yb < 215)]
    assert run(pts).status == "not_found"


def test_tilted():
    assert run(make_cloud(wall_dz={"y1": 25.0})).status == "tilted"


def test_wrong_size_reported():
    f = run(make_cloud(pose=EXPECT, inner=(260.0, 170.0)))
    assert f.status == "not_found" and "크기" in f.why
    assert f.size == pytest.approx((260.0, 170.0), abs=3.0)
    assert identify(f.size, SEED, 10.0) == "B002"


def test_identify_none_for_unknown():
    assert identify((500.0, 400.0), SEED, 10.0) is None
    assert identify((245.0, 340.0), SEED, 10.0) == "B003"


def test_fast_enough():
    pts = make_cloud(step=1.0)
    assert len(pts) > 200_000
    t = time.perf_counter()
    run(pts)
    assert time.perf_counter() - t <= 0.2


# ---------------------------------------------------------------- Task 4: 따라가기 판정 · 도달 검사
def found_at(pose, status="ok"):
    return Found(pose, INNER, {}, {}, status, "")


def test_decide_same_under_threshold():
    d, dl = decide(EXPECT, found_at(BoxPose(EXPECT.x - 9.0, EXPECT.y, math.radians(3.9))), CFG)
    assert d == "same"


def test_decide_follow():
    d, dl = decide(EXPECT, found_at(BoxPose(EXPECT.x - 14.0, EXPECT.y, math.radians(-1.8))), CFG)
    assert d == "follow" and dl[2] == pytest.approx(14.0)


def test_decide_too_far():
    assert decide(EXPECT, found_at(BoxPose(EXPECT.x - 61.0, EXPECT.y, 0.0)), CFG)[0] == "too_far"
    assert decide(EXPECT, found_at(BoxPose(EXPECT.x - 2.0, EXPECT.y, math.radians(10.5))), CFG)[0] == "too_far"


def test_decide_passes_not_found_and_tilted():
    assert decide(EXPECT, found_at(None, "not_found"), CFG)[0] == "not_found"
    assert decide(EXPECT, found_at(EXPECT, "tilted"), CFG)[0] == "tilted"


SAFETY = {"x_mm": [250.0, 720.0], "y_mm": [-330.0, 330.0], "reach_max_mm": 730.0, "reach_min_mm": 200.0}


def test_reach_check_flags_out_of_y():
    slots = [(50.0, 30.0), (300.0, 230.0)]
    assert reach_check(BoxPose(EXPECT.x, EXPECT.y + 40.0, 0.0), slots, SAFETY) is not None


def test_reach_check_ok():
    assert reach_check(EXPECT, [(50.0, 30.0), (170.0, 120.0)], SAFETY) is None


def test_config_from_yaml_real_only_and_unknown_keys():
    from packing_looping.box_locate.locator import config_from
    warn = []
    c = config_from({"follow_mm": 12, "bogus": 1}, world="real", switch=True, warn=warn.append)
    assert c.enabled is True and c.follow_mm == 12 and warn and "bogus" in warn[0]
    assert config_from({}, world="sim", switch=True, warn=warn.append).enabled is False
    assert config_from({}, world="real", switch=False, warn=warn.append).enabled is False
    assert config_from({"enabled": False}, world="real", switch=True, warn=warn.append).enabled is False
    assert config_from(None, world="real", switch=True, warn=warn.append).follow_mm == 10


def test_line_angle_same_for_both_directions():
    """12-03 실물: 맞닿은 두 변을 잡았는데 '두 변이 직각이 아님 (-177.8°)' — 직선 방향 부호(SVD)에 따라 ±180° 가 남음."""
    import math as _m
    from packing_looping.box_locate.locator import _line_angle
    for rot in (-3.0, -1.1, 0.0, 1.1, 3.0):
        r = _m.radians(rot)
        dy = np.array([-_m.sin(r), _m.cos(r)])         # 상자 y 축 방향 (x0 · x1 변)
        dx = np.array([_m.cos(r), _m.sin(r)])          # 상자 x 축 방향 (y0 · y1 변)
        for d, along_y in ((dy, True), (-dy, True), (dx, False), (-dx, False)):
            assert _m.degrees(_line_angle(d, along_y)) == pytest.approx(rot, abs=1e-6), (rot, d, along_y)

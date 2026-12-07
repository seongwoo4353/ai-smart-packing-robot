"""상자 좌표 변환 (docs/2026-12-03-상자찾기-설계.md '좌표')."""
import math

from packing_looping.box_locate.frame import BoxPose, delta, move_point, rect_aabb, to_base, to_box, yaw_to_base

P = BoxPose(333.65, 74.22, math.radians(3.0))


def test_roundtrip():
    x, y = to_base(P, 100.0, 50.0)
    assert all(abs(a - b) < 1e-9 for a, b in zip(to_box(P, x, y), (100.0, 50.0)))


def test_zero_yaw_is_translation():
    assert to_base(BoxPose(10.0, 20.0, 0.0), 5.0, 6.0) == (15.0, 26.0)


def test_delta_wraps_yaw():
    d = delta(BoxPose(0, 0, math.radians(179)), BoxPose(3, 4, math.radians(-179)))
    assert d[2] == 5.0 and abs(d[3] - 2.0) < 1e-6


def test_move_point_keeps_box_coords():
    b = BoxPose(320.0, 60.0, math.radians(-2.0))
    x, y, yaw = move_point(P, b, *to_base(P, 80.0, 40.0), yaw_to_base(P, 0.3))
    assert all(abs(u - v) < 1e-6 for u, v in zip(to_box(b, x, y), (80.0, 40.0)))
    assert abs(yaw - yaw_to_base(b, 0.3)) < 1e-9


def test_rect_aabb_covers_rotated_box():
    x0, x1, y0, y1 = rect_aabb(P, (340.0, 245.0), 20.0)
    for xb, yb in ((0, 0), (340, 0), (0, 245), (340, 245)):
        x, y = to_base(P, xb, yb)
        assert x0 + 20 <= x + 1e-6 and x <= x1 - 20 + 1e-6 and y0 + 20 <= y + 1e-6 and y <= y1 - 20 + 1e-6

"""상자 찾기 — 관찰 높이 그대로 상자 위를 훑기 (12-03 실물: 대각선 두 꼭짓점 중 셋이 작업 공간 밖 → 주문 보류).

sweep: 상자 둘레를 따라 (꼭짓점 · 변 가운데) 차례로 보고 점을 모아 한 번에 찾는다.
갈 수 없는 시점은 같은 높이 (TCP z) 그대로 로봇 쪽으로 당긴다 (slide_inward)."""
import math

from packing_looping.box_locate.frame import BoxPose, to_box
from packing_looping.box_locate.locator import BoxLocateConfig, sweep_points
from packing_looping.motion.observe_move import slide_inward
from packing_looping.ros.real import workspace_problem
from packing_looping.ros.robot_io import GuardConfig
from test_box_locate_flow import ORIGIN, Perc, make_cloud, run


# ---------------------------------------------------------------- 훑는 시점
def test_sweep_points_loop_around_box_perimeter():
    pts = sweep_points((340.0, 245.0), margin=50.0, step=150.0)
    assert pts[0] == (50.0, 50.0)                                       # 가까운 꼭짓점부터
    assert {(50.0, 50.0), (290.0, 50.0), (290.0, 195.0), (50.0, 195.0)} <= set(pts)   # 네 꼭짓점 다
    assert (170.0, 50.0) in pts and (170.0, 195.0) in pts               # 긴 변은 가운데도
    assert len(pts) == len(set(pts)) == 6
    for a, b in zip(pts, pts[1:]):                                     # 둘레를 따라 (대각선으로 건너뛰지 않음)
        assert a[0] == b[0] or a[1] == b[1]


def test_sweep_points_small_box_is_four_corners():
    assert len(sweep_points((120.0, 100.0), margin=50.0, step=150.0)) in (1, 2, 4)


def test_worker_sweep_visits_all_points_and_finds_box():
    import dataclasses
    import test_box_locate_flow as f
    old = f.CFG
    f.CFG = dataclasses.replace(old, sweep=True)
    try:
        true = BoxPose(321.0, 66.0, math.radians(-1.8))
        r, pl, mot = run(Perc(make_cloud(pose=true)), mode="start")
    finally:
        f.CFG = old
    assert r["status"] == "ok" and r["box"]["decision"] == "follow"
    assert len(mot.looks) == 6                                         # 둘레 6 곳, 다른 대각선 재시도 없음
    p0 = BoxPose(*ORIGIN[:2], 0.0)
    inb = [to_box(p0, *xy) for xy, _ in mot.looks]
    assert min(x for x, _ in inb) < 60 and max(x for x, _ in inb) > 280
    assert min(y for _, y in inb) < 60 and max(y for _, y in inb) > 185


def test_config_sweep_defaults_off():
    c = BoxLocateConfig()
    assert c.sweep is False and c.sweep_step_mm > 0 and c.max_slide_mm > 0


# ---------------------------------------------------------------- 같은 높이로 당기기
def _ws():
    ceil = lambda r: 220.0 if r > 620.0 else 400.0          # noqa: E731  12-03 로그: 반경 650 근처 천장 220
    return workspace_problem(GuardConfig(box=(250.0, 720.0, -330.0, 330.0, 40.0, 700.0), ceiling=ceil))


def test_slide_inward_keeps_z_and_enters_workspace():
    ws = _ws()
    for tgt in ([590.0, 346.0, 287.6, 180.0, 180.0, 0.0],             # y 한계 밖 (12-03 로그)
                [590.0, 276.0, 287.6, 180.0, 180.0, 0.0]):            # 천장 220 위 (반경 651)
        assert ws(tgt)
        p = slide_inward(tgt, ws, max_mm=100.0)
        assert p is not None and ws(p) == ""
        assert p[2:] == tgt[2:]                                          # 높이 · 방향 그대로
        moved = math.hypot(p[0] - tgt[0], p[1] - tgt[1])
        assert 0 < moved <= 100.0
        assert math.hypot(*p[:2]) < math.hypot(*tgt[:2])                  # 로봇 쪽으로


def test_slide_inward_ok_target_unchanged_and_too_far_is_none():
    ws = _ws()
    ok = [450.0, 100.0, 287.6, 180.0, 180.0, 0.0]
    assert slide_inward(ok, ws, max_mm=100.0) == ok
    assert slide_inward([590.0, 600.0, 287.6, 180.0, 180.0, 0.0], ws, max_mm=100.0) is None


# ---------------------------------------------------------------- 실물 이동기 연결
class _Mover:
    def __init__(self, ws):
        self.workspace, self.started = ws, []

    def start(self, posx, fin):
        self.started.append(list(posx))
        fin(True, "도착")
        return True


def _motion():
    from packing_looping.adapters import SkillMotion
    m = SkillMotion.__new__(SkillMotion)
    m.step_, m.look_ = None, None
    m.table_z, m.rise_below_mm = 34.5, 0.0

    class _Ex:
        held = None
    m.ex = _Ex()

    class _Out:
        def tcp(self):
            return [568.0, -108.0, 287.6, 180.0, 180.0, 0.0]
    m.out = _Out()
    m.mover = _Mover(_ws())
    m.view_pose = lambda xy, k: [xy[0] - 33.0, xy[1] + 81.0, 287.6, 180.0, 180.0, 0.0] if k == 0 else None
    return m


def test_look_over_slides_unreachable_view():
    m, got = _motion(), []
    m.look_over((623.0, 265.0), 100.0, lambda ok, why: got.append((ok, why)))
    assert got and got[0][0] is True
    p = m.mover.started[-1]
    assert _ws()(p) == "" and p[2] == 287.6


def test_look_over_gives_up_beyond_max_slide():
    m, got = _motion(), []
    m.look_over((623.0, 265.0), 5.0, lambda ok, why: got.append((ok, why)))
    assert got == [(False, got[0][1])] and "작업 공간" in got[0][1] and not m.mover.started


def test_slide_inward_leaves_margin_inside_limit():
    """12-03 실물: 당긴 자리가 y 329 (한계 330 바로 안) → 다음 시점으로 가는 경로가 한계를 넘어 실패."""
    ws = _ws()
    p = slide_inward([510.0, 346.0, 287.6, 180.0, 180.0, 0.0], ws, max_mm=100.0, margin_mm=20.0)
    assert p is not None and p[1] <= 330.0 - 15.0


# ---------------------------------------------------------------- J6 돌려 보기 (12-03)
def _view_w(xy, dw):
    """실물 카메라 장착값 근사: J6 0° 에서 TCP = 시점 + (−33, +81), J6 가 돌면 이 벡터도 돎."""
    a = math.radians(dw)
    ox, oy = -33.0, 81.0
    rx, ry = ox * math.cos(a) - oy * math.sin(a), ox * math.sin(a) + oy * math.cos(a)
    return [xy[0] + rx, xy[1] + ry, 287.6, 180.0 + dw, 180.0, 0.0]


def test_look_over_turns_j6_before_sliding():
    m, got = _motion(), []
    m.view_pose_wrist = _view_w
    m.look_over((623.0, 265.0), 100.0, lambda ok, why: got.append(ok), wrists=(0.0, 90.0, 180.0, -90.0))
    p = m.mover.started[-1]
    assert got == [True] and p == _view_w((623.0, 265.0), 90.0)          # 당기지 않고 카메라가 정확히 그 점


def test_look_over_keeps_last_wrist_when_it_fits():
    m, got = _motion(), []
    m.view_pose_wrist = _view_w
    w = (0.0, 90.0, 180.0, -90.0)
    m.look_over((623.0, 265.0), 100.0, lambda ok, why: got.append(ok), wrists=w)
    m.look_over((463.0, 195.0), 100.0, lambda ok, why: got.append(ok), wrists=w)   # J6 0 도 되지만 90 그대로
    assert m.mover.started[-1] == _view_w((463.0, 195.0), 90.0)


def test_worker_passes_sweep_wrists():
    import dataclasses
    import test_box_locate_flow as f
    seen = []

    class M(f.Mot):
        def look_over(self, xy, max_slide, done, wrists=(0.0,)):
            seen.append(tuple(wrists))
            self.looks.append((tuple(round(v) for v in xy), 0))
            done(True, "도착")
    old_mot, old = f.Mot, f.CFG
    f.Mot, f.CFG = M, dataclasses.replace(old, sweep=True, sweep_wrist_deg=(0.0, 90.0))
    try:
        run(Perc(make_cloud(pose=BoxPose(321.0, 66.0, 0.0))), mode="start")
    finally:
        f.Mot, f.CFG = old_mot, old
    assert seen and all(s == (0.0, 90.0) for s in seen)


def test_look_over_picks_wrist_needing_least_slide():
    """어느 각도도 여유 안이 아니면, 당김이 가장 적은 각도 (12-03 계산: 0° 100 mm 대신 +90° 조금)."""
    m, got = _motion(), []
    m.view_pose_wrist = _view_w
    tight = lambda p: "" if p[1] <= 300.0 and math.hypot(*p[:2]) <= 700.0 else "밖"   # noqa: E731
    m.mover = _Mover(tight)
    m.look_over((560.0, 328.0), 100.0, lambda ok, why: got.append(ok), wrists=(0.0, 90.0))   # +90 → y 295 (여유 밖)
    assert got == [True]
    p = m.mover.started[-1]
    assert p[3] == 180.0 + 90.0                                            # +90 이 덜 당김
    v = _view_w((560.0, 328.0), 90.0)
    assert math.hypot(p[0] - v[0], p[1] - v[1]) <= 40.0


def test_cloud_summary_reports_height_vs_wall_threshold():
    import numpy as np
    from packing_looping.box_locate.locator import cloud_summary
    pts = np.array([[0, 0, 36.0]] * 90 + [[0, 0, 155.0]] * 10)
    s = cloud_summary(pts, 171.0)
    assert "점 100" in s and "155" in s and "171" in s and "기준 이상 0" in s
    assert cloud_summary(np.zeros((0, 3)), 171.0).startswith("점 0")

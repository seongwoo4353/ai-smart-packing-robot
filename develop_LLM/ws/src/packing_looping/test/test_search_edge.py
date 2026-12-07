"""12-02 실물 후속: 집으러 가며 손목이 빙글빙글 도는 것 · 가장자리에 걸린 물건 보러 가기.

  - 정사각 · 원통 바닥(다이제 70×70): 측정 긴 변이 프레임마다 90° 바뀜 → 추적기 yaw 대칭 π/2
  - 집으러 갈 때 손목 목표 각 고정(큰 변화만 갱신, 횟수 상한), 접근점 시간 초과 → 중단
  - 계획이 물건을 못 찾으면 가장자리 · 낮은 점수로 빠진 그 물건 쪽을 보고 다시 계획 (주문당 상한)
"""
import math

import numpy as np

from packing_looping.adapters import TrackerPerception
from packing_looping.bus import InProcBus
from packing_looping.conductor import Conductor, ConductorConfig
from packing_looping.contracts import Ev, Event, Stage
from packing_looping.motion.skills import SkillConfig, SkillExecutor
from packing_looping.planning.plan import Skill
from packing_looping.ros.observe import Observation, note_edge_candidates, pixel_to_plane
from packing_looping.system import PickCheckConfig
from packing_looping.world.camera import Intrinsics, look_down
from packing_looping.world.track import Detection, TrackConfig, Tracker, Vis, yaw_period_of
from packing_looping.workers import PickCheckWorker

SQUARE = (70.0, 70.0, 106.0)
LONG = (164.0, 88.0, 25.0)


# ------------------------------------------------------------------ 추적기 yaw 대칭
def test_square_footprint_uses_90_degree_symmetry():
    c = TrackConfig()
    assert yaw_period_of(SQUARE, c) == math.pi / 2 and yaw_period_of(LONG, c) == math.pi
    assert yaw_period_of(None, c) == math.pi


def test_square_item_yaw_does_not_jump_when_long_edge_flips():
    tk = Tracker()
    for k in range(12):                                   # 긴 변이 번갈아 잡힘: 10° ↔ 100°
        yaw = math.radians(10.0 if k % 2 == 0 else 100.0)
        tk.step(0.1 * k, [Detection(500.0, 0.0, yaw, 0.0, "다이제", 0.9, SQUARE)], lambda tr: Vis.VISIBLE)
    tr = next(iter(tk.tracks.values()))
    assert len(tk.tracks) == 1
    assert abs(((tr.s[2] - math.radians(10.0)) + math.pi / 4) % (math.pi / 2) - math.pi / 4) < math.radians(3.0)


# ------------------------------------------------------------------ 집으러 갈 때 손목
class Kin:
    def __init__(self, p=(500.0, 0.0, 250.0)):
        self.p, self.y, self.v = np.array(p, float), 0.0, np.zeros(4)

    def tcp(self):
        return self.p.copy()

    def yaw(self):
        return self.y

    def speedl(self, v, t):
        self.v = np.asarray(v, float)

    def gripper_close(self):
        return True, 50.0

    def gripper_open(self, w):
        pass

    def step(self, dt):
        self.p += self.v[:3] * dt
        self.y += self.v[3] * dt


def _pick_until_descend(target_fn, t_max=10.0, cfg=None):
    rb = Kin()
    ex = SkillExecutor(rb, 0.0, cfg or SkillConfig())
    ex.target = target_fn
    ex.queue = [Skill("pick", "x", {"track": "T1"})]
    t, reached = 0.0, None
    while t < t_max:
        ex.tick(t, 0.02)
        rb.step(0.02)
        t += 0.02
        if ex.seg in ("DESCEND", "COMMIT", "CLOSE") and reached is None:
            reached = t
            break
        if ex.outcomes:
            break
    return ex, rb, reached


def test_noisy_yaw_does_not_keep_wrist_spinning():
    """매 틱 yaw 가 ±40° 로 흔들려도(원통 · 정사각 측정) 손목 목표를 고정해 내려간다."""
    rng = np.random.default_rng(0)
    ex, rb, reached = _pick_until_descend(
        lambda tid: (500.0, 0.0, 106.0, float(rng.uniform(-0.7, 0.7)), 0.0, math.pi / 2))
    assert reached is not None and reached < 5.0


def test_relatch_has_limit():
    flip = [0]

    def tg(tid):
        flip[0] += 1
        return (500.0, 0.0, 106.0, math.radians(0.0 if (flip[0] // 25) % 2 == 0 else 40.0), 0.0, math.pi)
    ex, rb, reached = _pick_until_descend(tg, t_max=15.0)
    assert reached is not None                                         # 다시 잡기 상한 뒤에는 고정 → 끝남
    assert ex._ctx.get("yaw_relatches", 0) <= SkillConfig().yaw_relatch_max


def test_transit_timeout_aborts_instead_of_circling():
    t0 = [0.0]

    def moving(tid):                                                    # 목표가 계속 도망감 (닿지 못함)
        t0[0] += 1
        return (500.0 + 3.0 * t0[0], 0.0, 106.0, 0.0, 0.0, math.pi)
    cfg = SkillConfig(transit_timeout_s=2.0)
    rb = Kin()
    ex = SkillExecutor(rb, 0.0, cfg)
    ex.target = moving
    ex.queue = [Skill("pick", "x", {"track": "T1"})]
    t = 0.0
    while t < 8.0 and not ex.outcomes:
        ex.tick(t, 0.02)
        rb.step(0.02)
        t += 0.02
    assert ex.outcomes and ex.outcomes[0].result == "ABORTED"
    assert ex.outcomes[0].data.get("why") == "TRANSIT_TIMEOUT"


# ------------------------------------------------------------------ 가장자리 후보
INTR = Intrinsics(600.0, 600.0, 320.0, 240.0, 640, 480)


def test_pixel_to_plane_hits_point_under_camera():
    T = look_down(500.0, 0.0, 400.0)
    xy = pixel_to_plane(INTR, T, 320.0, 240.0, 30.0)
    assert xy is not None and math.hypot(xy[0] - 500.0, xy[1]) < 1e-6


def test_edge_candidates_only_for_missing_products():
    perc = TrackerPerception((300.0, 700.0, -300.0, 300.0), Tracker())
    ob = Observation(t_cap=1.0, t_recv=1.0)
    ob.T_base_cam = look_down(500.0, 0.0, 400.0)
    ob.excluded_named = [("다이제", (600.0, 400.0, 640.0, 479.0))]     # 오른쪽 아래 가장자리
    assert note_edge_candidates(perc, ob, INTR, 0.0, 1.0) == 1
    c = perc.edge_candidates({"다이제": 1}, 0.0)
    assert len(c) == 1 and c[0][0] == "다이제"
    assert perc.edge_candidates({"OREO_original": 1}, 0.0) == []     # 주문에 없는 상품은 안 감
    assert perc.edge_candidates({"다이제": 1}, 5.0) == []             # 오래된 후보는 안 감


# ------------------------------------------------------------------ 보러 가기 작업자 · 지휘
class Perc:
    def __init__(self, cands):
        self.cands, self.frames = cands, 0

    def edge_candidates(self, need, since):
        return list(self.cands)

    def still_frames_since(self, t):
        return self.frames


class Mot:
    def __init__(self):
        self.looks = []

    def look_at(self, xy, k, done):
        self.looks.append(tuple(xy))
        done(True, "도착")

    def cancel_look(self, why):
        pass


def _search_setup(cands):
    bus, now, got = InProcBus(), [10.0], []
    perc, mot = Perc(cands), Mot()
    w = PickCheckWorker(bus, perc, mot, lambda: now[0], PickCheckConfig(min_still_frames=3))
    bus.subscribe(Ev.SEARCH_DONE, lambda ev: got.append(ev.data))
    return bus, now, got, perc, mot, w


def test_search_looks_at_edge_then_waits_for_still_frames():
    bus, now, got, perc, mot, w = _search_setup([("다이제", 640.0, -120.0)])
    bus.publish(Ev.SEARCH_REQ, Event(Ev.SEARCH_REQ, 10.0, "o1", 1, {"need": {"다이제": 1}}))
    assert mot.looks == [(640.0, -120.0)] and got == []
    perc.frames = 3
    w.tick()
    assert got and got[0]["found"] and got[0]["product"] == "다이제"


def test_search_without_candidates_reports_not_found_without_moving():
    bus, now, got, perc, mot, w = _search_setup([])
    bus.publish(Ev.SEARCH_REQ, Event(Ev.SEARCH_REQ, 10.0, "o1", 1, {"need": {"다이제": 1}}))
    assert mot.looks == [] and got and not got[0]["found"]


def test_conductor_plan_failed_searches_edge_then_asks_human_after_limit():
    bus, now = InProcBus(), [0.0]
    c = Conductor(bus, lambda: now[0], ConductorConfig(edge_search=True, max_edge_searches=1))
    reqs = []
    bus.subscribe(Ev.SEARCH_REQ, lambda ev: reqs.append(ev))
    bus.subscribe(Ev.PERCEIVE_REQ, lambda ev: reqs.append(ev))
    bus.publish(Ev.ORDER, Event(Ev.ORDER, 0.0, "o1", 0, {"items": {"다이제": 1}}))
    bus.publish(Ev.SCENE_READY, Event(Ev.SCENE_READY, 0.0, "o1", 0, None))
    assert c.stage == Stage.PLAN
    bus.publish(Ev.PLAN_FAILED, Event(Ev.PLAN_FAILED, 0.0, "o1", c.version, "작업대에서 못 찾음"))
    assert c.stage == Stage.REOBSERVE and reqs[-1].kind == Ev.SEARCH_REQ
    assert reqs[-1].data["need"] == {"다이제": 1}
    bus.publish(Ev.SEARCH_DONE, Event(Ev.SEARCH_DONE, 0.0, "o1", c.version, {"found": True, "product": "다이제"}))
    assert reqs[-1].kind == Ev.PERCEIVE_REQ                            # 멈춰서 다시 보고
    bus.publish(Ev.SCENE_READY, Event(Ev.SCENE_READY, 0.0, "o1", c.version, None))
    assert c.stage == Stage.REPLAN                                     # 재계획
    bus.publish(Ev.PLAN_FAILED, Event(Ev.PLAN_FAILED, 0.0, "o1", c.version, "작업대에서 못 찾음"))
    assert c.stage == Stage.PAUSED and c._await_human                  # 상한 뒤 사람 확인

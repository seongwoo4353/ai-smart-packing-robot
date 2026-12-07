"""12-04 실물 후속: 물건 3개에서 '관측 공백' 반복 → 사람 · 가장자리 검출 없으면 바로 사람 · 처음 셀 때 가장자리 안 봄.

  - 보임 판정 렌더: GPU 가 없으면 numpy 를 작게 그려 원래 크기로 늘림 (크기 · 라벨 같게)
  - 계획 실패 탐색: 가장자리 검출이 없으면 그 상품을 마지막으로 본 자리로
  - 처음 세기: 여러 시점에서 센 트랙을 id 로 합침
"""
from types import SimpleNamespace

import numpy as np

from packing_looping.adapters import TrackerPerception
from packing_looping.bus import InProcBus
from packing_looping.contracts import Ev, Event
from packing_looping.scene_order import counted_tracks, split_counts
from packing_looping.system import PickCheckConfig
from packing_looping.world import render, render_gpu
from packing_looping.world.camera import Intrinsics, look_down
from packing_looping.world.scene import Obj, Scene
from packing_looping.world.track import Detection, Tracker, TrackState, Vis
from packing_looping.workers import PickCheckWorker

PICKUP = (300.0, 700.0, -300.0, 300.0)


# ------------------------------------------------------------------ 렌더
def test_cpu_frame_render_keeps_full_size_and_labels(monkeypatch):
    monkeypatch.setattr(render_gpu, "available", lambda: False)
    fn, name = render_gpu.frame_render(0.25)
    assert "CPU" in name
    intr = Intrinsics(600.0, 600.0, 424.0, 240.0, 848, 480)
    T = look_down(450.0, 0.0, 400.0)
    sc = Scene(34.5, [Obj("a", (60.0, 40.0, 30.0), 450.0, 0.0), Obj("b", (60.0, 40.0, 30.0), 520.0, 40.0)])
    d, lab = fn(sc, intr, T)
    d0, lab0 = render.render_depth(sc, intr, T)
    assert d.shape == d0.shape and lab.shape == lab0.shape
    for k in (0, 1):                                      # 물건마다 픽셀 수가 원래 해상도와 거의 같음
        n, n0 = int((lab == k).sum()), int((lab0 == k).sum())
        assert n0 > 0 and abs(n - n0) / n0 < 0.15


# ------------------------------------------------------------------ 마지막으로 본 자리
def _seen(perc, product, x, y, t0=1.0, n=5):
    for k in range(n):
        perc.tk.step(t0 + 0.1 * k, [Detection(x, y, 0.0, 0.0, product, 0.9)], lambda tr: Vis.VISIBLE)
    return next(tid for tid, tr in perc.tk.tracks.items() if tr.product == product
                and abs(tr.s[0] - x) < 30 and abs(tr.s[1] - y) < 30)


def test_last_seen_candidate_for_lost_track():
    perc = TrackerPerception(PICKUP, Tracker())
    tid = _seen(perc, "jelly_red", 650.0, -250.0)
    assert perc.last_seen_candidates({"jelly_red": 1}) == []          # 쓸 수 있으면 보러 갈 필요 없음
    perc.tk.mark(tid, TrackState.LOST)
    c = perc.last_seen_candidates({"jelly_red": 1})
    assert len(c) == 1 and c[0][0] == "jelly_red" and abs(c[0][1] - 650.0) < 20
    assert perc.last_seen_candidates({"다이제": 1}) == []              # 필요 없는 상품은 안 감


def test_last_seen_skips_outside_pickup():
    perc = TrackerPerception(PICKUP, Tracker())
    tid = _seen(perc, "jelly_red", 900.0, 0.0)
    perc.tk.mark(tid, TrackState.LOST)
    assert perc.last_seen_candidates({"jelly_red": 1}) == []


class _Perc:
    def __init__(self, edge, last):
        self.edge, self.last, self.frames = edge, last, 0

    def edge_candidates(self, need, since):
        return list(self.edge)

    def last_seen_candidates(self, need):
        return list(self.last)

    def still_frames_since(self, t):
        return self.frames


class _Mot:
    def __init__(self):
        self.looks = []

    def look_at(self, xy, k, done):
        self.looks.append(tuple(xy))
        done(True, "도착")

    def cancel_look(self, why):
        pass


def test_search_falls_back_to_last_seen_place():
    bus, got = InProcBus(), []
    perc, mot = _Perc([], [("jelly_red", 650.0, -250.0)]), _Mot()
    w = PickCheckWorker(bus, perc, mot, lambda: 10.0, PickCheckConfig(min_still_frames=3))
    bus.subscribe(Ev.SEARCH_DONE, lambda ev: got.append(ev.data))
    bus.publish(Ev.SEARCH_REQ, Event(Ev.SEARCH_REQ, 10.0, "o1", 1, {"need": {"jelly_red": 1}}))
    assert mot.looks == [(650.0, -250.0)] and got == []
    perc.frames = 3
    w.tick()
    assert got and got[0]["found"] and got[0]["what"] == "마지막으로 본 자리"


def test_search_prefers_edge_detection():
    bus = InProcBus()
    perc, mot = _Perc([("jelly_red", 600.0, 0.0)], [("jelly_red", 650.0, -250.0)]), _Mot()
    PickCheckWorker(bus, perc, mot, lambda: 10.0, PickCheckConfig(min_still_frames=3))
    bus.publish(Ev.SEARCH_REQ, Event(Ev.SEARCH_REQ, 10.0, "o1", 1, {"need": {"jelly_red": 1}}))
    assert mot.looks == [(600.0, 0.0)]


# ------------------------------------------------------------------ 처음 세기 합치기
def _tr(tid, product, x, state=TrackState.VISIBLE, t=5.0):
    return SimpleNamespace(id=tid, product=product, state=state, p=0.95, t_meas=t, s=np.array([x, 0.0, 0.0]))


def test_scene_counts_merge_by_track_id_across_views():
    first = counted_tracks([_tr("T1", "다이제", 500.0)], PICKUP, 1.0)
    later = counted_tracks([_tr("T1", "다이제", 500.0, TrackState.OUT_OF_VIEW),     # 첫 시점 것 = 시야 밖 → 안 셈
                            _tr("T2", "OREO_original", 680.0)], PICKUP, 1.0)
    acc = {**first, **later}
    got, unknown = split_counts(acc, {"다이제", "OREO_original"})
    assert got == {"OREO_original": 1, "다이제": 1} and unknown == {}

"""12-04 실물: 상자 탐색 중 노드가 카메라 프레임을 하나도 못 받은 채 회복 안 됨 (두 번).
카메라 장치는 계속 보냈고 오류 기록 없음 → 단계별 감시 · 스스로 복구.

  - 짝짓기: 컬러 · 깊이 시각이 한 번 뛰어 차가 일정해지면 그 차를 배워 다시 짝지음
  - 상자 찾기: 두 시점 연속 새 깊이 0장이면 남은 시점을 헛돌지 않고 '카메라 새 영상 없음' 으로 알림
"""
import dataclasses

from packing_looping.ros.observe import FramePairer
from test_box_locate_flow import Perc, make_cloud


def test_pairer_pairs_normally():
    p = FramePairer(0.02)
    assert p.add_depth(1.000, "d") is None
    r = p.add_color(1.002, "c")
    assert r is not None and r[:3] == ("c", "d", 1.000) and abs(r[3] - 0.002) < 1e-9


def test_pairer_normal_stream_does_not_learn_offset():
    """실물 평소: 같은 시각 깊이가 컬러보다 약 2 ms 먼저 옴 → 깊이 쪽은 늘 '아직 짝 없음' 이지만 배우면 안 됨."""
    p = FramePairer(0.02)
    n = 0
    for k in range(200):
        t = 1.0 + k / 30.0
        assert p.add_depth(t, "d") is None
        n += p.add_color(t, "c") is not None
    assert n == 200 and p.offset == 0.0 and p.offset_changes == 0


def test_pairer_learns_constant_clock_offset():
    p = FramePairer(0.02)
    got = []
    for k in range(40):                                    # 컬러 시각이 0.3 s 앞서 뜀 (한 번 뛴 뒤 일정)
        t = 1.0 + k / 30.0
        got.append(p.add_depth(t, f"d{k}"))
        got.append(p.add_color(t + 0.3, f"c{k}"))
    pairs = [g for g in got if g is not None]
    assert abs(p.offset - 0.3) < 0.02 and p.offset_changes >= 1
    assert len(pairs) >= 15                                # 배운 뒤로는 계속 짝


def test_pairer_reset_clears_buffers():
    p = FramePairer(0.02)
    p.add_depth(1.0, "d")
    p.reset()
    assert p.add_color(1.0, "c") is None                   # 비웠으니 짝 없음


class _NoFrames(Perc):
    def depth_frames_since(self, since):
        return []


def test_box_sweep_stops_after_two_empty_views():
    import test_box_locate_flow as f
    old = f.CFG
    f.CFG = dataclasses.replace(old, sweep=True)
    try:
        r, pl, mot = _run_long(_NoFrames(make_cloud()))
    finally:
        f.CFG = old
    assert len(mot.looks) == 2                             # 6 시점을 다 돌지 않음 · 다른 대각선 재시도도 안 함
    assert "카메라 새 영상 없음" in str(r)


def _run_long(perc):
    """run 과 같지만 시점마다 타임아웃(4 s)을 기다릴 만큼 길게."""
    from packing_looping.box_check import BoxCheckConfig
    from packing_looping.bus import InProcBus
    from packing_looping.contracts import Ev, Event
    from packing_looping.workers import BoxCheckWorker
    import test_box_locate_flow as f
    clk, mot, pl = f.Clock(), f.Mot(), f.planner()
    bus, got = InProcBus(), []
    w = BoxCheckWorker(bus, perc, mot, clk, BoxCheckConfig(), locate_cfg=f.CFG, planner=pl, safety=f.SAFETY,
                       seed_boxes=f.SEED, points_fn=lambda fr, roi: fr.points)
    bus.subscribe(Ev.BOX_RESULT, lambda ev: got.append(ev.data))
    bus.subscribe(Ev.CHECK_NOTE, lambda ev: None)
    bus.publish(Ev.BOX_CHECK_REQ, Event(Ev.BOX_CHECK_REQ, 0.0, "o1", 1, {"item": "cup#1", "mode": "start", "remaining": []}))
    for _ in range(100):
        if got:
            break
        clk.t += 1.0
        w.tick()
    assert got, "응답 없음"
    return got[-1], pl, mot

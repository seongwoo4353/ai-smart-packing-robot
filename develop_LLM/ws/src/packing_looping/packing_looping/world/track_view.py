"""추적 ↔ 카메라 (설계 1장 ② · ③): 트랙 목록을 '믿음 장면' 으로 렌더해서, 이번 프레임에 각 트랙이
보여야 하는지(보임 · 가려짐 · 시야 밖) 정한다. 실물 · 가상 같은 함수.

  보임     : 렌더 라벨에서 그 트랙 픽셀 중 '실제로 볼 수 있는' 픽셀 ≥ min_px
  가려짐   : 트랙 바닥 중심이 영상 안에 비치는데 볼 수 있는 픽셀이 적음
             (믿음 속 다른 물건 · 손가락 마스크 · 측정 깊이가 예상보다 훨씬 가까움(손 등) · 깊이 없음(z_min 안))
  시야 밖  : 바닥 중심이 영상 밖이거나 카메라 뒤
측정 깊이를 주면: 가까움 D < D̂ − κσ(D̂) 이거나 D = 0 인 픽셀은 '볼 수 없음'. 멀면(비어 보임) 볼 수 있음으로 센다
→ 물건이 치워지면 보임 + 안 잡힘 = 존재 확률 줄어듦, 손이 덮으면 가려짐 = 그대로.
"""
from __future__ import annotations

import numpy as np

from .camera import Intrinsics
from .render import render_depth
from .scene import Obj, Scene
from .track import FIXED_STATES, Track, Tracker, TrackState, Vis, VisFn

DEFAULT_DIMS = (60.0, 50.0, 40.0)


def track_obj(tr: Track) -> Obj:
    return Obj(tr.id, tuple(tr.dims or DEFAULT_DIMS), float(tr.s[0]), float(tr.s[1]), float(tr.s[2]), 0.0)


def belief_scene(tk: Tracker, table_z: float, include=(TrackState.NEW, TrackState.VISIBLE, TrackState.OCCLUDED,
                                                       TrackState.OUT_OF_VIEW, TrackState.LOOKS_EMPTY,
                                                       TrackState.STASHED)) -> Scene:
    """렌더 · 잔차 · 계획이 쓰는 믿음 장면. 손에 듦 · 상자 안 · 잃음은 수령 공간 장면에서 뺀다."""
    return Scene(table_z, [track_obj(t) for t in tk.tracks.values() if t.state in include])


def project(intr: Intrinsics, t_base_cam: np.ndarray, p_base) -> tuple[float, float, float]:
    """BASE 점 → (u, v, 깊이). 깊이 ≤ 0 이면 카메라 뒤."""
    T = np.linalg.inv(t_base_cam)
    pc = T[:3, :3] @ np.asarray(p_base, float) + T[:3, 3]
    if pc[2] <= 0:
        return -1.0, -1.0, float(pc[2])
    return intr.fx * pc[0] / pc[2] + intr.cx, intr.fy * pc[1] / pc[2] + intr.cy, float(pc[2])


def render_visibility(tk: Tracker, intr: Intrinsics, t_base_cam: np.ndarray, table_z: float,
                      min_px: int = 20, edge_px: int = 2, render=None,
                      mask: np.ndarray | None = None, meas: np.ndarray | None = None,
                      noise=None, kappa: float = 3.0, det_edge_px: int = 0, unknown: bool = False) -> VisFn:
    """한 프레임용 판정 함수를 만든다 (렌더 1번). mask = 손가락 등 못 보는 픽셀 (True), meas = 측정 깊이.

    det_edge_px: 검출 쪽이 화면 가장자리 이 픽셀 안에 걸린 상자를 빼는 여백 (camera_scan.edge_margin_px).
      트랙의 렌더된 윤곽이 그 띠에 닿으면 '보여야 함' 이 아니라 UNKNOWN (12-01: 검출은 10 px 로 빼고 추적은 중심 2 px 로
      '보임' 이라 미검출이 부재 증거로 쌓였다). 중심 기준(edge_px) 과 윤곽 기준(det_edge_px) 은 뜻이 달라 따로 둔다.
    unknown: 이 프레임 전체를 판단 불가로 (빠른 이동 · 시각 불일치 등). 보이는 · 가려진 · 시야 밖 구분 없이 UNKNOWN."""
    if unknown:
        return lambda tr: Vis.OUT if tr.state in FIXED_STATES else Vis.UNKNOWN
    scene = belief_scene(tk, table_z)
    expected, label = (render or render_depth)(scene, intr, t_base_cam)
    blocked = np.zeros(label.shape, bool) if mask is None else mask.copy()
    if meas is not None:
        sig = noise.sigma(expected) if noise is not None else 3.0
        blocked |= (meas <= 0) | (meas < expected - kappa * sig)
    counts: dict[str, int] = {}
    edge_ids: set[str] = set()
    band = None
    if det_edge_px > 0:
        band = np.zeros(label.shape, bool)
        e = int(det_edge_px)
        band[:e, :], band[-e:, :], band[:, :e], band[:, -e:] = True, True, True, True
        touching = set(np.unique(label[band]).tolist())
    for k, ob in enumerate(scene.objects):
        m = (label == k) & ~blocked
        counts[ob.id] = int(m.sum())
        if band is not None and k in touching:
            edge_ids.add(ob.id)

    def vis(tr: Track) -> Vis:
        if tr.state in FIXED_STATES:
            return Vis.OUT
        u, v, z = project(intr, t_base_cam, (tr.s[0], tr.s[1], table_z + tr.z))
        inside = z > 0 and edge_px <= u < intr.width - edge_px and edge_px <= v < intr.height - edge_px
        if not inside:
            return Vis.OUT
        if tr.id in edge_ids:
            return Vis.UNKNOWN                            # 검출이 가장자리라 뺐을 수 있음 → 미검출을 증거로 안 씀
        return Vis.VISIBLE if counts.get(tr.id, 0) >= min_px else Vis.OCCLUDED
    return vis

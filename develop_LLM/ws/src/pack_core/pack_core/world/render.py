"""예측 깊이 렌더 (설계 4.2): 픽셀 광선이 처음 닿는 곳의 깊이.

  D̂(u) = min_s { λ > 0 : T_base_cam(λ K⁻¹[u,1]) ∈ s }   (광선을 z = 1 로 맞춰 λ = 깊이)

상자는 물건 좌표로 옮긴 광선의 slab 검사, 작업대는 평면 교차. numpy 만 쓴다 (Open3D 없이 CPU 수 ms, 160×120 기준).
label = 그 픽셀에 처음 닿은 물건 번호 (scene.objects 순서), 작업대 = -1, 아무 데도 안 닿음 = -2 (depth 0).
"""
from __future__ import annotations

import numpy as np

from .camera import Intrinsics
from .scene import Scene

TABLE = -1
NOTHING = -2


def _ray_box(o: np.ndarray, d: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> np.ndarray:
    """slab 검사: 광선 o + t d (N,3) 가 축 정렬 상자 [lo, hi] 에 처음 닿는 t, 안 닿으면 inf."""
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / d
        t1 = (lo - o) * inv
        t2 = (hi - o) * inv
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tmax >= tmin) & (tmax > 0)
    t = np.where(tmin > 0, tmin, tmax)
    return np.where(hit, t, np.inf)


def render_depth(scene: Scene, intr: Intrinsics, t_base_cam: np.ndarray, pixels=None):
    """반환 (depth, label). pixels=None 이면 (H, W) 영상, (vs, us) 를 주면 그 픽셀만 (N,)."""
    rays_c = intr.rays(pixels)
    r = t_base_cam[:3, :3]
    o_w = t_base_cam[:3, 3]
    d_w = rays_c @ r.T
    n = d_w.shape[0]
    best = np.full(n, np.inf)
    label = np.full(n, NOTHING, dtype=int)

    # 작업대 평면 z = table_z
    with np.errstate(divide="ignore", invalid="ignore"):
        t_tab = (scene.table_z - o_w[2]) / d_w[:, 2]
    t_tab = np.where(np.isfinite(t_tab) & (t_tab > 0), t_tab, np.inf)
    upd = t_tab < best
    best[upd], label[upd] = t_tab[upd], TABLE

    for k, ob in enumerate(scene.objects):
        c, s = np.cos(ob.yaw), np.sin(ob.yaw)
        rz_inv = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])   # BASE → 물건 (회전 −yaw)
        o_l = (o_w - np.array([ob.x, ob.y, 0.0])) @ rz_inv.T
        d_l = d_w @ rz_inv.T
        z0 = scene.table_z + ob.z
        lo = np.array([-ob.dims[0] / 2, -ob.dims[1] / 2, z0])
        hi = np.array([ob.dims[0] / 2, ob.dims[1] / 2, z0 + ob.dims[2]])
        t = _ray_box(np.broadcast_to(o_l, d_l.shape), d_l, lo, hi)
        upd = t < best
        best[upd], label[upd] = t[upd], k

    depth = np.where(np.isfinite(best), best, 0.0)
    if pixels is None:
        return depth.reshape(intr.height, intr.width), label.reshape(intr.height, intr.width)
    return depth, label

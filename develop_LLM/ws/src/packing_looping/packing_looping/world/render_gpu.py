"""예측 깊이 렌더 GPU 판 (render.py 와 같은 식 · 같은 결과). torch 가 있고 CUDA 가 되면 GPU, 아니면 None.

L0 잔차는 매 프레임 돈다 (손목 D435i 848×480 · 물건 수십 개). numpy 판은 해상도를 1/4 로 줄여야 하지만
GPU 판은 원래 해상도 그대로 · 여러 자세(변위 후보 · 카메라 자세)를 한 번에 그릴 수 있다 (render_batch).
torch 는 ~/.venvs/yolo 에만 있다 (시스템 python3 에는 없음) → 없으면 available() 이 False, render.py 를 쓴다.
"""
from __future__ import annotations

from functools import lru_cache

import numpy as np

from .camera import Intrinsics
from .render import NOTHING, TABLE
from .scene import Scene

try:                                   # torch 는 선택
    import torch
except Exception:                      # pragma: no cover - torch 없는 환경
    torch = None


def available() -> bool:
    return torch is not None and torch.cuda.is_available()


def device_name() -> str:
    return torch.cuda.get_device_name(0) if available() else "cpu (torch 없음)" if torch is None else "cpu"


@lru_cache(maxsize=8)
def _rays(fx, fy, cx, cy, w, h, dev):
    vs, us = torch.meshgrid(torch.arange(h, device=dev, dtype=torch.float32),
                            torch.arange(w, device=dev, dtype=torch.float32), indexing="ij")
    return torch.stack([(us - cx) / fx, (vs - cy) / fy, torch.ones_like(us)], dim=-1).reshape(-1, 3)


def _boxes(scene: Scene, dev):
    """물건마다 (회전 −yaw 행렬, 중심, lo, hi) 를 텐서 하나로."""
    n = len(scene.objects)
    if n == 0:
        return None
    a = np.array([[o.yaw, o.x, o.y, o.z, o.dims[0], o.dims[1], o.dims[2]] for o in scene.objects], dtype=np.float32)
    t = torch.as_tensor(a, device=dev)
    c, s = torch.cos(t[:, 0]), torch.sin(t[:, 0])
    z = torch.zeros_like(c)
    o = torch.ones_like(c)
    rz_inv = torch.stack([torch.stack([c, s, z], -1), torch.stack([-s, c, z], -1), torch.stack([z, z, o], -1)], 1)  # (n,3,3)
    ctr = torch.stack([t[:, 1], t[:, 2], z], -1)
    z0 = scene.table_z + t[:, 3]
    lo = torch.stack([-t[:, 4] / 2, -t[:, 5] / 2, z0], -1)
    hi = torch.stack([t[:, 4] / 2, t[:, 5] / 2, z0 + t[:, 6]], -1)
    return rz_inv, ctr, lo, hi


def render_batch(scene: Scene, intr: Intrinsics, t_base_cams, device: str = "cuda", max_elems: float = 2.0e7):
    """자세 B 개를 한 번에 (물건은 max_elems 만큼씩 나눠 메모리 제한). 반환 (depth (B,H,W) float32, label (B,H,W) int64) numpy."""
    T = torch.as_tensor(np.asarray(t_base_cams, dtype=np.float32).reshape(-1, 4, 4), device=device)
    B = T.shape[0]
    rays = _rays(float(intr.fx), float(intr.fy), float(intr.cx), float(intr.cy), intr.width, intr.height, device)
    d_w = torch.einsum("nk,bjk->bnj", rays, T[:, :3, :3])          # (B,N,3)
    o_w = T[:, :3, 3]                                               # (B,3)
    N = rays.shape[0]
    inf = torch.tensor(float("inf"), device=device)
    t_tab = (scene.table_z - o_w[:, 2:3]) / d_w[..., 2]
    t_tab = torch.where(torch.isfinite(t_tab) & (t_tab > 0), t_tab, inf)
    best = t_tab
    label = torch.where(torch.isfinite(t_tab), torch.full((B, N), TABLE, device=device), torch.full((B, N), NOTHING, device=device))
    bx = _boxes(scene, device)
    if bx is not None:
        rz_inv, ctr, lo, hi = bx
        K = rz_inv.shape[0]
        step = max(1, int(max_elems // max(1, B * N)))            # 한 번에 (B · 물건 · 픽셀) ≤ max_elems
        for k0 in range(0, K, step):
            sl = slice(k0, min(K, k0 + step))
            o_l = torch.einsum("kij,bkj->bki", rz_inv[sl], o_w[:, None, :] - ctr[None, sl])    # (B,k,3)
            d_l = torch.einsum("kij,bnj->bkni", rz_inv[sl], d_w)                                # (B,k,N,3)
            inv = 1.0 / d_l
            t1 = (lo[None, sl, None, :] - o_l[:, :, None, :]) * inv
            t2 = (hi[None, sl, None, :] - o_l[:, :, None, :]) * inv
            del d_l, inv
            tmin = torch.nan_to_num(torch.minimum(t1, t2), nan=-float("inf")).amax(-1)
            tmax = torch.nan_to_num(torch.maximum(t1, t2), nan=float("inf")).amin(-1)
            del t1, t2
            hit = (tmax >= tmin) & (tmax > 0)
            t = torch.where(hit, torch.where(tmin > 0, tmin, tmax), inf)                     # (B,k,N)
            tk, k = t.min(1)
            upd = tk < best
            best = torch.where(upd, tk, best)
            label = torch.where(upd, k + k0, label)
    depth = torch.where(torch.isfinite(best), best, torch.zeros_like(best))
    H, W = intr.height, intr.width
    return depth.reshape(B, H, W).cpu().numpy(), label.reshape(B, H, W).cpu().numpy()


def render_depth(scene: Scene, intr: Intrinsics, t_base_cam: np.ndarray, device: str = "cuda"):
    """render.render_depth 와 같은 반환 (영상 전체)."""
    d, l = render_batch(scene, intr, t_base_cam[None], device)
    return d[0], l[0]


def best_render():
    """GPU 가 되면 GPU 판, 아니면 numpy 판을 돌려줌 (부르는 쪽은 신경 안 씀)."""
    if available():
        return render_depth
    from .render import render_depth as cpu
    return cpu


def frame_render(cpu_scale: float = 0.25):
    """매 프레임 보임 판정용 렌더 → (렌더 함수, 이름). GPU 가 되면 원래 해상도 GPU 판.
    아니면 numpy 판을 cpu_scale 해상도로 그린 뒤 가장 가까운 픽셀로 원래 크기로 늘림 (반환 크기는 같음).
    (12-04 실물: numpy 원래 해상도는 물건 하나에 40~130 ms → 물건 3개에서 장면 나이 > 0.5 s '관측 공백' 반복)"""
    if available():
        return render_depth, f"GPU ({device_name()})"
    from .render import render_depth as cpu

    def scaled(scene: Scene, intr: Intrinsics, t_base_cam: np.ndarray):
        small = intr.scaled(cpu_scale)
        d, lab = cpu(scene, small, t_base_cam)
        iy = np.minimum(((np.arange(intr.height) + 0.5) * small.height / intr.height).astype(int), small.height - 1)
        ix = np.minimum(((np.arange(intr.width) + 0.5) * small.width / intr.width).astype(int), small.width - 1)
        return d[np.ix_(iy, ix)], lab[np.ix_(iy, ix)]
    return scaled, f"CPU 1/{round(1 / cpu_scale)} 해상도"

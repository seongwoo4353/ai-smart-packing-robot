"""잔차와 판정 (설계 4.3).

  σ(z) = z² s / (f b) + σ₀                      스테레오 깊이 잡음
  r(u) = (D(u) − D̂(u)) / σ(D̂(u))               u ∈ Ω = 유효 픽셀 − 손가락 마스크
  G = {r > κ}  예상보다 멀다 = 있어야 할 것이 없음
  I = {r < −κ} 예상보다 가깝다 = 무언가 들어옴

물건 k 마다 (Ω_k = 예측 영상에서 물건 k 가 보이는 픽셀, 고리 = Ω_k 를 roi_margin_mm 만큼 넓힌 띠)
  gone_ratio    = |G ∩ Ω_k| / |Ω_k|
  changed_ratio = (|(G ∪ I) ∩ Ω_k| + |I ∩ 고리|) / |Ω_k|
  상태: gone_ratio > gone → "gone",  changed_ratio > moved → "moved",  아니면 "ok"
침입: I 중 "moved" · "gone" 물건의 고리 밖 연결 성분, BASE 넓이 > min_area_mm2. (moved 는 변위 추정 뒤 다시 보면 남는 것만 침입)
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage

from .camera import Intrinsics
from .render import render_depth
from .scene import Scene


@dataclass(frozen=True)
class DepthNoise:
    subpixel: float = 0.08
    focal_px: float = 640.0
    baseline_mm: float = 50.0
    floor_mm: float = 1.0

    def sigma(self, z_mm):
        z = np.asarray(z_mm, float)
        return z * z * self.subpixel / (self.focal_px * self.baseline_mm) + self.floor_mm


@dataclass(frozen=True)
class ResidualConfig:
    kappa: float = 3.0            # 잡음 몇 배부터 다르다
    gone: float = 0.35            # 목표 영역 중 비어 보이는 비율 → 사라짐
    moved: float = 0.08           # 바뀐 비율 → 움직임
    min_area_mm2: float = 400.0   # 침입 최소 넓이 (4 cm²)
    roi_margin_mm: float = 25.0   # 고리 폭 = 변위 추정이 고칠 수 있는 거리 d_L1
    top_band_mm: float = 10.0     # 침입 덩어리 위치 = 윗면에서 이 높이 안의 점 평균


@dataclass
class ObjStatus:
    status: str
    gone_ratio: float
    changed_ratio: float
    n_px: int


@dataclass
class Blob:
    x: float
    y: float
    z_top: float
    area_mm2: float
    n_px: int


@dataclass
class Report:
    objects: dict[str, ObjStatus]
    intrusions: list[Blob]
    r: np.ndarray = field(repr=False)
    expected: np.ndarray = field(repr=False)
    label: np.ndarray = field(repr=False)


def backproject(depth: np.ndarray, vs, us, intr: Intrinsics, t_base_cam: np.ndarray) -> np.ndarray:
    """픽셀 (vs, us) 의 깊이 → BASE 점 (N, 3)."""
    rays = intr.rays((vs, us)) * depth[vs, us][:, None]
    return rays @ t_base_cam[:3, :3].T + t_base_cam[:3, 3]


def ring_px(margin_mm: float, depth_mm: float, focal_px: float) -> int:
    return max(1, int(np.ceil(margin_mm * focal_px / max(depth_mm, 1.0))))


def analyze(meas: np.ndarray, belief: Scene, intr: Intrinsics, t_base_cam: np.ndarray,
            noise: DepthNoise, cfg: ResidualConfig, ignore_mask: np.ndarray | None = None,
            render=None) -> Report:
    """render = 렌더 함수 (기본 numpy). GPU 는 render_gpu.best_render() 를 넘긴다."""
    expected, label = (render or render_depth)(belief, intr, t_base_cam)
    valid = (meas > 0) & (expected > 0)
    if ignore_mask is not None:
        valid &= ~ignore_mask
    r = np.zeros_like(meas)
    r[valid] = (meas[valid] - expected[valid]) / noise.sigma(expected[valid])
    far = valid & (r > cfg.kappa)
    near = valid & (r < -cfg.kappa)

    statuses: dict[str, ObjStatus] = {}
    explained = np.zeros_like(valid)
    for k, ob in enumerate(belief.objects):
        omega = (label == k) & valid
        n = int(omega.sum())
        if n == 0:
            statuses[ob.id] = ObjStatus("unseen", 0.0, 0.0, 0)
            continue
        px = ring_px(cfg.roi_margin_mm, float(np.median(expected[omega])), intr.fx)
        grown = ndimage.binary_dilation(label == k, iterations=px)
        ring = grown & ~(label == k)
        gone_ratio = float((far & omega).sum()) / n
        changed = float(((far | near) & omega).sum() + (near & ring).sum()) / n
        if gone_ratio > cfg.gone:
            st = "gone"
        elif changed > cfg.moved:
            st = "moved"
        else:
            st = "ok"
        if st in ("moved", "gone"):      # 밀려서 반 넘게 비어 보여도, 고리 안 '가까움'은 그 물건일 수 있음
            explained |= grown
        statuses[ob.id] = ObjStatus(st, gone_ratio, changed, n)

    blobs: list[Blob] = []
    comps, ncomp = ndimage.label(near & ~explained)
    for c in range(1, ncomp + 1):
        vs, us = np.nonzero(comps == c)
        d = meas[vs, us]
        area = float(np.sum((d / intr.fx) * (d / intr.fy)))
        if area < cfg.min_area_mm2:
            continue
        pts = backproject(meas, vs, us, intr, t_base_cam)
        z_top = float(np.percentile(pts[:, 2], 98))
        top = pts[pts[:, 2] >= z_top - cfg.top_band_mm]          # 옆면(비스듬히 보인 면) 은 위치에서 뺌
        blobs.append(Blob(float(top[:, 0].mean()), float(top[:, 1].mean()), z_top, area, len(vs)))
    return Report(statuses, blobs, r, expected, label)

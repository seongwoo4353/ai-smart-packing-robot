"""변위 추정 (설계 4.4): 잔차가 '움직임'일 때 YOLO 없이 목표를 고친다.

기본 = 미분 없음 (blob)
  물건 k 의 예측 영역을 roi_margin_mm 만큼 넓힌 곳에서, 물건 윗면 높이 근처의 실제 깊이 점만 BASE 로 되돌려
  cv2.minAreaRect → 중심 · 긴 변 방향. 상자는 180° 대칭이라 yaw 차이는 (−π/2, π/2] 로 접는다.
  (기존 robot_control/vision_refine.nearest_blob + minAreaRect 와 같은 생각, ROS · 두산 import 없이 새로 씀)

선택 = 가우스-뉴턴 다듬기 (refine_gn, 미분 있음)
  δ* = argmin Σ ρ((D(u) − D̂_δ(u)) / σ),  ρ = Huber
  D̂_δ 를 δ 로 미분한 J 는 수치 중앙 차분 (상자 가장자리만 0 이 아님) → (JᵀWJ + λI) Δ = −JᵀW e, 비용이 줄 때만 받음
"""
from __future__ import annotations

from dataclasses import dataclass, replace

import cv2
import numpy as np
from scipy import ndimage

from .camera import Intrinsics
from .render import render_depth
from .residual import DepthNoise, ResidualConfig, backproject, ring_px
from .scene import Scene


@dataclass(frozen=True)
class Displacement:
    ok: bool
    dx: float = 0.0
    dy: float = 0.0
    dyaw: float = 0.0
    n_pts: int = 0
    cost: float = float("inf")
    method: str = "blob"


def _wrap_half_pi(a: float) -> float:
    """상자 대칭: 각 차이를 (−π/2, π/2] 로."""
    a = (a + np.pi / 2) % np.pi - np.pi / 2
    return float(a if a > -np.pi / 2 else a + np.pi)


def _roi(belief: Scene, k: int, intr: Intrinsics, t_base_cam: np.ndarray, cfg: ResidualConfig):
    expected, label = render_depth(belief, intr, t_base_cam)
    own = label == k
    if not own.any():
        return None
    px = ring_px(cfg.roi_margin_mm, float(np.median(expected[own])), intr.fx)
    return ndimage.binary_dilation(own, iterations=px)


def estimate_blob(meas: np.ndarray, belief: Scene, obj_id: str, intr: Intrinsics, t_base_cam: np.ndarray,
                  cfg: ResidualConfig, noise: DepthNoise | None = None, top_tol_mm: float = 8.0,
                  min_pts: int = 30) -> Displacement:
    """noise 를 주면 비용(refine_gn 과 같은 기준)도 계산한다."""
    k = belief.index(obj_id)
    ob = belief.objects[k]
    roi = _roi(belief, k, intr, t_base_cam, cfg)
    if roi is None:
        return Displacement(False)
    vs, us = np.nonzero(roi & (meas > 0))
    pts = backproject(meas, vs, us, intr, t_base_cam)
    top = belief.table_z + ob.z + ob.dims[2]
    pts = pts[np.abs(pts[:, 2] - top) < top_tol_mm]
    if len(pts) < min_pts:
        return Displacement(False, n_pts=len(pts))
    (cx, cy), (w, h), ang = cv2.minAreaRect(pts[:, :2].astype(np.float32))
    long_deg = ang if w >= h else ang + 90.0
    dyaw = _wrap_half_pi(np.deg2rad(long_deg) - ob.yaw)
    d = Displacement(True, float(cx - ob.x), float(cy - ob.y), dyaw, len(pts))
    if noise is not None:
        d = replace(d, cost=_cost(meas, belief, obj_id, d, intr, t_base_cam, roi, noise))
    return d


def _huber_cost(e: np.ndarray, c: float = 2.0) -> float:
    a = np.abs(e)
    return float(np.sum(np.where(a <= c, 0.5 * e * e, c * (a - 0.5 * c))))


def _residual_vec(meas, belief, obj_id, p, intr, t_base_cam, pix, noise):
    ob = belief.get(obj_id)
    sc = belief.with_obj(ob.moved(p[0], p[1], p[2]))
    exp, _ = render_depth(sc, intr, t_base_cam, pixels=pix)
    m = meas[pix]
    ok = (m > 0) & (exp > 0)
    e = np.where(ok, (m - exp) / noise.sigma(np.where(exp > 0, exp, 1.0)), 0.0)
    return e


def _cost(meas, belief, obj_id, d: Displacement, intr, t_base_cam, roi, noise) -> float:
    pix = np.nonzero(roi)
    return _huber_cost(_residual_vec(meas, belief, obj_id, (d.dx, d.dy, d.dyaw), intr, t_base_cam, pix, noise))


def refine_gn(meas: np.ndarray, belief: Scene, obj_id: str, init: Displacement, intr: Intrinsics,
              t_base_cam: np.ndarray, noise: DepthNoise, cfg: ResidualConfig, iters: int = 6,
              steps=(1.5, 1.5, 0.02), huber_c: float = 2.0) -> Displacement:
    if not init.ok:
        return init
    k = belief.index(obj_id)
    roi = _roi(belief, k, intr, t_base_cam, cfg)
    pix = np.nonzero(roi)
    p = np.array([init.dx, init.dy, init.dyaw], float)
    e = _residual_vec(meas, belief, obj_id, p, intr, t_base_cam, pix, noise)
    cost = _huber_cost(e, huber_c)
    start_cost = cost
    lam = 1e-2
    for _ in range(iters):
        jac = np.empty((e.size, 3))
        for j, h in enumerate(steps):
            dp = np.zeros(3)
            dp[j] = h
            ep = _residual_vec(meas, belief, obj_id, p + dp, intr, t_base_cam, pix, noise)
            em = _residual_vec(meas, belief, obj_id, p - dp, intr, t_base_cam, pix, noise)
            jac[:, j] = (ep - em) / (2 * h)
        a = np.abs(e)
        w = np.where(a <= huber_c, 1.0, huber_c / np.maximum(a, 1e-9))
        jtw = jac.T * w
        hess = jtw @ jac
        grad = jtw @ e
        improved = False
        for _ in range(4):
            step = -np.linalg.solve(hess + lam * np.diag(np.diag(hess) + 1e-6), grad)
            e_new = _residual_vec(meas, belief, obj_id, p + step, intr, t_base_cam, pix, noise)
            c_new = _huber_cost(e_new, huber_c)
            if c_new < cost:
                p, e, cost = p + step, e_new, c_new
                lam = max(lam / 3, 1e-4)
                improved = True
                break
            lam *= 10
        if not improved:
            break
    if cost >= start_cost:
        return replace(init, cost=start_cost)
    return Displacement(True, float(p[0]), float(p[1]), _wrap_half_pi(p[2]), init.n_pts, cost, "blob+gn")


@dataclass(frozen=True)
class AcceptConfig:
    """설계 4.4 받아들임: ‖(Δx, Δy)‖ ≤ d_L1, |Δψ| ≤ ψ_L1, 잔차 감소율 ≥ η."""
    d_l1_mm: float = 25.0
    psi_l1_deg: float = 15.0
    eta: float = 0.5


def residual_drop(meas: np.ndarray, belief: Scene, obj_id: str, d: Displacement, intr: Intrinsics,
                  t_base_cam: np.ndarray, noise: DepthNoise, cfg: ResidualConfig) -> float:
    """잔차 감소율 = 1 − 비용(δ*) / 비용(0). 같은 ROI(믿음 기준) 에서 잰다."""
    roi = _roi(belief, belief.index(obj_id), intr, t_base_cam, cfg)
    if roi is None:
        return 0.0
    c0 = _cost(meas, belief, obj_id, Displacement(True), intr, t_base_cam, roi, noise)
    c1 = _cost(meas, belief, obj_id, d, intr, t_base_cam, roi, noise)
    return float(1.0 - c1 / c0) if c0 > 0 else 0.0


def accept(d: Displacement, drop: float, acfg: AcceptConfig = AcceptConfig()) -> tuple[bool, str]:
    """반환 (받아들임, 이유). 아니면 L2 (영역 다시 인식)."""
    if not d.ok:
        return False, "추정 실패"
    if np.hypot(d.dx, d.dy) > acfg.d_l1_mm:
        return False, "변위 큼"
    if abs(np.rad2deg(d.dyaw)) > acfg.psi_l1_deg:
        return False, "회전 큼"
    if drop < acfg.eta:
        return False, f"잔차 감소 {drop:.2f} < η"
    return True, ""


def estimate(meas: np.ndarray, belief: Scene, obj_id: str, intr: Intrinsics, t_base_cam: np.ndarray,
             noise: DepthNoise, cfg: ResidualConfig, refine: bool = False) -> Displacement:
    """기본 blob, refine=True 면 가우스-뉴턴으로 다듬기 (비용이 줄 때만 바뀜)."""
    d = estimate_blob(meas, belief, obj_id, intr, t_base_cam, cfg, noise=noise)
    if not d.ok:
        return d
    return refine_gn(meas, belief, obj_id, d, intr, t_base_cam, noise, cfg) if refine else d

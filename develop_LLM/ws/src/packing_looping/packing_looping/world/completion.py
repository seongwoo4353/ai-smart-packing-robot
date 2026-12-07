"""완료 이미지 비교 (설계 4.7): 물건을 놓은 뒤 계획한 자리와 실제 자리가 같은지.

  D̂_after = Render(S ∪ {X_k ⊕ T_k^box})                  놓았다고 믿는 장면의 예측 깊이
  δ_after = argmin_δ Σ ρ(·)                              4.4 와 같은 변위 추정 (상자 안)
  받아들임 ⇔ ‖δ_xy‖ ≤ τ_xy ∧ |δ_ψ| ≤ τ_ψ ∧ IoU(고정 카메라 윤곽) ≥ τ_IoU ∧ check_placement(T_k · δ)

받아들이면 실제 자리(T_k · δ)를 장면에 넣어 남은 계획을 다시 본다 (안 되면 L3 재계획).
check_placement 는 계획 쪽 함수를 주입한다 (pack_core 는 계획 코드에 묶이지 않게).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import numpy as np

from .camera import Intrinsics
from .displacement import Displacement, estimate
from .residual import DepthNoise, ResidualConfig
from .scene import Obj, Scene


@dataclass(frozen=True)
class CompletionConfig:
    tol_xy_mm: float = 8.0
    tol_yaw_deg: float = 6.0
    tol_iou: float = 0.8
    silhouette_mm: float = 5.0     # 고정 카메라 높이 영상에서 이 높이 넘으면 '물건'


@dataclass
class CompletionResult:
    accept: bool
    reason: str
    delta: Displacement
    iou: float | None
    actual: Obj | None             # 실제 자리 (받아들일 때 장면에 넣을 값)


def silhouette_iou(meas_h: np.ndarray, exp_h: np.ndarray, region: np.ndarray, thr_mm: float) -> float:
    """고정 카메라 높이 영상 두 장의 윤곽 IoU (region 안). 둘 다 비면 1."""
    a = (meas_h > thr_mm) & region
    b = (exp_h > thr_mm) & region
    union = int((a | b).sum())
    return 1.0 if union == 0 else float((a & b).sum()) / union


def compare_after(meas: np.ndarray, belief_after: Scene, obj_id: str, intr: Intrinsics, t_base_cam: np.ndarray,
                  noise: DepthNoise, rcfg: ResidualConfig, ccfg: CompletionConfig = CompletionConfig(),
                  fixed: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None,
                  check_placement: Callable[[Obj], bool] | None = None) -> CompletionResult:
    """meas = 놓은 뒤 손목 깊이, belief_after = 계획한 자리에 놓았다고 믿는 장면.
    fixed = (실제 높이 영상, 예측 높이 영상, 비교 영역) — 고정 카메라가 없으면 None (IoU 검사 생략)."""
    d = estimate(meas, belief_after, obj_id, intr, t_base_cam, noise, rcfg, refine=True)
    if not d.ok:
        return CompletionResult(False, "놓은 물건이 안 보임", d, None, None)
    actual = belief_after.get(obj_id).moved(d.dx, d.dy, d.dyaw)
    iou = None
    if fixed is not None:
        iou = silhouette_iou(fixed[0], fixed[1], fixed[2], ccfg.silhouette_mm)
    if np.hypot(d.dx, d.dy) > ccfg.tol_xy_mm:
        return CompletionResult(False, f"자리 어긋남 {np.hypot(d.dx, d.dy):.1f} mm", d, iou, actual)
    if abs(np.rad2deg(d.dyaw)) > ccfg.tol_yaw_deg:
        return CompletionResult(False, f"방향 어긋남 {np.rad2deg(d.dyaw):.1f}°", d, iou, actual)
    if iou is not None and iou < ccfg.tol_iou:
        return CompletionResult(False, f"윤곽 IoU {iou:.2f}", d, iou, actual)
    if check_placement is not None and not check_placement(actual):
        return CompletionResult(False, "실제 자리로는 배치 검사 불통", d, iou, actual)
    return CompletionResult(True, "", d, iou, actual)

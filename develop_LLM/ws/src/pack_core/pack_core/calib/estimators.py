"""자가 측정 계산식 (기록 → 값). 로봇을 움직이지 않는 순수 함수라 가상 · 실물 기록 모두에 쓴다.

미정 1  명령 → 움직임 지연 τ_cmd      onset_time: 보낸 뒤 처음으로 잡음 k 배를 넘게 움직인 시각
        정지 거리 s(v) = v τ_stop + v²/(2a)       fit_stop_model: v, v² 에 대한 최소제곱
        허용 접근 속도 v_max: s(v) ≤ s_max 를 푸는 v   max_speed_for_stop
미정 2  joint_states 주기 · 흔들림               analyze_stamps
        움직이며 봐도 되는 속도 v_obs ≤ (tol − a g²/8) / j   (보간 오차 + 시각 흔들림)
미정 3  D435i z_min                              find_z_min: 유효 픽셀 비율 ≥ need 인 가장 작은 거리
        잡음 σ(z) = k z² + σ₀                    fit_sigma (음수 없는 최소제곱), subpixel s = k f b
        ℓ_cam = 깊이(가운데) − (TCP z − 작업대 z)   estimate_l_cam
        d_c = z_min − ℓ_cam + m_c
미정 4  고정 카메라 외부값 T_base_cam              solve_extrinsic: PnP (마커 BASE 점 ↔ 픽셀) + 재투영 오차
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


# ---------------------------------------------------------------- 1. 지연 · 정지 거리
def onset_time(ts, ps, t_cmd: float, k_noise: float = 5.0, min_mm: float = 0.05, n_fit: int = 4) -> float | None:
    """ts (N,), ps (N, 3) TCP 기록. t_cmd 뒤 움직이기 시작한 시각.

    문턱(잡음 k 배)을 처음 넘은 시각은 가속 초반만큼 늦다. 출발 직후는 등가속이라 거리 = ½ a (t − t₀)²
    → √거리 가 t 에 직선. 문턱을 넘은 뒤 n_fit 샘플로 직선을 맞춰 t₀ 를 구한다 (안 맞으면 문턱 시각).
    """
    ts = np.asarray(ts, float)
    ps = np.asarray(ps, float).reshape(len(ts), -1)
    before = ts <= t_cmd
    if not before.any():
        return None
    base = ps[before][-1]
    jit = np.linalg.norm(np.diff(ps[before], axis=0), axis=1) if before.sum() > 2 else np.zeros(1)
    thr = max(min_mm, k_noise * float(np.std(jit)) if jit.size else min_mm)
    disp = np.linalg.norm(ps - base, axis=1)
    idx = np.nonzero((~before) & (disp > thr))[0]
    if idx.size == 0:
        return None
    i = int(idx[0])
    t0, t1, d0, d1 = ts[i - 1], ts[i], disp[i - 1], disp[i]
    cross = float(t1) if d1 <= d0 else (float(t0 + (thr - d0) / (d1 - d0) * (t1 - t0)) if d0 < thr else float(t0))
    seg = slice(i, min(i + n_fit, len(ts)))
    if seg.stop - seg.start >= 3:
        slope, icpt = np.polyfit(ts[seg], np.sqrt(disp[seg]), 1)
        if slope > 0:
            t_start = -icpt / slope
            if t_cmd - 0.05 <= t_start <= cross:
                return float(max(t_start, t_cmd))
    return cross


@dataclass(frozen=True)
class StopModel:
    tau_s: float           # 정지 명령 → 감속 시작
    accel: float           # mm/s² 감속
    rms_mm: float          # 맞춤 오차

    def distance(self, v: float) -> float:
        return v * self.tau_s + v * v / (2 * self.accel)


def fit_stop_model(v, s) -> StopModel:
    v, s = np.asarray(v, float), np.asarray(s, float)
    if len(v) < 2:
        raise ValueError("속도 2개 이상 필요")
    a = np.stack([v, v * v], axis=1)
    coef, *_ = np.linalg.lstsq(a, s, rcond=None)
    tau, c2 = float(max(coef[0], 0.0)), float(max(coef[1], 1e-9))
    if coef[0] < 0 or coef[1] <= 0:          # 음수가 나오면 한쪽을 0 으로 두고 다시
        if coef[1] <= 0:
            tau, c2 = float(np.sum(v * s) / np.sum(v * v)), 1e-9
        else:
            tau, c2 = 0.0, float(np.sum(v * v * s) / np.sum(v ** 4))
    pred = v * tau + v * v * c2
    return StopModel(tau, 1.0 / (2.0 * c2), float(np.sqrt(np.mean((pred - s) ** 2))))


def max_speed_for_stop(m: StopModel, s_max_mm: float) -> float:
    """v τ + v²/(2a) = s_max 의 양의 근."""
    a, tau = m.accel, m.tau_s
    return float(a * (-tau + np.sqrt(tau * tau + 2.0 * s_max_mm / a)))


# ---------------------------------------------------------------- 2. joint_states
@dataclass(frozen=True)
class StampStats:
    rate_hz: float
    dt_median_s: float
    jitter_s: float        # dt 표준편차
    gap_p99_s: float
    gap_max_s: float
    n: int


def analyze_stamps(ts) -> StampStats:
    dt = np.diff(np.asarray(ts, float))
    dt = dt[dt > 0]
    if dt.size < 5:
        raise ValueError("joint_states 가 너무 적음")
    med = float(np.median(dt))
    return StampStats(1.0 / med, med, float(np.std(dt)), float(np.percentile(dt, 99)), float(dt.max()), int(dt.size) + 1)


def max_observe_speed(st: StampStats, tol_mm: float, accel: float) -> float:
    """움직이며 찍어도 4.1 보간 자세 오차가 tol 안인 TCP 속도. 보간 오차 a g²/8 (g = p99 간격), 시각 흔들림 v j."""
    interp_err = accel * st.gap_p99_s ** 2 / 8.0
    room = tol_mm - interp_err
    if room <= 0:
        return 0.0
    return float(room / max(st.jitter_s, 1e-4))


# ---------------------------------------------------------------- 3. 깊이 카메라
def plane_stats(depth: np.ndarray, roi: tuple[slice, slice] | None = None) -> tuple[float, float, float]:
    """평평한 작업대를 찍은 깊이에서 (유효 비율, 평면 맞춤 잔차 표준편차, 평균 깊이)."""
    d = depth if roi is None else depth[roi]
    valid = d > 0
    ratio = float(valid.mean())
    if valid.sum() < 20:
        return ratio, float("nan"), float("nan")
    vs, us = np.nonzero(valid)
    z = d[vs, us]
    a = np.stack([us, vs, np.ones_like(us)], axis=1).astype(float)
    coef, *_ = np.linalg.lstsq(a, z, rcond=None)
    return ratio, float(np.std(z - a @ coef)), float(z.mean())


def find_z_min(z, valid_ratio, need: float = 0.9) -> float | None:
    """유효 비율이 need 이상이 되는 가장 작은 거리 (z 오름차순으로 넣는다, 경계는 선형 보간)."""
    z, r = np.asarray(z, float), np.asarray(valid_ratio, float)
    order = np.argsort(z)
    z, r = z[order], r[order]
    ok = np.nonzero(r >= need)[0]
    if ok.size == 0:
        return None
    i = int(ok[0])
    if i == 0:
        return float(z[0])
    z0, z1, r0, r1 = z[i - 1], z[i], r[i - 1], r[i]
    return float(z0 + (need - r0) / (r1 - r0) * (z1 - z0))


@dataclass(frozen=True)
class SigmaFit:
    k: float               # σ = k z² + σ₀ 의 k (= s / (f b))
    sigma0: float
    rms: float

    def subpixel(self, focal_px: float, baseline_mm: float) -> float:
        return self.k * focal_px * baseline_mm


def fit_sigma(z, sig) -> SigmaFit:
    z, sig = np.asarray(z, float), np.asarray(sig, float)
    a = np.stack([z * z, np.ones_like(z)], axis=1)
    coef, *_ = np.linalg.lstsq(a, sig, rcond=None)
    k, s0 = float(coef[0]), float(coef[1])
    if k < 0:
        k, s0 = 0.0, float(sig.mean())
    elif s0 < 0:
        k, s0 = float(np.sum(z * z * sig) / np.sum(z ** 4)), 0.0
    pred = k * z * z + s0
    return SigmaFit(k, s0, float(np.sqrt(np.mean((pred - sig) ** 2))))


def estimate_l_cam(center_depth, tcp_z, table_z: float) -> float:
    """깊이 = (TCP z + ℓ_cam) − 작업대 z  →  ℓ_cam = 깊이 − (TCP z − 작업대 z). 여러 높이의 중앙값."""
    return float(np.median(np.asarray(center_depth, float) - (np.asarray(tcp_z, float) - table_z)))


# ---------------------------------------------------------------- 4. 고정 카메라 외부값
@dataclass(frozen=True)
class Extrinsic:
    t_base_cam: np.ndarray
    rms_px: float
    n: int


def solve_extrinsic(pts_base, pix, k: np.ndarray, dist=None) -> Extrinsic:
    """마커 BASE 점 (N, 3) 과 픽셀 (N, 2) → T_base_cam. 점은 한 평면에 있지 않게 (높이도 바꿔서) 모은다."""
    obj = np.asarray(pts_base, np.float64).reshape(-1, 3)
    img = np.asarray(pix, np.float64).reshape(-1, 2)
    if len(obj) < 6:
        raise ValueError("마커 점 6개 이상 필요")
    dist = np.zeros(5) if dist is None else np.asarray(dist, float)
    ok, rvec, tvec = cv2.solvePnP(obj, img, k, dist, flags=cv2.SOLVEPNP_EPNP)
    if not ok:
        raise RuntimeError("PnP 실패")
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, k, dist, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, k, dist)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
    r, _ = cv2.Rodrigues(rvec)
    t_cam_base = np.eye(4)
    t_cam_base[:3, :3], t_cam_base[:3, 3] = r, tvec.ravel()
    return Extrinsic(np.linalg.inv(t_cam_base), rms, len(obj))

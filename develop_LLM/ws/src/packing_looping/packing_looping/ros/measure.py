"""S7 실물 측정 분석 (설계 6장 S7). 기록은 사람이 실물에서, 여기는 계산만 (합성 자료로 시험).

speedl_latency(t_cmd, ts, ps)   speedl 명령 → TCP 가 move_mm 넘게 움직이기 시작할 때까지 (s)
stop_distance(t_stop, ts, ps)   멈춤(0 속도) 명령 뒤 더 간 거리 (mm) — 감시 0.1 s 가 안전한지
interval_stats(ts)              자세 · joint_states 시각 간격 (평균, 표준편차, 최대 빈틈)
camera_delay(obs, poses, T_tcp_cam)  움직이며 본 고정 표식의 BASE 위치가 가장 덜 흩어지는 지연 Δt (s)
                                     obs = [(받은 시각, 카메라 좌표 표식 xyz mm)]. 결과를 observe 영상 시각에서 뺀다
depth_noise(frames, roi)        같은 자리 여러 장의 깊이: (평균, 점별 표준편차 σ(z), 유효 점 비율)
z_min(rows)                     [(거리 mm, 유효 비율)] → 유효 0.9 이상인 가장 가까운 거리 (D435i 최소 거리)
"""
from __future__ import annotations

import numpy as np

from .observe import t_base_cam


def _dist(ps):
    p = np.asarray(ps, float)[:, :3]
    return np.linalg.norm(p - p[0], axis=1)


def speedl_latency(t_cmd: float, ts, ps, move_mm: float = 0.5) -> float:
    ts = np.asarray(ts, float)
    k = ts >= t_cmd
    moved = _dist(np.asarray(ps, float)[k]) > move_mm
    if not moved.any():
        raise ValueError("명령 뒤 움직임이 없음")
    return float(ts[k][np.argmax(moved)] - t_cmd)


def stop_distance(t_stop: float, ts, ps) -> float:
    ts = np.asarray(ts, float)
    k = ts >= t_stop
    return float(_dist(np.asarray(ps, float)[k]).max())


def interval_stats(ts) -> tuple[float, float, float]:
    d = np.diff(np.asarray(ts, float))
    return float(d.mean()), float(d.std()), float(d.max())


def camera_delay(obs, poses, tcp_to_camera, delays=np.arange(0.0, 0.3, 0.005)) -> float:
    best, best_d = np.inf, 0.0
    for d in delays:
        pts = []
        for t, pc in obs:
            posx = poses.at(t - d)
            if posx is not None:
                pts.append((t_base_cam(posx, tcp_to_camera) @ np.r_[np.asarray(pc, float), 1.0])[:3])
        if len(pts) >= 3:
            spread = float(np.asarray(pts).std(axis=0).sum())
            if spread < best:
                best, best_d = spread, float(d)
    return best_d


def depth_noise(frames, roi) -> tuple[float, float, float]:
    r0, r1, c0, c1 = roi
    a = np.stack([np.asarray(f, float)[r0:r1, c0:c1] for f in frames])
    ok = a > 0
    m = np.where(ok, a, np.nan)
    return float(np.nanmean(m)), float(np.nanmean(np.nanstd(m, axis=0))), float(ok.mean())


def z_min(rows, valid_min: float = 0.9) -> float:
    good = [d for d, v in rows if v >= valid_min]
    if not good:
        raise ValueError("유효 비율을 넘는 거리가 없음")
    return float(min(good))

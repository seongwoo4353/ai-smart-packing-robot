"""객체 추적 (설계 1장 ② 인식 · 추적 / ③ 세계 모델, 6장 S2). ROS 무관.

트랙 하나 = BASE 좌표 물건 하나. 상태 벡터 s = (x, y, yaw) mm · rad, 공분산 P (3×3), 높이 z 는 따로 평균.
측정은 이미 BASE 로 바꾼 값이다 (찍은 순간 자세 → pose_at.py). 측정 잡음은 손목 속도로 키운다:
    R(v) = R0 + k ‖v‖²                   (v = 찍을 때 카메라 속도 mm/s, 움직이며 찍으면 덜 믿음)
연관: 혁신 ν = z − H s, S = P + R, 마할라노비스 d² = νᵀ S⁻¹ ν 가 χ²(3) 문턱 안인 짝만,
      같은 상품이 아니면 짝 안 함, 헝가리안(linear_sum_assignment)으로 비용 합 최소.
존재 확률: log-odds l, 보이는데 안 잡힘 → l += l_miss, 잡힘 → l += l_hit.
      가려짐 · 시야 밖이면 l 그대로 (시야 밖을 잃음으로 보지 않는다).
상태: 새로 · 보임 · 가려짐 · 시야 밖 · 비어 보임 · 잃음 · 손에 듦 · 상자 안 · 임시.
      손에 듦 · 상자 안 · 임시는 동작이 정한다 (mark). 이 상태에서는 안 잡혀도 줄이지 않는다.
사건: NEW_OBJECT (작업 시작 뒤 새로 확정된 트랙), TARGET_MOVED (보임 트랙이 move_event 이상 움직임),
      TRACK_LOST (존재 확률 < p_lost).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Iterable

import numpy as np
from scipy.optimize import linear_sum_assignment


class TrackState(str, Enum):
    NEW = "새로"
    VISIBLE = "보임"
    OCCLUDED = "가려짐"
    OUT_OF_VIEW = "시야 밖"
    LOOKS_EMPTY = "비어 보임"
    LOST = "잃음"
    HELD = "손에 듦"
    IN_BOX = "상자 안"
    STASHED = "임시"


FIXED_STATES = (TrackState.HELD, TrackState.IN_BOX, TrackState.STASHED)


class Vis(str, Enum):
    """이번 프레임에서 그 트랙이 보여야 하는가 (카메라 시야 · 렌더 가림으로 정함)."""
    VISIBLE = "visible"
    OCCLUDED = "occluded"
    OUT = "out"
    UNKNOWN = "unknown"      # 판단 불가 (빠른 이동 · 흐림 · 가장자리 · 깊이 부족 · 시각 불일치): 미검출을 부재 증거로 안 씀


@dataclass(frozen=True)
class Detection:
    x: float
    y: float
    yaw: float
    z: float = 0.0
    product: str | None = None
    score: float = 1.0
    dims: tuple[float, float, float] | None = None


@dataclass
class TrackConfig:
    r0: tuple[float, float, float] = (4.0 ** 2, 4.0 ** 2, math.radians(4.0) ** 2)   # 가만히 찍을 때 잡음 분산
    k_speed: tuple[float, float, float] = (1e-3, 1e-3, 1e-7)                        # R 증가 / (mm/s)²
    q: tuple[float, float, float] = (0.5 ** 2, 0.5 ** 2, math.radians(0.3) ** 2)     # 초당 공정 잡음 (물건은 거의 가만)
    p0: tuple[float, float, float] = (10.0 ** 2, 10.0 ** 2, math.radians(10.0) ** 2) # 새 트랙 처음 공분산
    gate_chi2: float = 11.34          # χ²(3) 99 %
    gate_far_mm: float = 60.0         # 마할라노비스와 별도로 이보다 먼 짝은 안 함
    gate_near_mm: float = 25.0        # 같은 상품이고 이만큼 가까우면 마할라노비스 밖이어도 짝 (밀려서 튐)
    jump_sigma: float = 3.0           # 혁신이 한 축이라도 이 σ 를 넘으면 '튐' → P 를 키워 바로 따라감
    bias_mm: float = 6.0              # 최근 혁신 평균이 이만큼 한쪽으로 치우치면 '밀림' (잡음은 평균하면 0)
    bias_alpha: float = 0.5           # 혁신 평균 갱신 비율
    r_delta: tuple[float, float, float] = (2.0 ** 2, 2.0 ** 2, math.radians(1.5) ** 2)  # 변위 추정 δ 잡음
    l_hit: float = 0.85
    l_miss: float = -0.7
    l_new: float = 0.0                # 새 트랙 처음 log-odds (p = 0.5)
    l_max: float = 4.0
    p_conf: float = 0.8               # 새로 → 보임
    n_conf: int = 2                   # 새로 → 보임 최소 잡힌 수
    p_lost: float = 0.2               # 이보다 낮으면 잃음
    move_event_mm: float = 5.0        # TARGET_MOVED 알림 문턱
    yaw_period: float = math.pi       # 상자형은 180° 돌아도 같은 모양
    square_ratio: float = 0.85        # 바닥 짧은 변 / 긴 변 ≥ 이 값이면 90° 대칭 (정사각 · 원통: 측정 긴 변이 프레임마다 바뀜) [튜닝]


def yaw_period_of(dims, cfg: "TrackConfig") -> float:
    """바닥이 거의 정사각(또는 원통)이면 π/2, 아니면 cfg.yaw_period. 12-02 실물: 다이제(70×70) 측정 yaw 가 90° 씩 뒤집힘."""
    if dims and len(dims) >= 2 and max(dims[0], dims[1]) > 0 \
            and min(dims[0], dims[1]) / max(dims[0], dims[1]) >= cfg.square_ratio:
        return cfg.yaw_period / 2
    return cfg.yaw_period


def _wrap(a: float, period: float) -> float:
    h = period / 2
    return (a + h) % period - h


def _sig(l: float) -> float:
    return 1.0 / (1.0 + math.exp(-l))


@dataclass
class Track:
    id: str
    s: np.ndarray                     # (x, y, yaw)
    P: np.ndarray
    z: float = 0.0
    product: str | None = None
    dims: tuple[float, float, float] | None = None
    state: TrackState = TrackState.NEW
    l: float = 0.0
    hits: int = 0
    misses: int = 0
    t: float = 0.0                    # 마지막 갱신 시각 (예측 포함)
    born_armed: bool = False          # 작업 시작 뒤 생겼나 (NEW_OBJECT 대상)
    ref: np.ndarray | None = None     # 마지막으로 알린 자세 (TARGET_MOVED 는 여기서부터 쌓인 움직임)
    nu_avg: np.ndarray = field(default_factory=lambda: np.zeros(3))   # 최근 혁신 평균
    t_meas: float = -1e9              # 마지막으로 실제 검출과 짝지어진 관측 시각 (집기 직전 확인: 새 관측인지)
    meas_speed: float = 0.0           # 그때 카메라 속도 mm/s

    @property
    def p(self) -> float:
        return _sig(self.l)

    @property
    def xy(self) -> np.ndarray:
        return self.s[:2].copy()


@dataclass(frozen=True)
class Event:
    kind: str                         # NEW_OBJECT · TARGET_MOVED · TRACK_LOST
    track: str
    t: float
    data: dict = field(default_factory=dict)


VisFn = Callable[[Track], Vis]


class Tracker:
    """트랙 목록. step() 한 번 = 관측 한 장."""

    def __init__(self, cfg: TrackConfig | None = None):
        self.cfg = cfg or TrackConfig()
        self.tracks: dict[str, Track] = {}
        self.armed = False            # arm() 뒤 생긴 트랙만 NEW_OBJECT
        self._n = 0
        self._speed = 0.0             # 이번 측정의 카메라 속도 (mm/s)

    # ---------------------------------------------------------------- 밖에서 부르는 것
    def arm(self) -> None:
        """물건 수령 촬영이 끝나 작업을 시작함. 이후 새로 확정되는 트랙은 NEW_OBJECT 사건."""
        self.armed = True

    def mark(self, track_id: str, state: TrackState, pose: tuple[float, float, float] | None = None,
             z: float | None = None) -> None:
        """동작이 정하는 상태 (손에 듦 · 상자 안 · 임시) 또는 놓은 실제 자리."""
        tr = self.tracks[track_id]
        tr.state = state
        if pose is not None:
            tr.s = np.array(pose, dtype=float)
            tr.P = np.diag(self.cfg.r0)
        if z is not None:
            tr.z = z
        if state in (TrackState.STASHED, TrackState.IN_BOX):
            tr.l = max(tr.l, self.cfg.l_max / 2)

    def release(self, track_id: str) -> None:
        """고정 상태를 풀어 다시 측정으로 갱신 (예: 임시 자리에서 다시 집을 차례)."""
        tr = self.tracks[track_id]
        if tr.state in FIXED_STATES:
            tr.state = TrackState.VISIBLE

    def measurement_noise(self, cam_speed: float) -> np.ndarray:
        c = self.cfg
        return np.diag([r + k * cam_speed ** 2 for r, k in zip(c.r0, c.k_speed)])

    def active(self) -> list[Track]:
        return [t for t in self.tracks.values() if t.state != TrackState.LOST]

    def step(self, t: float, detections: Iterable[Detection], visibility: VisFn,
             cam_speed: float = 0.0) -> list[Event]:
        dets = list(detections)
        self._speed = float(cam_speed)
        R = self.measurement_noise(cam_speed)
        self._predict(t)
        cand = [tr for tr in self.tracks.values() if tr.state not in FIXED_STATES and tr.state != TrackState.LOST]
        pairs, free_dets = self._associate(cand, dets, R)
        events: list[Event] = []
        matched = set()
        for ti, di in pairs:
            tr = cand[ti]
            matched.add(tr.id)
            events += self._hit(tr, dets[di], R, t)
        for tr in cand:
            if tr.id not in matched:
                events += self._miss(tr, visibility(tr), t)
        for di in free_dets:
            self._spawn(dets[di], R, t)
        return events

    def update_delta(self, track_id: str, delta: tuple[float, float, float], t: float,
                     cam_speed: float = 0.0) -> list[Event]:
        """변위 추정(displacement.estimate) 결과 δ 를 측정으로 넣음. 렌더 → 잔차 → δ 는 검출 없이 매 프레임 가능."""
        tr = self.tracks[track_id]
        z = tr.s + np.asarray(delta, dtype=float)
        det = Detection(float(z[0]), float(z[1]), float(z[2]), tr.z, tr.product)
        self._predict(t)
        c = self.cfg
        self._speed = float(cam_speed)
        R = np.diag([r + k * cam_speed ** 2 for r, k in zip(c.r_delta, c.k_speed)])
        return self._hit(tr, det, R, t)

    # ---------------------------------------------------------------- 안쪽
    def _predict(self, t: float) -> None:
        q = np.diag(self.cfg.q)
        for tr in self.tracks.values():
            dt = max(0.0, t - tr.t)
            if tr.state not in FIXED_STATES:
                tr.P = tr.P + q * dt
            tr.t = max(tr.t, t)

    def period(self, tr: Track, d: Detection | None = None) -> float:
        return yaw_period_of(tr.dims or (d.dims if d is not None else None), self.cfg)

    def _innov(self, tr: Track, d: Detection) -> np.ndarray:
        nu = np.array([d.x, d.y, d.yaw]) - tr.s
        nu[2] = _wrap(nu[2], self.period(tr, d))
        return nu

    def _associate(self, cand: list[Track], dets: list[Detection], R: np.ndarray):
        if not cand or not dets:
            return [], list(range(len(dets)))
        BIG = 1e9
        C = np.full((len(cand), len(dets)), BIG)
        for i, tr in enumerate(cand):
            Sinv = np.linalg.inv(tr.P + R)
            for j, d in enumerate(dets):
                if tr.product and d.product and tr.product != d.product:
                    continue
                nu = self._innov(tr, d)
                if math.hypot(nu[0], nu[1]) > self.cfg.gate_far_mm:
                    continue
                d2 = float(nu @ Sinv @ nu)
                near = bool(tr.product and tr.product == d.product and math.hypot(nu[0], nu[1]) <= self.cfg.gate_near_mm)
                if d2 <= self.cfg.gate_chi2:
                    C[i, j] = d2
                elif near:
                    C[i, j] = self.cfg.gate_chi2 + math.hypot(nu[0], nu[1])     # 문턱 안 짝보다 뒤
        rows, cols = linear_sum_assignment(C)
        pairs = [(r, c) for r, c in zip(rows, cols) if C[r, c] < BIG]
        used = {c for _, c in pairs}
        return pairs, [j for j in range(len(dets)) if j not in used]

    def _hit(self, tr: Track, d: Detection, R: np.ndarray, t: float) -> list[Event]:
        c = self.cfg
        nu = self._innov(tr, d)
        sd = np.sqrt(np.diag(tr.P + R))
        tr.nu_avg = (1 - c.bias_alpha) * tr.nu_avg + c.bias_alpha * nu
        jump = np.any(np.abs(nu) > c.jump_sigma * sd) or math.hypot(tr.nu_avg[0], tr.nu_avg[1]) > c.bias_mm
        if jump:                                         # 밀려서 튐: 정지 모델을 믿지 않고 측정 쪽으로
            tr.P = tr.P + np.diag(np.maximum(nu, tr.nu_avg) ** 2)
            tr.nu_avg = np.zeros(3)
        S = tr.P + R
        K = tr.P @ np.linalg.inv(S)
        tr.s = tr.s + K @ nu
        tr.s[2] = _wrap(tr.s[2], self.period(tr, d))
        tr.P = (np.eye(3) - K) @ tr.P
        tr.z = 0.7 * tr.z + 0.3 * d.z if tr.hits else d.z
        if d.product and not tr.product:
            tr.product = d.product
        if d.dims and not tr.dims:
            tr.dims = d.dims
        tr.l = min(c.l_max, tr.l + c.l_hit)
        tr.hits += 1
        tr.misses = 0
        tr.t = t
        tr.t_meas = t
        tr.meas_speed = self._speed
        ev: list[Event] = []
        if tr.state == TrackState.NEW:
            if tr.p >= c.p_conf and tr.hits >= c.n_conf:
                tr.state = TrackState.VISIBLE
                tr.ref = tr.s.copy()
                if tr.born_armed:
                    ev.append(Event("NEW_OBJECT", tr.id, t, {"xy": tr.xy.tolist(), "product": tr.product}))
            return ev
        if tr.ref is None:
            tr.ref = tr.s.copy()
        moved = float(np.hypot(*(tr.s[:2] - tr.ref[:2])))
        tr.state = TrackState.VISIBLE
        if moved >= c.move_event_mm:
            ev.append(Event("TARGET_MOVED", tr.id, t, {"dxy_mm": (tr.s[:2] - tr.ref[:2]).tolist(),
                                                       "dyaw": float(_wrap(tr.s[2] - tr.ref[2], self.period(tr)))}))
            tr.ref = tr.s.copy()
        return ev

    def _miss(self, tr: Track, vis: Vis, t: float) -> list[Event]:
        c = self.cfg
        if vis == Vis.OCCLUDED:
            if tr.state != TrackState.NEW:
                tr.state = TrackState.OCCLUDED
            return []
        if vis == Vis.OUT:
            if tr.state != TrackState.NEW:
                tr.state = TrackState.OUT_OF_VIEW
            return []
        if vis == Vis.UNKNOWN:                            # 상태 · 존재 확률 그대로
            return []
        tr.l = max(-c.l_max, tr.l + c.l_miss)
        tr.misses += 1
        if tr.p < c.p_lost:
            was_new = tr.state == TrackState.NEW
            tr.state = TrackState.LOST
            return [] if was_new else [Event("TRACK_LOST", tr.id, t, {"xy": tr.xy.tolist(), "product": tr.product})]
        if tr.state != TrackState.NEW:
            tr.state = TrackState.LOOKS_EMPTY
        return []

    def _spawn(self, d: Detection, R: np.ndarray, t: float) -> Track:
        self._n += 1
        tid = f"T{self._n}"
        P = np.maximum(np.diag(self.cfg.p0), R)        # 처음 한 번 본 것은 측정 잡음보다 믿지 않음
        tr = Track(tid, np.array([d.x, d.y, d.yaw], dtype=float), P, d.z, d.product, d.dims,
                   TrackState.NEW, self.cfg.l_new + self.cfg.l_hit, 1, 0, t, self.armed)
        tr.t_meas, tr.meas_speed = t, self._speed
        if tr.p >= self.cfg.p_conf and tr.hits >= self.cfg.n_conf:
            tr.state = TrackState.VISIBLE
        self.tracks[tid] = tr
        return tr

    # ---------------------------------------------------------------- 요약 (오케스트라 상태 JSON 용)
    def summary(self) -> list[dict]:
        return [{"id": tr.id, "product": tr.product, "state": tr.state.value,
                 "xy_mm": [round(float(v), 1) for v in tr.s[:2]], "yaw_deg": round(math.degrees(tr.s[2]), 1),
                 "p": round(tr.p, 2), "sigma_xy_mm": round(math.sqrt(max(tr.P[0, 0], tr.P[1, 1])), 1)}
                for tr in self.tracks.values()]


def fov_visibility(cam_xy: tuple[float, float], radius_mm: float,
                   occluded: Callable[[Track], bool] | None = None) -> VisFn:
    """간단한 보임 판정: 카메라 바로 아래 원 안이면 보임 (가림 함수가 있으면 먼저). 실물은 렌더 라벨로 바꾼다."""
    cx, cy = cam_xy

    def vis(tr: Track) -> Vis:
        if math.hypot(tr.s[0] - cx, tr.s[1] - cy) > radius_mm:
            return Vis.OUT
        if occluded and occluded(tr):
            return Vis.OCCLUDED
        return Vis.VISIBLE
    return vis

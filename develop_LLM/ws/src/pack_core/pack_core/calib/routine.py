"""자가 측정 루틴: 오케스트라가 시작할 때 돌려 미정 1 ~ 4 의 값을 정한다.

안전 약속
  - 모든 이동은 home 주변 안전 상자(SafetyBounds.box_mm) 안, 속도 상한 speed_cap 이하. 이동 목표가 상자 밖이면 안 보냄.
  - 기다리는 동안에도 0.05 s 마다 음성 정지(stop_requested)를 보고, 들어오면 stop() 후 CalibAborted.
  - 측정값은 범위 검사(checks)를 통과해야 쓰고, 못 넘으면 그 항목은 needs_human 으로 남긴다 (값을 지어내지 않음).
  - 처음 측정값은 사람이 한 번 확인 → DB Calibration 에 저장 → 다음부터는 바뀐 정도만 비교 (저장은 db_node 몫).
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np

from ..workspace import WORKSPACE, Workspace
from ..world.residual import DepthNoise
from ..world_api import CalibWorld
from . import estimators as E


class CalibAborted(RuntimeError):
    pass


@dataclass(frozen=True)
class SafetyBounds:
    speed_cap: float = 100.0          # mm/s 자가 측정 · 접근 최대
    stop_max_mm: float = 10.0         # [제안] 정지 명령 뒤 더 가도 되는 거리 → 접근 v_max 를 여기서 정함
    box_mm: float = 80.0              # home 에서 ±이 범위 안에서만 움직임 (xy), z 는 아래 min_clear_mm
    min_clear_mm: float = 15.0        # [제안] TCP(손끝) 가 빈 작업대 위 이만큼 아래로는 안 감 (z_min 경계를 보려면 낮아야 함)
    max_rise_mm: float = 260.0
    latency_max_s: float = 0.25       # 넘으면 1차(amovel 구간) 방식도 느림 → 사람 확인
    rate_min_hz: float = 50.0
    z_min_range: tuple[float, float] = (50.0, 250.0)
    l_cam_range: tuple[float, float] = (20.0, 200.0)
    extrinsic_rms_px: float = 2.0
    pose_tol_mm: float = 2.0          # 4.1 보간 자세 허용 오차
    workspace: Workspace | None = WORKSPACE   # 작업대 평면도 홈 영역 밖 xy 로는 안 감 (None = 검사 안 함, 가상 시험용)


@dataclass(frozen=True)
class CalibPlan:
    latency_trials: int = 5
    latency_step_mm: float = 20.0
    latency_speed: float = 30.0
    stop_speeds: tuple[float, ...] = (20.0, 40.0, 60.0, 80.0)
    stop_travel_mm: float = 120.0
    rate_listen_s: float = 2.0
    depth_rises_mm: tuple[float, ...] = tuple(float(h) for h in range(10, 231, 10))   # 작업대 위 TCP 높이 (최소 간격 뒤)
    depth_frames: int = 3
    depth_fine_mm: float = 2.0        # z_min 경계 근처 다시 재는 간격
    marker_grid_mm: float = 60.0
    marker_rises_mm: tuple[float, ...] = (80.0, 160.0, 240.0)
    focal_px: float = 640.0           # D435i 깊이 초점 (해상도별, 카메라 정보에서 읽어 넣음)
    baseline_mm: float = 50.0
    commit_margin_mm: float = 10.0    # m_c [제안]
    settle_s: float = 0.4


@dataclass
class CalibItem:
    name: str
    value: dict
    ok: bool
    checks: list[str] = field(default_factory=list)
    needs_human: str = ""


@dataclass
class CalibReport:
    items: dict[str, CalibItem] = field(default_factory=dict)
    params: dict = field(default_factory=dict)        # 다른 모듈이 바로 쓰는 값
    aborted: str = ""

    def to_dict(self) -> dict:
        return {"items": {k: asdict(v) for k, v in self.items.items()}, "params": self.params, "aborted": self.aborted}


# ---------------------------------------------------------------- 안전 이동
class _Mover:
    def __init__(self, w: CalibWorld, home: np.ndarray, b: SafetyBounds):
        self.w, self.home, self.b = w, np.asarray(home, float), b

    def guard(self) -> None:
        if self.w.stop_requested():
            self.w.stop()
            raise CalibAborted("음성 정지")

    def wait(self, sec: float) -> None:
        end = self.w.now() + sec
        while self.w.now() < end:
            self.guard()
            self.w.wait(min(0.05, end - self.w.now()))
        self.guard()

    def check_target(self, p) -> np.ndarray:
        p = np.asarray(p, float)
        if np.any(np.abs(p[:2] - self.home[:2]) > self.b.box_mm + 1e-6):
            raise CalibAborted(f"안전 상자 밖 목표 {p.round(1).tolist()}")
        if self.b.workspace is not None and not self.b.workspace.contains(p[0], p[1]):
            raise CalibAborted(f"작업 공간(평면도) 밖 목표 {p.round(1).tolist()}")
        rise = p[2] - self.w.table_z
        if rise < self.b.min_clear_mm - 1e-6 or rise > self.b.max_rise_mm + 1e-6:
            raise CalibAborted(f"높이 범위 밖 목표 {rise:.0f} mm")
        return p

    def send(self, p, speed: float) -> float:
        self.guard()
        return self.w.move_async(self.check_target(p), min(speed, self.b.speed_cap))

    def go(self, p, speed: float, timeout: float = 10.0) -> None:
        p = self.check_target(p)
        self.send(p, speed)
        end = self.w.now() + timeout
        while np.linalg.norm(self.w.tcp() - p) > 0.3:
            if self.w.now() > end:
                raise CalibAborted("이동 시간 초과")
            self.wait(0.05)
        self.wait(0.1)


def _tcp_track(w: CalibWorld, t_from: float):
    js = [(t, w.fk(q)) for t, q in w.joint_states() if t >= t_from]
    ts = np.array([t for t, _ in js])
    ps = np.array([p for _, p in js]).reshape(len(js), 3)
    return ts, ps


def _at(ts, ps, t: float) -> np.ndarray:
    return np.array([np.interp(t, ts, ps[:, i]) for i in range(3)])


# ---------------------------------------------------------------- 항목별
def calib_joint_rate(m: _Mover, plan: CalibPlan, b: SafetyBounds) -> CalibItem:
    t0 = m.w.now()
    m.wait(plan.rate_listen_s)
    ts = [t for t, _ in m.w.joint_states() if t >= t0]
    st = E.analyze_stamps(ts)
    ok = st.rate_hz >= b.rate_min_hz
    return CalibItem("joint_states", asdict(st), ok, [f"주기 {st.rate_hz:.0f} Hz ≥ {b.rate_min_hz:.0f}"],
                     "" if ok else "joint_states 가 느림 → 4.1 보간 대신 멈춰서 찍기")


def calib_latency(m: _Mover, plan: CalibPlan, b: SafetyBounds, axis=(1.0, 0.0, 0.0)) -> CalibItem:
    axis = np.asarray(axis, float)
    lat = []
    for i in range(plan.latency_trials):
        start = m.w.tcp().copy()
        sign = 1.0 if i % 2 == 0 else -1.0
        t_cmd = m.send(start + sign * plan.latency_step_mm * axis, plan.latency_speed)
        m.wait(plan.latency_step_mm / plan.latency_speed + 0.5)
        ts, ps = _tcp_track(m.w, t_cmd - 0.3)
        on = E.onset_time(ts, ps, t_cmd)
        if on is not None:
            lat.append(on - t_cmd)
    m.go(m.home, plan.latency_speed)
    if not lat:
        return CalibItem("명령 지연", {}, False, ["움직임을 못 봄"], "로봇이 안 움직임 → 연결 · 모드 확인")
    med, p95 = float(np.median(lat)), float(np.percentile(lat, 95))
    ok = p95 <= b.latency_max_s
    return CalibItem("명령 지연", {"median_s": med, "p95_s": p95, "n": len(lat)}, ok,
                     [f"p95 {p95 * 1000:.0f} ms ≤ {b.latency_max_s * 1000:.0f} ms"],
                     "" if ok else "지연 큼 → 구간을 짧게 · 접근 속도 낮춤 (사람 확인)")


def calib_stop(m: _Mover, plan: CalibPlan, b: SafetyBounds, axis=(1.0, 0.0, 0.0)) -> tuple[CalibItem, E.StopModel | None]:
    axis = np.asarray(axis, float)
    half = min(plan.stop_travel_mm / 2, b.box_mm)
    a_pt, b_pt = m.home - half * axis, m.home + half * axis
    vs, ss = [], []
    for v in plan.stop_speeds:
        v = min(v, b.speed_cap)
        m.go(a_pt, plan.latency_speed)
        t_cmd = m.send(b_pt, v)
        end = m.w.now() + 2 * half / v + 1.0
        reached = False
        while m.w.now() < end:                                   # 정해진 속도에 닿을 때까지
            m.wait(0.02)
            ts, ps = _tcp_track(m.w, m.w.now() - 0.1)
            if len(ts) >= 3:
                speed = np.linalg.norm(ps[-1] - ps[0]) / max(ts[-1] - ts[0], 1e-6)
                if speed >= 0.95 * v and np.linalg.norm(ps[-1] - b_pt) > half * 0.5:
                    reached = True
                    break
        if not reached:
            continue
        t_s = m.w.stop()
        m.wait(plan.settle_s)
        ts, ps = _tcp_track(m.w, t_cmd)
        p_s, p_f = _at(ts, ps, t_s), m.w.tcp()
        if np.linalg.norm(p_f - b_pt) < 1.0:                     # 끝까지 가 버림 → 정지 거리 못 잼
            continue
        vs.append(v)
        ss.append(float(axis @ (p_f - p_s)))
    m.go(m.home, plan.latency_speed)
    if len(vs) < 2:
        return CalibItem("정지 거리", {"v": vs, "s": ss}, False, ["측정 2개 미만"], "정지 거리 못 잼 → 사람 확인"), None
    model = E.fit_stop_model(vs, ss)
    v_ok = min(b.speed_cap, E.max_speed_for_stop(model, b.stop_max_mm))
    val = {"v": vs, "s_mm": ss, "tau_s": model.tau_s, "accel": model.accel, "rms_mm": model.rms_mm,
           "v_max_for_stop": v_ok}
    ok = model.rms_mm <= 1.0 and v_ok > 5.0
    return CalibItem("정지 거리", val, ok,
                     [f"맞춤 오차 {model.rms_mm:.2f} mm ≤ 1", f"s(v)≤{b.stop_max_mm:.0f} mm 인 v = {v_ok:.0f} mm/s"],
                     "" if ok else "정지 모델이 안 맞음 → 사람 확인"), model


def calib_depth(m: _Mover, plan: CalibPlan, b: SafetyBounds) -> tuple[CalibItem, dict]:
    rises, centers, ratios, sigmas = [], [], [], []
    coarse = [b.min_clear_mm + r - plan.depth_rises_mm[0] for r in plan.depth_rises_mm]
    fine: list[float] = []
    queue = list(coarse)
    qi = 0
    while qi < len(queue):
        rise = queue[qi]
        qi += 1
        p = m.home.copy()
        p[2] = m.w.table_z + rise
        m.go(p, plan.latency_speed)
        m.wait(plan.settle_s)
        rr, ss, cc = [], [], []
        for _ in range(plan.depth_frames):
            d, _, _ = m.w.wrist_depth()
            h, w = d.shape
            roi = (slice(h // 4, 3 * h // 4), slice(w // 4, 3 * w // 4))
            ratio, std, mean = E.plane_stats(d, roi)
            rr.append(ratio)
            ss.append(std)
            cc.append(mean)
            m.wait(0.05)
        rises.append(rise)
        ratios.append(float(np.mean(rr)))
        sigmas.append(float(np.nanmean(ss)) if np.isfinite(ss).any() else np.nan)
        centers.append(float(np.nanmean(cc)) if np.isfinite(cc).any() else np.nan)
        if len(rises) == len(coarse) and not fine:       # 거친 탐색 끝 → 보이기 시작하는 경계를 촘촘히
            r_arr = np.asarray(ratios)
            up = np.nonzero((r_arr[:-1] < 0.9) & (r_arr[1:] >= 0.9))[0]
            if up.size:
                lo, hi = coarse[int(up[0])], coarse[int(up[0]) + 1]
                fine.extend(float(x) for x in np.arange(lo + plan.depth_fine_mm, hi, plan.depth_fine_mm))
                queue.extend(fine)
    m.go(m.home, plan.latency_speed)
    rises, ratios, sigmas, centers = map(np.asarray, (rises, ratios, sigmas, centers))
    good = (ratios >= 0.9) & np.isfinite(centers)
    if good.sum() < 3:
        return CalibItem("깊이 카메라", {}, False, ["평면이 3 높이 미만에서 보임"], "작업대가 안 보임 → 빈 자리 확인"), {}
    l_cam = E.estimate_l_cam(centers[good], rises[good] + m.w.table_z, m.w.table_z)
    z = rises + l_cam                                            # 카메라 → 작업대 거리
    z_min = E.find_z_min(z, ratios)
    fit = E.fit_sigma(z[good], sigmas[good])
    d_c = (z_min - l_cam + plan.commit_margin_mm) if z_min is not None else None
    val = {"z_mm": z.round(1).tolist(), "valid_ratio": ratios.round(3).tolist(), "sigma_mm": np.round(sigmas, 3).tolist(),
           "l_cam_mm": l_cam, "z_min_mm": z_min, "k": fit.k, "sigma0_mm": fit.sigma0, "fit_rms_mm": fit.rms,
           "subpixel": fit.subpixel(plan.focal_px, plan.baseline_mm), "d_commit_mm": d_c}
    checks = [f"ℓ_cam {l_cam:.1f} mm ∈ {b.l_cam_range}",
              f"z_min {z_min if z_min is None else round(z_min, 1)} mm ∈ {b.z_min_range}"]
    ok = (b.l_cam_range[0] <= l_cam <= b.l_cam_range[1]) and z_min is not None and \
        (b.z_min_range[0] <= z_min <= b.z_min_range[1]) and z_min > float(z.min())
    if z_min is not None and z_min <= float(z.min()):
        checks.append("가장 낮은 높이에서도 다 보임 → z_min 은 그보다 작음 (더 낮게 못 내려가 상한값)")
    noise = DepthNoise(val["subpixel"], plan.focal_px, plan.baseline_mm, fit.sigma0)
    return CalibItem("깊이 카메라", val, ok, checks, "" if ok else "깊이 측정 범위 밖 → 사람 확인"), \
        {"noise": noise, "l_cam": l_cam, "z_min": z_min, "d_commit": d_c}


def calib_fixed_cam(m: _Mover, plan: CalibPlan, b: SafetyBounds, k_fixed: np.ndarray,
                    marker_offset=(0.0, 0.0, 0.0)) -> tuple[CalibItem, E.Extrinsic | None]:
    g = min(plan.marker_grid_mm, b.box_mm)
    pts, pix = [], []
    for rise in plan.marker_rises_mm:
        for dx in (-g, 0.0, g):
            for dy in (-g, 0.0, g):
                p = m.home + np.array([dx, dy, 0.0])
                p[2] = m.w.table_z + rise
                m.go(p, plan.latency_speed)
                m.wait(plan.settle_s)
                uv = m.w.fixed_marker_pixel()
                if uv is not None:
                    pts.append(m.w.tcp() + np.asarray(marker_offset, float))
                    pix.append(np.asarray(uv, float))
    m.go(m.home, plan.latency_speed)
    if len(pts) < 6:
        return CalibItem("고정 카메라", {"n": len(pts)}, False, ["마커가 6번 미만 보임"],
                         "고정 카메라 설치 · 시야 확인 (사람)"), None
    ex = E.solve_extrinsic(pts, pix, k_fixed)
    ok = ex.rms_px <= b.extrinsic_rms_px
    return CalibItem("고정 카메라", {"t_base_cam": ex.t_base_cam.round(3).tolist(), "rms_px": ex.rms_px, "n": ex.n}, ok,
                     [f"재투영 {ex.rms_px:.2f} px ≤ {b.extrinsic_rms_px}"],
                     "" if ok else "재투영 오차 큼 → 내부값 보정 · 마커 확인 (사람)"), ex


# ---------------------------------------------------------------- 전체
def run_all(w: CalibWorld, home, k_fixed: np.ndarray | None = None, plan: CalibPlan = CalibPlan(),
            bounds: SafetyBounds = SafetyBounds(), marker_offset=(0.0, 0.0, 0.0)) -> CalibReport:
    """미정 1 ~ 4 를 차례로 재고, 다른 모듈이 쓸 값(params)을 만든다. 음성 정지 · 안전 상자 밖이면 그때까지 결과로 끝."""
    rep = CalibReport()
    m = _Mover(w, np.asarray(home, float), bounds)
    try:
        m.check_target(m.home)
        rep.items["joint_states"] = it = calib_joint_rate(m, plan, bounds)
        stamps = E.StampStats(**it.value) if it.value else None
        rep.items["명령 지연"] = lat = calib_latency(m, plan, bounds)
        item, model = calib_stop(m, plan, bounds)
        rep.items["정지 거리"] = item
        item, depth = calib_depth(m, plan, bounds)
        rep.items["깊이 카메라"] = item
        if k_fixed is not None:
            item, ex = calib_fixed_cam(m, plan, bounds, k_fixed, marker_offset)
            rep.items["고정 카메라"] = item
            if ex is not None and item.ok:
                rep.params["fixed_t_base_cam"] = ex.t_base_cam
        else:
            rep.items["고정 카메라"] = CalibItem("고정 카메라", {}, False, ["내부값 없음"], "고정 카메라 설치 · 내부값 (사람)")
    except CalibAborted as e:
        rep.aborted = str(e)
        return rep

    p = rep.params
    if model is not None and rep.items["정지 거리"].ok:
        p["v_max"] = rep.items["정지 거리"].value["v_max_for_stop"]
        p["a_max"] = model.accel
    if lat.ok:
        tau = lat.value["p95_s"]
        p["cmd_latency_s"] = tau
        v = p.get("v_max", bounds.speed_cap)
        p["segment_mm"] = float(np.clip(4.0 * v * tau, 10.0, 30.0))   # [제안] 구간 = 지연 동안 가는 거리 × 4
    if depth and rep.items["깊이 카메라"].ok:
        p.update({"noise": depth["noise"], "l_cam": depth["l_cam"], "z_min": depth["z_min"],
                  "d_commit": depth["d_commit"]})
    if stamps is not None and rep.items["joint_states"].ok:
        v_obs = E.max_observe_speed(stamps, bounds.pose_tol_mm, p.get("a_max", 400.0))
        p["v_observe_max"] = v_obs
        p["interp_ok"] = v_obs >= p.get("v_max", bounds.speed_cap)
    return rep

"""손목 영상 → 지휘(Conductor)가 쓰는 BASE 검출 (설계 4장 observer_node, 그대로 불러 씀: robot_control 검출 · 측정).

to_pack_detections(dets, depth, intr, posx, vcfg, scfg)
  robot_control.camera_scan.Detection (마스크) → pack_core.world.track.Detection (x, y, yaw[rad], 바닥 높이 z, 이름, 점수, 크기)
  - 화면 가장자리에 걸린 물건은 뺀다 (중심 · 크기를 잘못 잼). 추적은 '안 보임'으로 다룬다
  - 점수 conf_min 아래 · 깊이 점 모자람은 뺀다 (notes 에 이유)
  posx 는 찍은 순간 자세 (PoseBuffer.at(영상 시각)).
t_base_cam(posx, tcp_to_camera) = T_base_tcp · T_tcp_cam
scene_objects · inventory: /perception/scene · /perception/inventory 에 넣을 값 (기존 perception 과 같은 모양)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

import numpy as np

from ..world.camera import Intrinsics
from ..world.track import Detection


def t_base_cam(posx, tcp_to_camera: np.ndarray) -> np.ndarray:
    from ..hw.transforms import posx_to_matrix
    return posx_to_matrix(posx) @ np.asarray(tcp_to_camera, float)


def pack_intrinsics(ci, width: int, height: int) -> Intrinsics:
    """robot_control CameraIntrinsics (fx, fy, ppx, ppy) → pack_core Intrinsics."""
    return Intrinsics(float(ci.fx), float(ci.fy), float(ci.ppx), float(ci.ppy), int(width), int(height))


def to_pack_detections(dets, depth_mm: np.ndarray, ci, posx, vcfg, scfg,
                       dims_of: Optional[Callable[[str], Optional[tuple]]] = None,
                       alias: Optional[dict] = None, excluded: Optional[list] = None) -> tuple[list[Detection], list[str]]:
    """alias: 검출 클래스 이름 → 상품 DB product_name (robot.yaml perception.product_aliases). 12-01: 모델은
    peppero_almond, DB 는 pepero_almond → 별칭 없이는 주문과 짝지어지지 않았다.
    excluded: 주면 뺀 검출의 영상 상자 (x1, y1, x2, y2) 를 넣는다 → 그 자리 트랙은 '없음' 이 아니라 판단 불가."""
    from ..hw.camera_scan import fully_visible, measure_detection
    from ..hw.vision_refine import VisionError

    out, notes = [], []
    for d in dets:
        if d.confidence < scfg.conf_min:
            notes.append(f"{d.class_name}({d.confidence:.2f}): 점수 낮음")
            if excluded is not None:
                excluded.append(tuple(float(v) for v in d.bbox))
            continue
        if not fully_visible(d, depth_mm.shape, scfg.edge_margin_px):
            notes.append(f"{d.class_name}({d.confidence:.2f}): 화면 가장자리에 걸림 → 뺌")
            if excluded is not None:
                excluded.append(tuple(float(v) for v in d.bbox))
            continue
        try:
            m = measure_detection(d, depth_mm, ci, posx, vcfg, scfg)
        except VisionError as e:
            notes.append(f"{d.class_name}: {e}")
            if excluded is not None:
                excluded.append(tuple(float(v) for v in d.bbox))
            continue
        name = (alias or {}).get(d.class_name, d.class_name)
        dims = dims_of(name) if dims_of else None
        if dims is None:
            dims = (float(m.size_mm[0]), float(m.size_mm[1]), max(1.0, float(m.top_z_mm) - vcfg.table_z_mm))
        bottom = float(m.top_z_mm) - vcfg.table_z_mm - float(dims[2])
        out.append(Detection(float(m.center_mm[0]), float(m.center_mm[1]), math.radians(m.yaw_deg),
                             max(0.0, bottom) if abs(bottom) < 8.0 else bottom, name, float(d.confidence),
                             tuple(float(v) for v in dims)))
    return out, notes


def scene_objects(dets: list[Detection], table_z: float) -> list[dict]:
    return [{"id": f"S{k:02d}", "label": f"{d.product}({d.score:.2f})", "class_name": d.product, "product_id": d.product,
             "confidence": float(d.score), "accepted": True, "reason": "",
             "center_mm": [float(d.x), float(d.y), float(table_z + d.z)],
             "size_mm": [float(v) for v in (d.dims or (0.0, 0.0, 0.0))], "yaw_deg": math.degrees(d.yaw)}
            for k, d in enumerate(dets, 1)]


def inventory(dets: list[Detection]) -> dict[str, int]:
    out: dict[str, int] = {}
    for d in dets:
        out[d.product] = out.get(d.product, 0) + 1
    return out


# ===================================================================== 프레임 시각 · 짝 · 품질 (12-01, ROS 없이 시험)
# 시계 기준: 이 패키지 안의 모든 관측 · 자세 시각은 time.monotonic() (초). 카메라 header.stamp 는 ROS 시간(벽시계)이라
#   받는 순간 (ROS now, monotonic now) 한 쌍으로 바꾼다: t_mono = stamp − ros_now + mono_now. 두 시계를 섞지 않는다.
def stamp_to_mono(stamp_s: float, ros_now_s: float, mono_now_s: float) -> float:
    return float(stamp_s) - float(ros_now_s) + float(mono_now_s)


def stamp_sec(stamp) -> float:
    """builtin_interfaces/Time → 초."""
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class FramePairer:
    """컬러 · 깊이를 찍은 시각(header.stamp)으로 짝짓는다. 최신끼리 바로 짝짓지 않는다.
    도착 순서는 정해지지 않았다 (실측: aligned 깊이가 같은 stamp 컬러보다 약 2 ms 먼저 옴).
    그래서 양쪽을 최근 keep 개씩 들고, 나중에 온 쪽이 반대편에서 시각 차가 가장 작은 것을 고른다.
    tol_s 안이면 짝 → 둘 다 버퍼에서 뺀다. 짝 없이 밀려난 것은 unpaired 로 센다."""

    def __init__(self, tol_s: float = 0.02, keep: int = 8):
        import collections
        import threading
        self.tol_s = tol_s
        self._buf = {"color": collections.deque(), "depth": collections.deque()}
        self._keep = keep
        self._lock = threading.Lock()
        self.unpaired = 0
        self.last_dt = None            # 마지막으로 본 가장 가까운 시각 차 (진단)
        # 12-04 실물: 상자 탐색 중 노드가 프레임을 하나도 못 받은 채 회복 안 됨 → 컬러 · 깊이 시각이 어긋나 짝이 끊긴
        # 경우를 스스로 고침: 짝 실패 때의 시각 차가 일정하게 몰려 있으면 그 차(offset)를 빼고 짝짓는다
        self.offset = 0.0
        self._miss = {"color": collections.deque(maxlen=15), "depth": collections.deque(maxlen=15)}   # 도착한 쪽별
        self.offset_changes = 0

    def reset(self) -> None:
        """버퍼 비움 (감시가 '원본은 오는데 짝이 없음' 을 보면 부름). 배운 offset 은 둠."""
        with self._lock:
            self._buf["color"].clear()
            self._buf["depth"].clear()
            for q in self._miss.values():
                q.clear()

    def _learn(self, me: str, d: float) -> None:
        q = self._miss[me]
        q.append(d)
        if len(q) < q.maxlen:
            return
        lo, hi = min(q), max(q)
        if hi - lo <= self.tol_s:                       # 차가 한 값 근처로 몰림 = 시계가 한 번 뛴 것 → 그만큼 보정
            self.offset = sorted(q)[len(q) // 2]
            self.offset_changes += 1
            for k in self._miss.values():
                k.clear()

    def add_color(self, stamp_s: float, msg):
        """→ (컬러, 깊이, 깊이 stamp, 컬러 - 깊이 시각 차) 또는 None."""
        return self._add("color", "depth", float(stamp_s), msg)

    def add_depth(self, stamp_s: float, msg):
        return self._add("depth", "color", float(stamp_s), msg)

    def _add(self, me: str, other: str, st: float, msg):
        with self._lock:
            ob = self._buf[other]
            if ob:
                i, (so, mo) = min(enumerate(ob), key=lambda e: abs(e[1][0] - st))
                d = (st - so) if me == "color" else (so - st)
                self.last_dt = d
                if abs(d - self.offset) <= self.tol_s:
                    for q in self._miss.values():       # 짝이 되면 양쪽 다 비움 (평소 깊이가 먼저 와 '못 짝' 이 쌓여도
                        q.clear()                       #  곧 컬러가 짝을 지으므로 잘못 배우지 않음)
                    del ob[i]
                    while ob and ob[0][0] < min(st, so):          # 짝보다 오래된 반대편은 이제 짝이 없음
                        ob.popleft()
                        self.unpaired += 1
                    return (msg, mo, so, d) if me == "color" else (mo, msg, st, d)
                self._learn(me, d)
            q = self._buf[me]
            q.append((st, msg))
            while len(q) > self._keep:
                q.popleft()
                self.unpaired += 1
            return None


@dataclass(frozen=True)
class FrameQualityConfig:
    """프레임을 어떻게 쓸지 정하는 값. 전부 코드 기본값 [미정: 실측 필요]."""
    sync_tol_s: float = 0.02          # 컬러 · 깊이 촬영 시각 차 허용 (30 fps 반 주기 ≈ 0.017)
    v_fast_mm_s: float = 120.0        # 카메라 선속도가 이보다 빠르면 '빠름' (흐림 · 시각 오차 커짐)
    w_fast_deg_s: float = 30.0        # 카메라 회전 속도가 이보다 빠르면 '빠름'
    v_still_mm_s: float = 15.0        # 집기 직전 확인: 이보다 느릴 때 찍은 프레임만 '멈춰서 본 것'
    diff_h_s: float = 0.04            # 속도 차분 간격 (자세 버퍼 앞뒤)
    max_pose_gap_s: float = 0.15      # 차분 두 자세 사이 간격이 이보다 크면 속도를 못 믿음
    min_depth_valid: float = 0.3      # 깊이가 있는 픽셀 비율이 이보다 낮으면 '나쁨'
    max_age_s: float = 0.5            # 받을 때 이미 이만큼 오래된 프레임은 '나쁨' (시계 · 드라이버 이상)


@dataclass
class Observation:
    """한 프레임의 관측 + 진단. quality: good (보통) · fast (검출만 갱신, 미검출은 증거 아님) · bad (좌표에 안 씀)."""
    t_cap: float                      # 찍은 시각 (monotonic)
    t_recv: float                     # 깊이 메시지를 받은 시각
    t_proc: float = 0.0               # 검출 · 측정을 끝낸 시각
    frame_id: int = 0
    dt_cd_s: float | None = None      # 컬러 − 깊이 촬영 시각 차
    pose_t: tuple | None = None       # 보간에 쓴 앞뒤 자세 시각
    cam_v_mm_s: float | None = None
    cam_w_deg_s: float | None = None
    depth_valid: float | None = None
    quality: str = "bad"
    reasons: list = field(default_factory=list)
    dets: list = field(default_factory=list)       # BASE Detection (추적기 입력)
    excluded_px: list = field(default_factory=list)  # 뺀 검출의 영상 상자 (x1, y1, x2, y2) → 그 안 트랙은 판단 불가
    excluded_named: list = field(default_factory=list)  # (상품 이름, 상자) — 가장자리 물체 보러 가기 후보
    depth: Any = None
    T_base_cam: Any = None
    z_add_mm: float = 0.0                 # 깊이 점 높이 보정 (vision.z_correction_mm) — 상자 찾기 깊이 프레임에 넘김
    posx: Any = None

    def diag(self) -> dict:
        r = lambda v, n=3: None if v is None else round(float(v), n)  # noqa: E731
        return {"frame": self.frame_id, "quality": self.quality, "reasons": list(self.reasons),
                "t_cap": r(self.t_cap), "age_at_recv_s": r(self.t_recv - self.t_cap),
                "proc_s": r(self.t_proc - self.t_recv) if self.t_proc else None, "dt_color_depth_s": r(self.dt_cd_s, 4),
                "pose_t": None if self.pose_t is None else [r(v) for v in self.pose_t],
                "cam_v_mm_s": r(self.cam_v_mm_s, 1), "cam_w_deg_s": r(self.cam_w_deg_s, 1),
                "depth_valid": r(self.depth_valid, 2), "n_dets": len(self.dets), "n_excluded": len(self.excluded_px)}


def camera_motion(poses, t: float, tcp_to_camera, h: float = 0.04, max_gap_s: float = 0.15):
    """찍은 시각 t 의 카메라 선속도 (mm/s) · 회전 속도 (deg/s). 카메라는 TCP 에서 떨어져 있어 손목 회전도 카메라를
    움직인다 → TCP 가 아니라 카메라 원점 위치의 차분을 쓴다 (회전 기여 포함). 앞 자세가 아직 없으면 뒤쪽 차분.
    자세 버퍼에 t 주변 자료가 없거나 간격이 max_gap_s 보다 크면 (None, None, 이유)."""
    from ..hw.transforms import posx_to_matrix
    T = np.asarray(tcp_to_camera, float)
    t_last = poses.latest_t()
    if t_last is None:
        return None, None, "자세 없음"
    t1 = min(t + h, t_last)
    t0 = t1 - 2 * h
    gap = poses.gap_at(t0, t1)
    if gap is None or gap > max_gap_s:
        return None, None, f"자세 간격 {gap if gap is None else round(gap, 3)} s"
    p0, p1 = poses.at(t0), poses.at(t1)
    if p0 is None or p1 is None:
        return None, None, "자세 보간 불가"
    A, B = posx_to_matrix(p0) @ T, posx_to_matrix(p1) @ T
    v = float(np.linalg.norm(B[:3, 3] - A[:3, 3])) / (t1 - t0)
    Rr = A[:3, :3].T @ B[:3, :3]
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (float(np.trace(Rr)) - 1.0) / 2.0))))
    return v, ang / (t1 - t0), ""


def classify(ob: Observation, cfg: FrameQualityConfig) -> Observation:
    """관측 품질: 좌표를 못 믿으면 bad, 빠르면 fast, 아니면 good. 이유는 reasons 에."""
    bad, fast = [], []
    if ob.posx is None:
        bad.append("찍은 순간 자세 없음")
    if ob.dt_cd_s is None or abs(ob.dt_cd_s) > cfg.sync_tol_s:
        bad.append(f"컬러-깊이 시각 차 {ob.dt_cd_s}")
    if ob.t_recv - ob.t_cap > cfg.max_age_s or ob.t_cap > ob.t_recv + 0.005:
        bad.append(f"촬영 시각 이상 (받을 때 나이 {ob.t_recv - ob.t_cap:.3f} s)")
    if ob.depth_valid is not None and ob.depth_valid < cfg.min_depth_valid:
        bad.append(f"깊이 부족 {ob.depth_valid:.2f}")
    if ob.cam_v_mm_s is None:
        fast.append("카메라 속도 모름")
    else:
        if ob.cam_v_mm_s > cfg.v_fast_mm_s:
            fast.append(f"빠름 {ob.cam_v_mm_s:.0f} mm/s")
        if (ob.cam_w_deg_s or 0.0) > cfg.w_fast_deg_s:
            fast.append(f"회전 {ob.cam_w_deg_s:.0f} °/s")
    ob.reasons = bad + fast
    ob.quality = "bad" if bad else ("fast" if fast else "good")
    return ob


def excluded_unknown(vis, excluded_px, intr, T_base_cam, table_z: float):
    """뺀 검출(점수 낮음 · 가장자리 · 깊이 부족 · 측정 실패) 상자 안에 투영되는 트랙은 판단 불가 (무언가 보였으니 '없음' 아님)."""
    if not excluded_px:
        return vis
    from ..world.track import Vis
    from ..world.track_view import project

    def v(tr):
        base = vis(tr)
        if base != Vis.VISIBLE:
            return base
        h = (tr.dims or (0.0, 0.0, 40.0))[2]
        u, w, z = project(intr, T_base_cam, (tr.s[0], tr.s[1], table_z + tr.z + h / 2))
        if z > 0 and any(x1 <= u <= x2 and y1 <= w <= y2 for x1, y1, x2, y2 in excluded_px):
            return Vis.UNKNOWN
        return base
    return v


def pixel_to_plane(intr, T_base_cam, u: float, v: float, z: float):
    """영상 점 (u, v) 광선이 BASE 높이 z 평면과 만나는 (x, y). 평면을 못 만나면 None."""
    T = np.asarray(T_base_cam, float)
    ray = T[:3, :3] @ np.array([(u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, 1.0])
    o = T[:3, 3]
    if abs(ray[2]) < 1e-9:
        return None
    s = (z - o[2]) / ray[2]
    if s <= 0:
        return None
    return float(o[0] + s * ray[0]), float(o[1] + s * ray[1])


def note_edge_candidates(perc, ob: Observation, intr, table_z: float, t_scene: float, plane_h: float = 30.0) -> int:
    """뺀 검출(가장자리 · 점수 낮음 · 측정 실패)의 상자 가운데를 작업대 위 plane_h 높이 평면에 투영 → 보러 갈 후보.
    위치는 대략 (상자 일부만 보임). 정확한 위치는 그쪽을 보고 다시 잰다."""
    note = getattr(perc, "note_edge", None)
    if note is None or ob.T_base_cam is None:
        return 0
    n = 0
    for name, (x1, y1, x2, y2) in ob.excluded_named:
        xy = pixel_to_plane(intr, ob.T_base_cam, (x1 + x2) / 2, (y1 + y2) / 2, table_z + plane_h)
        if xy is not None:
            note(t_scene, name, xy[0], xy[1])
            n += 1
    return n


def feed_observation(perc, ob: Observation, intr, table_z: float, t_scene: float, det_edge_px: int = 10,
                     qcfg: FrameQualityConfig | None = None, render=None) -> str:
    """관측 하나를 추적기에 넣는다. 반환: 'skipped' (좌표에 안 씀) · 'fast' · 'good'.
      bad  : 넣지 않음 (검출도 미검출도 증거 아님).
      fast : 검출은 속도만큼 큰 측정 잡음으로 갱신, 미검출은 모두 판단 불가 (존재 확률 그대로).
      good : 렌더 보임 판정. 검출 여백 띠에 닿은 트랙 · 뺀 검출 상자 안 트랙은 판단 불가."""
    from ..world.track_view import render_visibility
    q = qcfg or FrameQualityConfig()
    if ob.quality == "bad" or ob.T_base_cam is None:
        return "skipped"
    speed = ob.cam_v_mm_s if ob.cam_v_mm_s is not None else q.v_fast_mm_s     # 모르면 빠른 것으로
    if ob.quality == "fast":
        vis = render_visibility(perc.tk, intr, ob.T_base_cam, table_z, unknown=True)
    else:
        vis = render_visibility(perc.tk, intr, ob.T_base_cam, table_z, meas=ob.depth, det_edge_px=det_edge_px,
                                render=render)
        vis = excluded_unknown(vis, ob.excluded_px, intr, ob.T_base_cam, table_z)
    perc.intr, perc.last_view = intr, ob.T_base_cam              # 상자 확인 (가림 계산 · 시점)
    perc.feed(t_scene, ob.dets, vis, speed)
    add = getattr(perc, "add_depth", None)                    # 상자 찾기용 (좋은 프레임 · 깊이 있을 때만)
    if add is not None and ob.quality == "good" and ob.depth is not None:
        from ..box_locate.depth import DepthFrame
        add(DepthFrame(t_scene, speed, ob.depth, ob.T_base_cam, intr, z_add_mm=float(ob.z_add_mm or 0.0)))
    note_edge_candidates(perc, ob, intr, table_z, t_scene)
    return ob.quality

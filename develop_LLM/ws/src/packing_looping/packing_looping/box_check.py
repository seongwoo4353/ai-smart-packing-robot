"""상자 확인 (docs/2026-12-02-상자확인-설계.md): 상자 안 물건이 '믿는 자리' 그대로인가. 순수 함수 (ROS · 로봇 없음).

믿는 자리 = 놓을 때 표시한 IN_BOX 트랙 자세 (밀림을 잡으면 측정값으로 고쳐 둠 → 재계획이 그 자리로 잠금).
측정 = 상자 구역 안 검출 (추적기에는 넣지 않고 따로 모은 BoxFrame). 정지 프레임 여러 장의 중앙값.

차이 = '가상 상자' 비교: 계획 자리에 물건 크기로 그린 바닥 사각형과, 잰 자리 · yaw 로 그린 사각형의
네 꼭짓점이 가장 많이 벌어진 거리(corner_mm). 긴 물건이 조금만 돌아도 끝이 크게 움직이는 것을 잡는다.
판정 (물건마다 → 전체):
  ok      꼭짓점 ≤ ok_corner · yaw ≤ ok_yaw · 높이 ≤ ok_dz
  shift   ok 를 넘지만 꼭짓점 ≤ shift_corner · yaw ≤ shift_yaw · 높이 ≤ shift_dz (들리지 않음) → 실제 자리로 재계획
  bad     그 밖 (크게 다름) → 다시 집어 계획 자리에 놓기 (사용자 12-02: 밀기 대신)
  unseen  보여야 하는데 짝 검출이 없음 → 다시 보기 · 사람
  unknown 가려짐 · 화면 밖 → 판정에서 뺌 ('밀림' 아님)
전체 = bad > unseen > shift > ok (unknown 은 빼고). 수치는 전부 튜닝 값.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class BoxCheckConfig:
    ok_corner_mm: float = 20.0       # 가상 상자 꼭짓점 최대 차이
    ok_yaw_deg: float = 10.0
    ok_dz_mm: float = 15.0
    shift_corner_mm: float = 40.0
    shift_yaw_deg: float = 20.0
    shift_dz_mm: float = 20.0
    match_mm: float = 80.0           # 믿는 자리에서 이 안의 같은 상품 검출만 짝
    min_frames: int = 2              # 판정에 쓸 정지 프레임 수
    settle_s: float = 0.4            # 멈춘 뒤 흔들림 · 영상 지연이 가라앉는 시간
    timeout_s: float = 4.0           # 이 안에 프레임이 모자라면 '새 프레임 없음'
    max_looks: int = 2               # 안 보임이면 시점을 바꿔 다시 보는 최대 횟수 (첫 시점 포함)
    occl_margin_px: float = 20.0     # 가림 판정 여유
    neighbor_mm: float = 80.0        # 놓을 자리 옆 물건 (내려놓기 직전 확인)
    v_still: float = 15.0            # 정지 프레임: 카메라 속도 ≤ 이 값 mm/s
    box_margin_mm: float = 20.0      # 상자 구역 여유 (벽 · 측정 오차)


@dataclass(frozen=True)
class Expect:
    """믿는 자리. z = 바닥 높이 (작업대 기준, 검출 z 와 같은 기준). yaw rad."""
    tid: str
    product: str
    x: float
    y: float
    yaw: float
    z: float
    dims: tuple = (60.0, 50.0, 40.0)


@dataclass(frozen=True)
class BoxFrame:
    t: float
    speed: float
    dets: tuple                      # world.track.Detection (상자 구역 안)
    T_base_cam: object = None        # 4×4 (가림 계산용), 없으면 None


@dataclass
class BoxVerdict:
    status: str                      # ok · shift · bad · unseen
    why: str
    items: dict = field(default_factory=dict)   # tid → {status, corner, dxy, dyaw, dz, plan_box, meas_box, meas}
    meas: dict = field(default_factory=dict)    # tid → (x, y, yaw, z) (측정된 것만)


def yaw_period(dims) -> float:
    """바닥이 거의 정사각이면 π/2, 아니면 π (상자형 180° 대칭) — world.track.yaw_period_of 와 같은 생각."""
    if dims and len(dims) >= 2 and max(dims[0], dims[1]) > 0:
        a, b = sorted((float(dims[0]), float(dims[1])))
        if a / b > 0.9:
            return math.pi / 2
    return math.pi


def wrap(a: float, period: float) -> float:
    """(−period/2, period/2] 로 접기."""
    return (a + period / 2) % period - period / 2


def _median_yaw(yaws, period: float) -> float:
    ref = yaws[0]
    return ref + float(np.median([wrap(y - ref, period) for y in yaws]))


def virtual_box(x: float, y: float, yaw: float, dims) -> list:
    """바닥 사각형 네 꼭짓점 (x, y) — 가상 상자."""
    return [(px, py) for px, py, _ in _box_corners(x, y, yaw, dims, 0.0, 0.0)[:4]]


def box_diff(e: "Expect", m) -> dict:
    """계획 가상 상자와 잰 가상 상자의 차이. yaw 는 대칭 주기로 계획 쪽에 가장 가깝게 접은 뒤 꼭짓점을 짝지음."""
    per = yaw_period(e.dims)
    dyaw = wrap(m[2] - e.yaw, per)
    a = virtual_box(e.x, e.y, e.yaw, e.dims)
    b = virtual_box(m[0], m[1], e.yaw + dyaw, e.dims)
    corner = max(math.hypot(p[0] - q[0], p[1] - q[1]) for p, q in zip(a, b))
    return {"corner": round(corner, 1), "dxy": round(math.hypot(m[0] - e.x, m[1] - e.y), 1),
            "dyaw": round(abs(math.degrees(dyaw)), 1), "dz": round(abs(m[3] - e.z), 1),
            "plan_box": [(round(x, 1), round(y, 1)) for x, y in a],
            "meas_box": [(round(x, 1), round(y, 1)) for x, y in b]}


def measure(expects: list[Expect], frames: list[BoxFrame], cfg: BoxCheckConfig) -> dict:
    """프레임마다 같은 상품 검출을 믿는 자리와 짝 (가까운 쌍부터, 한 검출은 한 물건만) → 중앙값.
    반환 tid → (x, y, yaw, z) | None (어느 프레임에서도 짝이 없음)."""
    got: dict[str, list] = {e.tid: [] for e in expects}
    for f in frames:
        pairs = []
        for i, e in enumerate(expects):
            for j, d in enumerate(f.dets):
                if (d.product or "") != e.product:
                    continue
                dist = math.hypot(d.x - e.x, d.y - e.y)
                if dist <= cfg.match_mm:
                    pairs.append((dist, i, j))
        used_e, used_d = set(), set()
        for _, i, j in sorted(pairs):
            if i in used_e or j in used_d:
                continue
            used_e.add(i)
            used_d.add(j)
            got[expects[i].tid].append(f.dets[j])
    out = {}
    for e in expects:
        ds = got[e.tid]
        if not ds:
            out[e.tid] = None
            continue
        per = yaw_period(e.dims)
        out[e.tid] = (float(np.median([d.x for d in ds])), float(np.median([d.y for d in ds])),
                      _median_yaw([d.yaw for d in ds], per), float(np.median([d.z for d in ds])))
    return out


def judge(expects: list[Expect], meas: dict, unknown: set, cfg: BoxCheckConfig) -> BoxVerdict:
    items, worst, notes = {}, "ok", []
    rank = {"ok": 0, "shift": 1, "unseen": 2, "bad": 3}
    m_ok = {}
    for e in expects:
        if e.tid in unknown:
            items[e.tid] = {"status": "unknown"}
            continue
        m = meas.get(e.tid)
        if m is None:
            st, info = "unseen", {}
            notes.append(f"{e.product} 안 보임")
        else:
            info = {**box_diff(e, m), "meas": m}
            corner, dyaw, dz = info["corner"], info["dyaw"], info["dz"]
            m_ok[e.tid] = m
            if corner <= cfg.ok_corner_mm and dyaw <= cfg.ok_yaw_deg and dz <= cfg.ok_dz_mm:
                st = "ok"
            elif corner <= cfg.shift_corner_mm and dyaw <= cfg.shift_yaw_deg and dz <= cfg.shift_dz_mm:
                st = "shift"
                notes.append(f"{e.product} 밀림 꼭짓점 {corner:.0f} mm · {dyaw:.0f}°")
            else:
                st = "bad"
                notes.append(f"{e.product} 크게 다름 꼭짓점 {corner:.0f} mm · {dyaw:.0f}° · 높이 {dz:.0f} mm")
        items[e.tid] = {"status": st, **info}
        if rank[st] > rank[worst]:
            worst = st
    n_unk = sum(1 for v in items.values() if v["status"] == "unknown")
    tail = f" (가려짐 {n_unk}개 뺌)" if n_unk else ""
    why = ("상자 안 그대로" if worst == "ok" else ", ".join(notes)) + tail
    return BoxVerdict(worst, why, items, m_ok)


# ------------------------------------------------------------------ 가림 (내려놓기 직전 확인)
def project(intr, T_base_cam, p) -> tuple[float, float, float]:
    """BASE 점 → (u, v, 깊이). world.track_view.project 와 같음 (의존 줄이려고 여기 둠)."""
    T = np.linalg.inv(np.asarray(T_base_cam, float))
    pc = T[:3, :3] @ np.asarray(p, float) + T[:3, 3]
    if pc[2] <= 0:
        return -1.0, -1.0, float(pc[2])
    return intr.fx * pc[0] / pc[2] + intr.cx, intr.fy * pc[1] / pc[2] + intr.cy, float(pc[2])


def _box_corners(x, y, yaw, dims, z0, z1):
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = dims[0] / 2, dims[1] / 2
    pts = []
    for z in (z0, z1):
        for a, b in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy)):
            pts.append((x + a * c - b * s, y + a * s + b * c, z))
    return pts


def held_corners(tip_xyz, yaw: float, dims, grip_depth: float) -> list:
    """든 물건 상자 꼭짓점 (BASE). 윗면 = 손끝 + grip_depth, 바닥 = 윗면 − 높이."""
    top = float(tip_xyz[2]) + float(grip_depth)
    return _box_corners(float(tip_xyz[0]), float(tip_xyz[1]), yaw, dims, top - float(dims[2]), top)


def _rect(intr, T, pts):
    uv = [project(intr, T, p) for p in pts]
    if any(d <= 0 for _, _, d in uv):
        return None
    us, vs = [u for u, _, _ in uv], [v for _, v, _ in uv]
    return min(us), min(vs), max(us), max(vs)


def occluded(intr, T_base_cam, e: Expect, table_z: float, held: list | None, margin: float) -> bool:
    """그 물건 윗면이 화면 밖(일부라도)이거나, 든 물건 투영 사각형과 (여유 안으로) 겹치면 True = 판정 못 함."""
    top = table_z + e.z + e.dims[2]
    r = _rect(intr, T_base_cam, _box_corners(e.x, e.y, e.yaw, e.dims, top, top)[:4])
    if r is None or r[0] < 0 or r[1] < 0 or r[2] > intr.width or r[3] > intr.height:
        return True
    if not held:
        return False
    h = _rect(intr, T_base_cam, held)
    if h is None:
        return False
    return not (r[2] < h[0] - margin or h[2] + margin < r[0] or r[3] < h[1] - margin or h[3] + margin < r[1])


def view_xy(T_base_cam, plane_z: float):
    """광축이 높이 plane_z 면과 만나는 점 (x, y). 위를 보면 None."""
    T = np.asarray(T_base_cam, float)
    o, d = T[:3, 3], T[:3, 2]
    if d[2] >= -1e-6:
        return None
    s = (plane_z - o[2]) / d[2]
    return float(o[0] + s * d[0]), float(o[1] + s * d[1])

"""상자 찾기 — 깊이 점에서 상자 안쪽 테두리 (docs/2026-12-03-상자찾기-설계.md C). 순수 함수 (ROS · 로봇 없음).

1. 점을 예상 상자 좌표로 바꿔 cell_mm 격자에 칸마다 최대 높이 (점 없는 칸 = 낮음).
2. 변마다 벽에 수직인 훑기 선: 상자 안쪽(scan_in_mm + max_follow_mm)에서 바깥으로, 처음으로
   높이 ≥ wall_top − wall_tol 인 칸 = 벽 안쪽 면. '이상' 이라 날개가 서 있어도, 바깥이 낮은 바닥 · 깊이 없음이어도 같다.
   넣은 물건 바닥 사각형(+ item_margin_mm)을 지나는 선은 뺀다 (물건 윗면이 벽 높이면 벽으로 잘못 봄).
3. 변마다 RANSAC 직선 → 각도 · 위치. 맞닿은 두 변 이상이면 자세, 마주 보는 변이 있으면 크기.
4. 검사: 직각 · 크기 · 변별 벽 높이 차 (기울어짐).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .frame import BoxPose, delta, to_base, wrap_pi


@dataclass(frozen=True)
class BoxLocateConfig:
    enabled: bool = False            # 상자 찾기 전체 (실물 노드가 켬, 시뮬은 끔)
    on_order_start: bool = True      # 주문 처음 빈 상자 확인
    follow_mm: float = 10.0          # 이보다 작은 차이는 무시 (사용자 12-03)
    follow_deg: float = 4.0
    max_follow_mm: float = 60.0      # 이보다 크게 밀리면 사람
    max_follow_deg: float = 10.0
    min_depth_mm: float = 250.0      # 카메라에서 이보다 가까운 깊이는 버림 (12-03 원자료: 그리퍼 손가락이 늘 150 ~ 200 mm)
    size_tol_mm: float = 10.0
    perp_tol_deg: float = 6.0        # 12-03: B002 실물이 2 ~ 3° 비뚤어짐 (손끝 실측 · 원자료 일관) + 짧은 벽 측정 흔들림 ±1.5°
    tilt_tol_mm: float = 20.0
    wall_tol_mm: float = 15.0
    scan_in_mm: float = 40.0
    item_margin_mm: float = 20.0
    min_inliers: int = 15
    rigid_tol_mm: float = 10.0
    cell_mm: float = 2.0
    lines_per_side: int = 48         # 꼭짓점 두 시점이면 한 변의 절반쯤만 보임 → 절반이 min_inliers 를 넘게
    ransac_iters: int = 200
    ransac_tol_mm: float = 3.0
    min_frames: int = 2
    settle_s: float = 0.4
    timeout_s: float = 4.0
    max_looks: int = 2
    sweep: bool = False              # 12-03: 관찰 높이 그대로 상자 둘레를 훑음 (꼭짓점 · 변 가운데), 꺼지면 대각선 두 꼭짓점
    sweep_step_mm: float = 150.0     # 훑는 시점 사이 최대 간격 (상자 좌표)
    max_slide_mm: float = 100.0      # 갈 수 없는 시점을 같은 높이로 로봇 쪽으로 당기는 상한
    sweep_wrist_deg: tuple = (0.0,)  # 시점마다 J6 를 이 각도들(관찰 손목 기준 더함)로 돌려 보고 여유 안이면 그대로, 다 안 되면 당김
    dump_dir: str = ""               # 있으면 찾기 한 번마다 원자료 npz 저장 (깊이 · 카메라 자세 · 점 · 결과, 12-03 원인 찾기)
    db_collection: str = "LoopingBoxEvent"


def sweep_points(inner: tuple[float, float], margin: float, step: float) -> list[tuple[float, float]]:
    """상자 둘레를 따라 도는 카메라 시점 (상자 좌표). 벽에서 margin 안쪽 사각형의 둘레, 변마다 step 이하 간격.
    가까운 꼭짓점 (margin, margin) 부터 x 변 → 먼 y 변 → 돌아오는 순서. 작은 상자는 점이 겹치면 하나로."""
    import math as _m
    L, W = float(inner[0]), float(inner[1])
    x0, x1 = margin, max(margin, L - margin)
    y0, y1 = margin, max(margin, W - margin)

    def ticks(a, b):
        n = max(1, _m.ceil((b - a) / step - 1e-9)) if b > a else 0
        return [a + (b - a) * k / n for k in range(n + 1)] if n else [a]
    xs, ys = ticks(x0, x1), ticks(y0, y1)
    loop = ([(x, y0) for x in xs] + [(x1, y) for y in ys[1:]] + [(x, y1) for x in reversed(xs[:-1])]
            + [(x0, y) for y in reversed(ys[1:-1])])
    out: list[tuple[float, float]] = []
    for p in loop:
        p = (round(p[0], 3), round(p[1], 3))
        if p not in out:
            out.append(p)
    return out


def cloud_summary(points, thr: float) -> str:
    """상자 찾기 진단 한 줄: 모은 점 수 · 높이 분포 · 벽 기준 이상 점 수 (못 찾았을 때 로그로 원인 보기, 12-03)."""
    pts = np.asarray(points, float).reshape(-1, 3)
    z = pts[np.isfinite(pts[:, 2]), 2]
    if len(z) == 0:
        return f"점 0 (벽 기준 {thr:.0f})"
    p50, p99 = np.percentile(z, [50, 99])
    return (f"점 {len(z)} · 높이 중앙 {p50:.0f} · 99% {p99:.0f} · 최대 {z.max():.0f} mm · "
            f"벽 기준 {thr:.0f} 기준 이상 {int((z >= thr).sum())}")


@dataclass
class Found:
    pose: BoxPose | None
    size: tuple[float, float] | None
    sides: dict = field(default_factory=dict)     # x0 · x1 · y0 · y1 → inlier 수
    wall_z: dict = field(default_factory=dict)    # 변 → 벽 윗면 높이 중앙값
    status: str = "not_found"                     # ok · not_found · tilted
    why: str = ""


SIDES = ("x0", "x1", "y0", "y1")


def _grid(pts_b: np.ndarray, lo: tuple[float, float], shape: tuple[int, int], cell: float) -> np.ndarray:
    g = np.full(shape[0] * shape[1], -np.inf)
    ix = np.floor((pts_b[:, 0] - lo[0]) / cell).astype(int)
    iy = np.floor((pts_b[:, 1] - lo[1]) / cell).astype(int)
    ok = (ix >= 0) & (ix < shape[0]) & (iy >= 0) & (iy < shape[1]) & np.isfinite(pts_b[:, 2])
    np.maximum.at(g, ix[ok] * shape[1] + iy[ok], pts_b[ok, 2])
    return g.reshape(shape)


def _skips(b, along_x: bool, rects) -> list[tuple[float, float]]:
    """훑기 선 (along_x: x 방향, 좌표 b = y) 위에서 물건 사각형이 차지하는 구간들 (선 방향 좌표)."""
    out = []
    for x0, x1, y0, y1 in rects:
        if along_x and y0 <= b <= y1:
            out.append((x0, x1))
        elif not along_x and x0 <= b <= x1:
            out.append((y0, y1))
    return out


def _scan(grid, lo, cell, inner, side, thr, cfg, rects) -> list[tuple[float, float, float]]:
    """한 변의 벽 안쪽 점들 (예상 상자 좌표 x, y, z)."""
    L, W = inner
    reach = cfg.max_follow_mm + 20.0
    start_in = cfg.scan_in_mm + cfg.max_follow_mm
    along_x = side in ("x0", "x1")
    span = W if along_x else L
    if side == "x0":
        a0, a1 = start_in, -reach
    elif side == "x1":
        a0, a1 = L - start_in, L + reach
    elif side == "y0":
        a0, a1 = start_in, -reach
    else:
        a0, a1 = W - start_in, W + reach
    out = []
    n = cfg.lines_per_side
    for k in range(n):
        b = span * (0.15 + 0.7 * k / max(n - 1, 1))
        # 12-03 실물: 선이 물건을 지나면 통째로 버렸더니, 상자 폭을 가로지른 오레오 하나에 한 변의 선이 전부 버려짐.
        # 지금: 이 선 위의 물건 구간만 건너뜀 (그 칸은 '본 적 없음' — 벽으로도, 시작 칸으로도 안 씀)
        skip = _skips(b, along_x, rects)
        steps = int(abs(a1 - a0) / cell)
        sgn = 1.0 if a1 > a0 else -1.0
        first = True
        for i in range(steps + 1):
            a = a0 + sgn * i * cell
            if any(s0 <= a <= s1 for s0, s1 in skip):
                continue
            x, y = (a, b) if along_x else (b, a)
            ix, iy = int((x - lo[0]) // cell), int((y - lo[1]) // cell)
            if not (0 <= ix < grid.shape[0] and 0 <= iy < grid.shape[1]):
                break
            z = grid[ix, iy]
            if z >= thr:
                if not first:                       # 시작 칸이 이미 벽 높이 = 상자 안에서 시작 못 함 → 버림
                    i_ax = ix if along_x else iy        # 벽면 = 벽 칸의 안쪽 경계 (훑기 방향 반대쪽 끝)
                    edge = lo[0 if along_x else 1] + (i_ax + (1 if sgn < 0 else 0)) * cell
                    x, y = (edge, b) if along_x else (b, edge)
                    out.append((x, y, float(z)))
                break
            first = False
    return out


def _ransac_line(pts: np.ndarray, cfg: BoxLocateConfig, rng) -> np.ndarray | None:
    """직선 inlier 점들 (N, 2). 모자라면 None."""
    if len(pts) < cfg.min_inliers:
        return None
    best = None
    for _ in range(cfg.ransac_iters):
        i, j = rng.choice(len(pts), 2, replace=False)
        d = pts[j] - pts[i]
        nrm = math.hypot(d[0], d[1])
        if nrm < 1e-6:
            continue
        n = np.array([-d[1], d[0]]) / nrm
        inl = np.abs((pts - pts[i]) @ n) <= cfg.ransac_tol_mm
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < cfg.min_inliers:
        return None
    return pts[best]


def _line_angle(d, along_y: bool) -> float:
    """직선 방향 벡터 d → 상자 회전각 (−π/2, π/2]. d 와 −d 는 같은 직선이라 같은 값 (12-03 실물: 부호에 따라 ±180° 남던 것).
    along_y: x 변 (상자 y 축 방향) → 회전각 = 방향각 − 90°."""
    ang = math.atan2(float(d[1]), float(d[0]))
    if along_y:
        ang -= math.pi / 2
    ang = wrap_pi(ang)
    if ang > math.pi / 2:
        ang -= math.pi
    elif ang <= -math.pi / 2:
        ang += math.pi
    return ang


def _dir_angle(p: np.ndarray, along_y: bool) -> float:
    """inlier 점의 주 방향 → 상자 회전각."""
    c = p - p.mean(axis=0)
    _, _, vt = np.linalg.svd(c, full_matrices=False)
    return _line_angle(vt[0], along_y)


def locate(points: np.ndarray, expect: BoxPose, inner: tuple[float, float], wall_top_z: float,
           items_box: list, cfg: BoxLocateConfig) -> Found:
    """points (N, 3) BASE mm → 상자 자세. items_box: 넣은 물건 바닥 사각형 (상자 좌표 x0, x1, y0, y1)."""
    L, W = float(inner[0]), float(inner[1])
    pts = np.asarray(points, float).reshape(-1, 3)
    if len(pts) == 0:
        return Found(None, None, status="not_found", why="깊이 점 없음")
    c, s = math.cos(expect.yaw), math.sin(expect.yaw)
    dx, dy = pts[:, 0] - expect.x, pts[:, 1] - expect.y
    pb = np.column_stack([c * dx + s * dy, -s * dx + c * dy, pts[:, 2]])
    reach = cfg.max_follow_mm + 40.0
    cell = cfg.cell_mm
    lo = (-reach, -reach)
    shape = (int((L + 2 * reach) / cell) + 1, int((W + 2 * reach) / cell) + 1)
    grid = _grid(pb, lo, shape, cell)
    thr = wall_top_z - cfg.wall_tol_mm
    m = cfg.item_margin_mm
    rects = [(x0 - m, x1 + m, y0 - m, y1 + m) for x0, x1, y0, y1 in items_box]
    rng = np.random.default_rng(0)
    lines, sides, wall_z = {}, {}, {}
    for side in SIDES:
        raw = np.array(_scan(grid, lo, cell, (L, W), side, thr, cfg, rects)).reshape(-1, 3)
        inl = _ransac_line(raw[:, :2], cfg, rng) if len(raw) else None
        sides[side] = 0 if inl is None else len(inl)
        if inl is not None:
            lines[side] = inl
            keep = np.isin(raw[:, 0], inl[:, 0]) & np.isin(raw[:, 1], inl[:, 1])
            wall_z[side] = float(np.median(raw[keep, 2]))
    xs = [k for k in ("x0", "x1") if k in lines]
    ys = [k for k in ("y0", "y1") if k in lines]
    if not xs or not ys:
        return Found(None, None, sides, wall_z, "not_found",
                     f"맞닿은 두 변을 못 찾음 (잡힌 변: {', '.join(lines) or '없음'})")
    ax = float(np.mean([_dir_angle(lines[k], True) for k in xs]))
    ay = float(np.mean([_dir_angle(lines[k], False) for k in ys]))
    if abs(math.degrees(wrap_pi(ax - ay))) > cfg.perp_tol_deg:
        return Found(None, None, sides, wall_z, "not_found",
                     f"두 변이 직각이 아님 ({math.degrees(wrap_pi(ax - ay)):.1f}°)")
    # 상자 각도 = 긴 벽 각도 (12-03: 골판지 상자가 비뚤면 짧은 벽만 2 ~ 3° 더 돎 — 반반 섞으면 그 절반만큼 틀어짐.
    # 긴 벽이 점도 길고 덜 흔들리며, 적재 계획도 긴 변 기준). L ≥ W 면 긴 벽 = y0 · y1 (상자 x 방향으로 뻗음)
    th = ay if L >= W else ax
    u = np.array([math.cos(th), math.sin(th)])
    v = np.array([-math.sin(th), math.cos(th)])
    off = {k: float(np.median(lines[k] @ (u if k[0] == "x" else v))) for k in lines}
    a0 = off["x0"] if "x0" in off else off["x1"] - L
    b0 = off["y0"] if "y0" in off else off["y1"] - W
    Lm = off["x1"] - off["x0"] if "x1" in off and "x0" in off else L
    Wm = off["y1"] - off["y0"] if "y1" in off and "y0" in off else W
    A = a0 * u + b0 * v
    ox, oy = to_base(expect, float(A[0]), float(A[1]))
    pose = BoxPose(ox, oy, wrap_pi(expect.yaw + th))
    size = (round(Lm, 1), round(Wm, 1))
    if abs(Lm - L) > cfg.size_tol_mm or abs(Wm - W) > cfg.size_tol_mm:
        return Found(pose, size, sides, wall_z, "not_found", f"크기 다름 {Lm:.0f} × {Wm:.0f} (예상 {L:.0f} × {W:.0f})")
    if wall_z and max(wall_z.values()) - min(wall_z.values()) > cfg.tilt_tol_mm:
        return Found(pose, size, sides, wall_z, "tilted",
                     f"벽 높이가 변마다 다름 {min(wall_z.values()):.0f} ~ {max(wall_z.values()):.0f} mm (기울어짐)")
    return Found(pose, size, sides, wall_z, "ok", f"상자 찾음 ({len(lines)}변)")


def identify(size, boxes, tol: float) -> str | None:
    """잰 안쪽 크기 → mongo_seed.json boxes 의 box_id (순서 무관, ± tol)."""
    if not size:
        return None
    a, b = sorted((float(size[0]), float(size[1])), reverse=True)
    for bx in boxes:
        p, q = sorted((float(bx["length"]), float(bx["width"])), reverse=True)
        if abs(a - p) <= tol and abs(b - q) <= tol:
            return str(bx["box_id"])
    return None


def decide(prev: BoxPose, found: Found, cfg: BoxLocateConfig, size_ok: bool = True):
    """직전 자세와 잰 자세 → (결정, delta). 결정: same · follow · too_far · not_found · tilted.
    delta = (dx, dy, 거리 mm, |dyaw| deg), 못 찾으면 (0, 0, 0, 0)."""
    if found.status == "tilted":
        return "tilted", delta(prev, found.pose) if found.pose is not None else (0.0, 0.0, 0.0, 0.0)
    if found.status != "ok" or found.pose is None or not size_ok:
        return "not_found", (0.0, 0.0, 0.0, 0.0)
    d = delta(prev, found.pose)
    if d[2] <= cfg.follow_mm and d[3] <= cfg.follow_deg:
        return "same", d
    if d[2] <= cfg.max_follow_mm and d[3] <= cfg.max_follow_deg:
        return "follow", d
    return "too_far", d


def reach_check(pose: BoxPose, slots_box, safety: dict) -> str | None:
    """상자 좌표 놓을 자리들 → BASE 로 바꿔 robot.yaml safety 범위 밖인 첫 자리 설명. 다 안이면 None."""
    x0, x1 = safety.get("x_mm", (-math.inf, math.inf))
    y0, y1 = safety.get("y_mm", (-math.inf, math.inf))
    rmin, rmax = float(safety.get("reach_min_mm", 0.0)), float(safety.get("reach_max_mm", math.inf))
    for xb, yb in slots_box:
        x, y = to_base(pose, float(xb), float(yb))
        r = math.hypot(x, y)
        if not (x0 <= x <= x1 and y0 <= y <= y1 and rmin <= r <= rmax):
            return f"놓을 자리 ({x:.0f}, {y:.0f}) 가 안전 범위 밖 (x {x0:.0f}~{x1:.0f}, y {y0:.0f}~{y1:.0f}, 거리 {r:.0f})"
    return None


def footprints_box(expects, pose: BoxPose) -> list:
    """넣은 물건(box_check.Expect, BASE) 바닥 사각형 → 상자 좌표 감싸는 사각형 (x0, x1, y0, y1)."""
    from .frame import to_box
    out = []
    for e in expects:
        hx, hy = e.dims[0] / 2, e.dims[1] / 2
        c, s = math.cos(e.yaw), math.sin(e.yaw)
        pts = [to_box(pose, e.x + a * c - b * s, e.y + a * s + b * c) for a, b in ((hx, hy), (hx, -hy), (-hx, hy), (-hx, -hy))]
        out.append((min(p[0] for p in pts), max(p[0] for p in pts), min(p[1] for p in pts), max(p[1] for p in pts)))
    return out


def config_from(raw: dict | None, world: str, switch: bool, warn=print) -> BoxLocateConfig:
    """robot.yaml `box_locate:` → 설정. 켜짐 = 실물 · 노드 파라미터 box_locate · yaml enabled (없으면 참) 모두 참.
    모르는 키는 경고하고 무시 (pick_check 와 같은 방식)."""
    from dataclasses import fields
    raw = dict(raw or {})
    known = {f.name for f in fields(BoxLocateConfig)}
    if set(raw) - known:
        warn(f"robot.yaml box_locate 모르는 키 무시: {sorted(set(raw) - known)}")
    on = world == "real" and bool(switch) and bool(raw.pop("enabled", True))
    return BoxLocateConfig(**{k: v for k, v in raw.items() if k in known}, enabled=on)

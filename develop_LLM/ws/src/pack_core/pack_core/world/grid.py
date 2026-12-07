"""수령 공간 격자 · 임시 자리 찾기 (설계 1장 ③ 세계 모델 · ④ 계획, 케이스 5 NO_STASH_SPACE).

칸마다 점유 log-odds. 깊이 영상을 BASE 로 되돌려서 그 칸의 높이를 본다:
  높이 > h_occ   → 있음 쪽 (l += l_occ)
  높이 ≤ h_free  → 비어 있음 쪽 (l += l_free)
본 적 없는 칸 = 모름 (l = 0, seen = False). 모름은 절대 비어 있다고 보지 않는다.
임시 자리: '비어 있음' 칸만 후보. 있음 ∪ 모름 을 물건 반대각선/2 + 여유 만큼 부풀려 뺀 뒤
  J(p) = w_d ‖p − 로봇 쪽 기준점‖ + w_o / (가장 가까운 있음까지 거리 + 1) + w_r [p 가 피할 자리 근처]
최소인 칸. 상자 공간은 격자 범위에 넣지 않는다 (상자에 두지 않음).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

from .camera import Intrinsics


@dataclass(frozen=True)
class GridConfig:
    cell_mm: float = 10.0
    h_occ_mm: float = 8.0
    h_free_mm: float = 4.0
    l_occ: float = 0.9
    l_free: float = -0.5
    l_clip: float = 5.0
    p_free: float = 0.3                 # 이보다 낮아야 '비어 있음'
    margin_mm: float = 15.0             # 물건과 이웃 사이 여유
    w_dist: float = 1.0
    w_obst: float = 200.0
    w_avoid: float = 1000.0
    avoid_mm: float = 80.0


@dataclass(frozen=True)
class Spot:
    x: float
    y: float
    cost: float


class PickupGrid:
    def __init__(self, x_min: float, x_max: float, y_min: float, y_max: float, table_z: float,
                 cfg: GridConfig | None = None):
        self.cfg = cfg or GridConfig()
        self.x0, self.y0 = x_min, y_min
        self.table_z = table_z
        c = self.cfg.cell_mm
        self.nx = int(math.ceil((x_max - x_min) / c))
        self.ny = int(math.ceil((y_max - y_min) / c))
        self.l = np.zeros((self.ny, self.nx))
        self.seen = np.zeros((self.ny, self.nx), bool)

    # ---------------------------------------------------------------- 좌표
    def cell(self, x, y):
        c = self.cfg.cell_mm
        return ((np.asarray(y) - self.y0) / c).astype(int), ((np.asarray(x) - self.x0) / c).astype(int)

    def center(self, iy, ix) -> tuple[float, float]:
        c = self.cfg.cell_mm
        return self.x0 + (ix + 0.5) * c, self.y0 + (iy + 0.5) * c

    # ---------------------------------------------------------------- 갱신
    def integrate(self, depth: np.ndarray, intr: Intrinsics, t_base_cam: np.ndarray, stride: int = 2,
                  mask: np.ndarray | None = None) -> int:
        """깊이 영상 1장을 넣음. 반환 = 갱신된 칸 수."""
        vs, us = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
        vs, us = vs.ravel(), us.ravel()
        d = depth[vs, us]
        ok = d > 0
        if mask is not None:
            ok &= ~mask[vs, us]
        vs, us, d = vs[ok], us[ok], d[ok]
        rays = np.stack([(us - intr.cx) / intr.fx, (vs - intr.cy) / intr.fy, np.ones_like(d)], 1) * d[:, None]
        p = rays @ t_base_cam[:3, :3].T + t_base_cam[:3, 3]
        iy, ix = self.cell(p[:, 0], p[:, 1])
        inside = (iy >= 0) & (iy < self.ny) & (ix >= 0) & (ix < self.nx)
        iy, ix, h = iy[inside], ix[inside], p[inside, 2] - self.table_z
        hmax = np.full((self.ny, self.nx), -np.inf)
        np.maximum.at(hmax, (iy, ix), h)
        hit = np.isfinite(hmax)
        c = self.cfg
        self.l[hit & (hmax > c.h_occ_mm)] += c.l_occ
        self.l[hit & (hmax <= c.h_free_mm)] += c.l_free
        np.clip(self.l, -c.l_clip, c.l_clip, out=self.l)
        self.seen |= hit
        return int(hit.sum())

    def mark_object(self, x: float, y: float, dims, yaw: float = 0.0) -> None:
        """방금 놓은 물건(임시) 을 바로 '있음' 으로 (다음 관측 전에도 겹쳐 두지 않게)."""
        hl, hw = dims[0] / 2, dims[1] / 2
        c, s = math.cos(yaw), math.sin(yaw)
        ys, xs = np.mgrid[0:self.ny, 0:self.nx]
        cx, cy = self.center(ys, xs)
        lx = (cx - x) * c + (cy - y) * s
        ly = -(cx - x) * s + (cy - y) * c
        m = (np.abs(lx) <= hl) & (np.abs(ly) <= hw)
        self.l[m] = self.cfg.l_clip
        self.seen[m] = True

    # ---------------------------------------------------------------- 판정
    @property
    def p(self) -> np.ndarray:
        return 1.0 / (1.0 + np.exp(-self.l))

    def states(self) -> np.ndarray:
        """0 = 모름, 1 = 비어 있음, 2 = 있음, 3 = 애매(본 적은 있음)."""
        s = np.full((self.ny, self.nx), 3, np.int8)
        s[~self.seen] = 0
        s[self.seen & (self.p < self.cfg.p_free)] = 1
        s[self.seen & (self.p > 1 - self.cfg.p_free)] = 2
        return s

    def unknown_ratio(self) -> float:
        return float((~self.seen).mean())

    def find_spot(self, dims, ref_xy: tuple[float, float], avoid: list[tuple[float, float]] = ()) -> Spot | None:
        """dims 물건을 둘 빈 곳. 없으면 None (→ 보러 가기로 모름 줄이기, 그래도 없으면 ask_human)."""
        c = self.cfg
        st = self.states()
        blocked = st != 1
        r_cells = int(math.ceil((math.hypot(dims[0], dims[1]) / 2 + c.margin_mm) / c.cell_mm))
        # 격자 밖도 막힘으로 (가장자리에 걸쳐 두지 않음)
        pad = np.pad(blocked, r_cells, constant_values=True)
        dist_px = ndimage.distance_transform_edt(~pad)[r_cells:-r_cells, r_cells:-r_cells]
        ok = dist_px > r_cells
        if not ok.any():
            return None
        ys, xs = np.nonzero(ok)
        cx, cy = self.center(ys, xs)
        occ_d = ndimage.distance_transform_edt(st != 2)[ys, xs] * c.cell_mm
        J = c.w_dist * np.hypot(cx - ref_xy[0], cy - ref_xy[1]) + c.w_obst / (occ_d + 1.0)
        for ax, ay in avoid:
            J = J + c.w_avoid * (np.hypot(cx - ax, cy - ay) < c.avoid_mm)
        i = int(np.argmin(J))
        return Spot(float(cx[i]), float(cy[i]), float(J[i]))

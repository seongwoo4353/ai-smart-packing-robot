"""6종(오레오 · 빼빼로 · 마이쮸 · 초코비 · 초코픽 · 다이제) 1개씩을 '실제 모양'으로 가장 효율적으로 넣는 배치 찾기.

방법 (Wang · Hauser 2019 의 높이지도 방식을 단순하게):
  - 상자를 위에서 본 2 mm 칸 높이지도 H 로 둔다 (위에서 내려놓는 로봇이 볼 수 있는 맨 위 표면)
  - 물건마다 자세별로 '아랫면 높이 lo' · '윗면 높이 hi' 를 칸마다 계산 (원기둥 · 육각 · 원뿔대 실제 모양)
  - 위에서 수직으로 내려놓으면 멈추는 높이 z = max(H − lo). 그래서 위아래 번갈아 놓은 원뿔대처럼
    옆 물건의 비스듬한 면에 맞물리는 자리도 찾는다 (단, 위가 가려진 빈틈에는 못 넣음)
  - 놓을 수 있는 조건: 상자 높이 안, 닿는 면이 아랫면의 절반 이상, 가운데가 닿는 범위 안,
    눕힌 원기둥 · 원뿔대 위에는 안 올림, 눕힌 원기둥 · 원뿔대는 놓을 때 한쪽이 벽 · 물건에 붙고
    다 넣은 뒤에는 양쪽이 막혀야 함 (사람처럼: 한쪽에 기대 놓고 다음 물건으로 반대쪽을 막음)
  - 자리 고르기: 낮은 자리 → 높이지도 부피가 가장 적게 느는 자리 (Heightmap-Minimization)
  - 순서: 6! = 720 가지 모두 시도, 상자마다 가장 낮게 쌓인 배치
손가락 자리 · 미는 동작은 보지 않는 '모양만의 상한'. 눕힌 초코픽은 Ø65 원기둥으로 근사.
실행: python3 mix_search.py → viewer_reports_compare/혼합6종_* (뷰어 비교용) + mix_search.log
"""
from dataclasses import dataclass
from itertools import permutations
import math

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view
from scipy.ndimage import maximum_filter

GRID = 2.0                       # 높이지도 칸 (mm)
TOUCH = 1.5                      # 이 높이 차 안이면 닿음 (mm)
SUPPORT_MIN = 0.5                # 아랫면 중 닿는 칸 비율 하한
ROLL_BLOCK_RATIO = 0.2           # 굴러가는 쪽 이웃 높이 ≥ 지름 × 이 값이면 막힘
CANDIDATES = 40                  # 낮은 자리부터 놓을 수 있는 자리를 이만큼 모아 그중 가장 좋은 자리
MAX_TRIES = 600                  # 자세 하나에서 검사하는 자리 수 상한 (시간 제한)

BOXES = {'B001': (211.0, 180.0, 90.0), 'B002': (260.0, 170.0, 150.0), 'B003': (340.0, 245.0, 100.0)}

HEX_S = 45.0
HEX_F = HEX_S * math.sqrt(3)
FR_R_SMALL, FR_R_BIG, FR_H = 20.0, 32.5, 121.0


@dataclass(frozen=True)
class Product:
    key: str                     # 뷰어 id
    name: str
    shape: str                   # box | cylinder | hex_prism | frustum
    dims: tuple                  # box: (길이, 너비, 높이) / cylinder: (지름, 길이) / hex: (한 변, 길이) / frustum: (r작, r큰, 높이)


PRODUCTS = [
    Product('OREO_original', '오레오', 'box', (222.0, 52.0, 52.0)),
    Product('pepero_almond', '빼빼로', 'box', (164.0, 88.0, 25.0)),
    Product('jelly_red', '마이쮸', 'box', (126.0, 31.0, 12.0)),
    Product('chocobi', '초코비', 'hex_prism', (HEX_S, 129.0)),
    Product('chocopick', '초코픽', 'frustum', (FR_R_SMALL, FR_R_BIG, FR_H)),
    Product('digestive', '다이제', 'cylinder', (70.0, 106.0)),
]


@dataclass
class Pose:
    """물건 한 자세: 바운딩 박스 크기 + 칸별 아랫면 · 윗면 높이 (없는 칸은 lo = inf)."""
    label: str
    size: tuple
    lo: np.ndarray
    hi: np.ndarray
    view: dict                   # 뷰어 pose (axis, flip, small_d)
    rolls: bool                  # 눕힌 원기둥 · 원뿔대
    tipped: bool                 # 작업대 자세(DB 자세 · 세운 기둥)와 위 방향이 다름

    @property
    def bottom_parts(self) -> tuple:
        """(평평한 칸 모양, [(i, j, lo) 비스듬한 칸]). lo < 1 mm 는 평평한 것으로 (조금 높게 놓는 쪽 = 안전)."""
        if not hasattr(self, '_parts'):
            occ = np.isfinite(self.lo)
            flat = occ & (self.lo < 1.0)
            slanted = [(int(i), int(j), float(self.lo[i, j])) for i, j in np.argwhere(occ & ~flat)]
            self._parts = (flat, slanted)
        return self._parts


# ------------------------------------------------------------------ 자세별 단면
def _grid(size):
    nx, ny = max(1, round(size[0] / GRID)), max(1, round(size[1] / GRID))
    u = (np.arange(nx) + 0.5) * GRID - size[0] / 2
    v = (np.arange(ny) + 0.5) * GRID - size[1] / 2
    return np.meshgrid(u, v, indexing='ij')


def _profile(size, fn) -> tuple:
    """fn(u, v) → (lo, hi), 물건 밖이면 lo = inf."""
    u, v = _grid(size)
    lo, hi = fn(u, v)
    return np.where(np.isfinite(lo), lo, np.inf), np.where(np.isfinite(lo), hi, 0.0)


def _lying_round(r, axis_is_x):
    def fn(u, v):
        d = np.abs(v if axis_is_x else u)
        c = np.sqrt(np.clip(r * r - d * d, 0, None))
        return np.where(d <= r, r - c, np.inf), r + c
    return fn


def box_poses(p: Product) -> list[Pose]:
    L, W, H = p.dims
    out, seen = [], set()
    for size in {(L, W, H), (W, L, H), (L, H, W), (H, L, W), (W, H, L), (H, W, L)}:
        if size in seen:
            continue
        seen.add(size)
        lo, hi = _profile(size, lambda u, v, h=size[2]: (np.zeros_like(u), np.full_like(u, h)))
        out.append(Pose(f'{size[0]:.0f}×{size[1]:.0f}×{size[2]:.0f}', size, lo, hi, {'axis': 'z'}, False,
                        size[2] != H))
    return out


def cylinder_poses(p: Product) -> list[Pose]:
    d, L = p.dims
    r = d / 2
    stand = (d, d, L)
    lo, hi = _profile(stand, lambda u, v: (np.where(u * u + v * v <= r * r, 0.0, np.inf), np.full_like(u, L)))
    out = [Pose('세움', stand, lo, hi, {'axis': 'z'}, False, False)]
    for axis, size in (('x', (L, d, d)), ('y', (d, L, d))):
        lo, hi = _profile(size, _lying_round(r, axis == 'x'))
        out.append(Pose(f'눕힘({axis})', size, lo, hi, {'axis': axis}, True, True))
    return out


def hex_poses(p: Product) -> list[Pose]:
    s, L = p.dims
    out = []
    for corners_x in (True, False):                   # 세움: 꼭짓점이 x 쪽 / y 쪽
        size = (2 * s, HEX_F, L) if corners_x else (HEX_F, 2 * s, L)

        def stand(u, v, cx=corners_x):
            a, b = (np.abs(u), np.abs(v)) if cx else (np.abs(v), np.abs(u))
            inside = (b <= HEX_F / 2 + 1e-9) & (math.sqrt(3) * a + b <= math.sqrt(3) * s + 1e-9)
            return np.where(inside, 0.0, np.inf), np.full_like(u, L)
        lo, hi = _profile(size, stand)
        out.append(Pose('세움', size, lo, hi, {'axis': 'z'}, False, False))
    for axis, size in (('x', (L, 2 * s, HEX_F)), ('y', (2 * s, L, HEX_F))):   # 눕힘: 면이 바닥

        def lying(u, v, ax=axis):
            d = np.abs(v if ax == 'x' else u)
            slope = np.clip(d - s / 2, 0, None) * math.sqrt(3)
            return np.where(d <= s, slope, np.inf), HEX_F - slope
        lo, hi = _profile(size, lying)
        out.append(Pose(f'눕힘({axis}, 면이 바닥)', size, lo, hi, {'axis': axis}, False, True))
    return out


def frustum_poses(p: Product) -> list[Pose]:
    r0, R, H = p.dims
    k = H / (R - r0)
    size = (2 * R, 2 * R, H)

    def upright(u, v):                                 # 넓은 쪽이 위
        rho = np.sqrt(u * u + v * v)
        return np.where(rho <= R, np.clip(rho - r0, 0, None) * k, np.inf), np.full_like(u, H)

    def inverted(u, v):                                # 넓은 쪽이 아래
        rho = np.sqrt(u * u + v * v)
        return np.where(rho <= R, 0.0, np.inf), np.where(rho <= r0, H, (R - rho) * k)
    out = []
    for label, fn, flip in (('세움(넓은 쪽 위)', upright, False), ('뒤집음(넓은 쪽 아래)', inverted, True)):
        lo, hi = _profile(size, fn)
        out.append(Pose(label, size, lo, hi, {'axis': 'z', 'small_d': 2 * r0, 'flip': flip}, False, flip))
    for axis, sz in (('x', (H, 2 * R, 2 * R)), ('y', (2 * R, H, 2 * R))):   # 눕힘: Ø65 원기둥 근사
        lo, hi = _profile(sz, _lying_round(R, axis == 'x'))
        out.append(Pose(f'눕힘({axis}, Ø65 근사)', sz, lo, hi, {'axis': axis, 'small_d': 2 * r0}, True, True))
    return out


POSE_BUILDERS = {'box': box_poses, 'cylinder': cylinder_poses, 'hex_prism': hex_poses, 'frustum': frustum_poses}
POSES = {p.key: POSE_BUILDERS[p.shape](p) for p in PRODUCTS}


# ------------------------------------------------------------------ 상자 상태
@dataclass
class Placed:
    product: Product
    pose: Pose
    cell: tuple                  # 최소 모서리 칸 (i, j)
    z: float

    @property
    def pos_mm(self) -> tuple:
        return (self.cell[0] * GRID, self.cell[1] * GRID, self.z)


class BoxState:
    def __init__(self, inner):
        self.inner = inner
        self.nx, self.ny = round(inner[0] / GRID), round(inner[1] / GRID)
        self.H = np.zeros((self.nx, self.ny))
        self.round_top = np.zeros((self.nx, self.ny), dtype=bool)     # 맨 위가 눕힌 원기둥 · 원뿔대인 칸
        self.placed: list[Placed] = []

    def rest_heights(self, pose: Pose) -> np.ndarray | None:
        """칸 (i, j) 에 최소 모서리를 두고 위에서 내려놓으면 멈추는 높이 z = max(H − lo).

        아랫면이 평평한 칸(lo < 1 mm)은 최대 필터(scipy) 한 번, 비스듬한 칸(원 · 육각 · 원뿔대 가장자리)은 칸마다."""
        kx, ky = pose.lo.shape
        if kx > self.nx or ky > self.ny:
            return None
        ox, oy = self.nx - kx + 1, self.ny - ky + 1
        flat, slanted = pose.bottom_parts
        rest = np.zeros((ox, oy))
        if flat.any():
            if flat.all():                                             # 직사각형: 빠른 분리형 필터
                filtered = maximum_filter(self.H, size=flat.shape, mode='constant', cval=0.0)
            else:
                filtered = maximum_filter(self.H, footprint=flat, mode='constant', cval=0.0)
            rest = filtered[kx // 2:kx // 2 + ox, ky // 2:ky // 2 + oy].copy()
        for di, dj, lo in slanted:
            np.maximum(rest, self.H[di:di + ox, dj:dj + oy] - lo, out=rest)
        return rest

    def feasible(self, pose: Pose, i: int, j: int, z: float) -> bool:
        kx, ky = pose.lo.shape
        occ = np.isfinite(pose.lo)
        patch = self.H[i:i + kx, j:j + ky]
        contact = occ & ((z + pose.lo) - patch <= TOUCH)
        bottom = occ & (pose.lo <= TOUCH)
        if not contact.any() or contact[bottom].mean() < SUPPORT_MIN:
            return False
        if z > TOUCH and (contact & self.round_top[i:i + kx, j:j + ky]).any():
            return False                                                # 눕힌 둥근 물건 위
        ci, cj = np.nonzero(contact)
        if not (ci.min() <= (kx - 1) / 2 <= ci.max() and cj.min() <= (ky - 1) / 2 <= cj.max()):
            return False                                                # 가운데가 닿는 범위 밖 → 넘어짐
        return not pose.rolls or self._roll_blocked(pose, i, j, z)

    def rolling_secured(self) -> bool:
        """다 넣은 뒤: 눕힌 둥근 물건이 모두 양쪽으로 막혔나."""
        return all(self._roll_blocked(p.pose, *p.cell, p.z, both=True) for p in self.placed if p.pose.rolls)

    def _roll_blocked(self, pose: Pose, i: int, j: int, z: float, both: bool = False) -> bool:
        """굴러가는 방향 양쪽이 벽이거나 충분히 높은 이웃. both=False 면 한쪽만 붙어도 됨(놓는 순간)."""
        kx, ky = pose.lo.shape
        need = z + ROLL_BLOCK_RATIO * min(pose.size[0], pose.size[1], pose.size[2])
        if pose.view['axis'] == 'x':                                     # y 방향으로 굴러감
            sides = [self.H[i:i + kx, j - 1] if j > 0 else None, self.H[i:i + kx, j + ky] if j + ky < self.ny else None]
        else:
            sides = [self.H[i - 1, j:j + ky] if i > 0 else None, self.H[i + kx, j:j + ky] if i + kx < self.nx else None]
        blocked = [s is None or s.max() >= need for s in sides]       # None = 벽
        return all(blocked) if both else any(blocked)

    def roll_blocked_map(self, pose: Pose, rest: np.ndarray) -> np.ndarray:
        """모든 자리 (i, j) 에 대해 굴러가는 쪽 중 하나라도 벽 · 충분히 높은 이웃에 붙는지 (_roll_blocked 와 같은 규칙)."""
        kx, ky = pose.lo.shape
        ox, oy = rest.shape
        need = rest + ROLL_BLOCK_RATIO * min(pose.size)
        if pose.view['axis'] == 'x':                                      # y 방향으로 굴러감: x 구간 최대
            line = sliding_window_view(self.H, kx, axis=0).max(axis=-1)    # (ox, ny)
            low = np.full((ox, oy), np.inf)
            low[:, 1:] = line[:, 0:oy - 1]                                 # j − 1 줄 (j = 0 이면 벽)
            high = np.full((ox, oy), np.inf)
            high[:, :oy - 1] = line[:, ky:ky + oy - 1]                     # j + ky 줄 (끝이면 벽)
        else:                                                             # x 방향으로 굴러감: y 구간 최대
            line = sliding_window_view(self.H, ky, axis=1).max(axis=-1)    # (nx, oy)
            low = np.full((ox, oy), np.inf)
            low[1:, :] = line[0:ox - 1, :]
            high = np.full((ox, oy), np.inf)
            high[:ox - 1, :] = line[kx:kx + ox - 1, :]
        return (low >= need) | (high >= need)

    def volume_increase(self, pose: Pose, i: int, j: int, z: float) -> float:
        kx, ky = pose.lo.shape
        patch = self.H[i:i + kx, j:j + ky]
        top = np.where(np.isfinite(pose.lo), z + pose.hi, 0.0)
        return float(np.clip(top - patch, 0, None).sum())

    def place(self, product: Product, pose: Pose, i: int, j: int, z: float) -> None:
        kx, ky = pose.lo.shape
        occ = np.isfinite(pose.lo)
        top = z + pose.hi
        sl = (slice(i, i + kx), slice(j, j + ky))
        raise_cells = occ & (top > self.H[sl])
        self.H[sl] = np.where(raise_cells, top, self.H[sl])
        self.round_top[sl] = np.where(raise_cells, pose.rolls, self.round_top[sl])
        self.placed.append(Placed(product, pose, (i, j), z))


# ------------------------------------------------------------------ 탐색
def best_spot(state: BoxState, product: Product):
    """이 물건의 가장 좋은 (자세, i, j, z). 없으면 None."""
    best, best_key = None, None
    for pose in POSES[product.key]:
        rest = state.rest_heights(pose)
        if rest is None:
            continue
        ok = rest + pose.hi[np.isfinite(pose.lo)].max() <= state.inner[2] + 1e-6
        if pose.rolls:                                                    # 양옆이 막힌 자리만 (드물어서 먼저 거름)
            ok &= state.roll_blocked_map(pose, rest)
        idx = np.argwhere(ok)
        if not len(idx):
            continue
        order = np.lexsort((idx[:, 0] + idx[:, 1], rest[ok]))          # 낮은 자리 → 안쪽 모서리
        tested = 0
        for i, j in idx[order][:MAX_TRIES]:
            z = float(rest[i, j])
            if not state.feasible(pose, i, j, z):
                continue
            key = (round(z / 5), state.volume_increase(pose, i, j, z) + 50.0 * (i + j))
            if best_key is None or key < best_key:
                best, best_key = (pose, int(i), int(j), z), key
            tested += 1
            if tested >= CANDIDATES:
                break
    return best


def copy_state(state: BoxState) -> BoxState:
    new = BoxState(state.inner)
    new.H, new.round_top, new.placed = state.H.copy(), state.round_top.copy(), list(state.placed)
    return new


def solution_key(state: BoxState) -> tuple:
    """작을수록 좋음: 쌓인 높이 → 높이지도 부피(cm³)."""
    return (round(float(state.H.max()), 1), round(float(state.H.sum()) * GRID * GRID / 1e3))


def search(inner) -> tuple[BoxState | None, int]:
    """6! 순서를 모두 보되, 앞부분이 같은 순서는 한 번만 계산 (앞에서 실패하면 그 뒤는 안 봄).
    반환: (가장 좋은 배치, 다 들어간 순서 수)."""
    best: list = [None]
    done = [0]

    def dfs(state: BoxState, remaining: list) -> None:
        if not remaining:
            if not state.rolling_secured():
                return
            done[0] += 1
            if best[0] is None or solution_key(state) < solution_key(best[0]):
                best[0] = state
            return
        for k, product in enumerate(remaining):
            spot = best_spot(state, product)
            if spot is None:
                continue
            nxt = copy_state(state)
            nxt.place(product, *spot)
            dfs(nxt, remaining[:k] + remaining[k + 1:])

    dfs(BoxState(inner), list(PRODUCTS))
    return best[0], done[0]

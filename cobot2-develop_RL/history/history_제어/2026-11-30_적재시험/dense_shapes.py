"""실제 모양으로 '꽉 채우기' 배치를 만든다: 원기둥 · 정육각기둥 · 원뿔대.

모든 배치는 2D 무늬(위에서 본 바닥 무늬 또는 앞에서 본 단면 무늬) × 남은 축 방향 개수 × 층 수로 센다.
  - 원: 바둑판 / 엇갈림(벌집처럼 반 칸 밀기)
  - 정육각형: 벌집 (평평한 면이 위아래 · 또는 90° 돌림)
  - 원뿔대: 같은 방향(원 Ø65) / 위아래 번갈아(바로 옆끼리 중심 거리 52.5 까지 붙음)
로봇 손가락 자리 · 미는 동작은 보지 않는다 = 모양만으로 들어갈 수 있는 상한.
"""
import math
from dataclasses import dataclass, field

BOXES = {'B001 (1호)': (211.0, 180.0, 90.0),
         'B002 (2호)': (260.0, 170.0, 150.0),
         'B003 (2-1호)': (340.0, 245.0, 100.0)}

CYL_D, CYL_LEN = 70.0, 106.0                          # 다이제
HEX_SIDE, HEX_LEN = 45.0, 129.0                       # 초코비
HEX_FLATS = HEX_SIDE * math.sqrt(3)                   # 77.9
FRUSTUM_D_SMALL, FRUSTUM_D_BIG, FRUSTUM_H = 40.0, 65.0, 121.0   # 초코픽
# 위아래 번갈아 세우면 어느 높이에서나 두 반지름의 합이 (20 + 32.5) 로 같다 → 옆면끼리 통째로 맞닿음
FRUSTUM_PAIR_PITCH = (FRUSTUM_D_SMALL + FRUSTUM_D_BIG) / 2


@dataclass
class Shape2D:
    kind: str                     # 'circle' | 'hex_flat' | 'hex_pointy' | 'frustum_up' | 'frustum_down'
    x: float
    y: float


@dataclass
class Pattern:
    """2D 무늬 하나. 개수 = len(shapes) × 남은 축 개수 × 층."""
    name: str
    view: str                     # '위에서 본 바닥' | '앞에서 본 단면'
    width: float                  # 그림 사각형 (가로 × 세로)
    height: float
    shapes: list = field(default_factory=list)
    along: int = 1                # 무늬와 직각인 축 방향으로 몇 줄
    layers: int = 1
    axis: str = 'z'               # 기둥의 긴 축 (상자 좌표): z = 세움, x · y = 그 축으로 눕힘
    length: float = 0.0           # 기둥 길이 (긴 축 방향)

    @property
    def count(self) -> int:
        return len(self.shapes) * self.along * self.layers


# ------------------------------------------------------------------ 원
def circles_square(w: float, h: float, d: float) -> list[Shape2D]:
    nx, ny = int(w // d), int(h // d)
    return [Shape2D('circle', d / 2 + i * d, d / 2 + j * d) for i in range(nx) for j in range(ny)]


def circles_staggered(w: float, h: float, d: float) -> list[Shape2D]:
    """가로줄을 반 칸씩 엇갈려 쌓기. 첫 줄을 밀지 않은 경우 · 민 경우 중 많은 쪽."""
    pitch = d * math.sqrt(3) / 2
    best: list[Shape2D] = []
    for first_shift in (0.0, d / 2):
        shapes, row = [], 0
        while d / 2 + row * pitch <= h - d / 2 + 1e-9:
            shift = first_shift if row % 2 == 0 else d / 2 - first_shift
            x = d / 2 + shift
            while x <= w - d / 2 + 1e-9:
                shapes.append(Shape2D('circle', x, d / 2 + row * pitch))
                x += d
            row += 1
        best = max(best, shapes, key=len)
    return best


def transposed(shapes: list[Shape2D]) -> list[Shape2D]:
    flip = {'hex_flat': 'hex_pointy', 'hex_pointy': 'hex_flat'}
    return [Shape2D(flip.get(s.kind, s.kind), s.y, s.x) for s in shapes]


def best_circles(w: float, h: float, d: float, gravity: bool = False) -> tuple[str, list[Shape2D]]:
    """gravity=True (앞에서 본 단면, 눕힌 원): 원 바로 위에 원을 올리면 굴러떨어지므로 바둑판은 바닥 한 줄만.
    위 줄은 엇갈림(아래 두 원 사이 홈에 앉음)만 허용."""
    square_rows_h = min(h, d) if gravity else h
    options = {'바둑판': circles_square(w, square_rows_h, d),
               '엇갈림': circles_staggered(w, h, d),
               '엇갈림(세로줄)': transposed(circles_staggered(h, w, d))}
    name = max(options, key=lambda k: len(options[k]))
    return name, options[name]


# ------------------------------------------------------------------ 정육각형
def hexes_flat(w: float, h: float, side: float) -> list[Shape2D]:
    """평평한 면이 위아래인 벌집. 세로줄 간격 1.5 × 한 변, 한 줄 건너 반 칸 위로."""
    flats = side * math.sqrt(3)
    best: list[Shape2D] = []
    for raised_first in (False, True):
        shapes, col = [], 0
        while side + col * 1.5 * side <= w - side + 1e-9:
            raised = (col % 2 == 1) != raised_first
            y = flats / 2 + (flats / 2 if raised else 0.0)
            while y <= h - flats / 2 + 1e-9:
                shapes.append(Shape2D('hex_flat', side + col * 1.5 * side, y))
                y += flats
            col += 1
        best = max(best, shapes, key=len)
    return max(hexes_floor_row(w, h, side), best, key=len)   # 같으면 바닥 한 줄 (그림이 단순)


def hexes_floor_row(w: float, h: float, side: float) -> list[Shape2D]:
    """벌집 윗줄이 높이에 안 들어갈 때: 바닥에 꼭짓점끼리 맞대고 한 줄 (간격 = 꼭짓점 폭 2 × 한 변)."""
    flats = side * math.sqrt(3)
    if h < flats:
        return []
    n = int(w // (2 * side))
    return [Shape2D('hex_flat', side + i * 2 * side, flats / 2) for i in range(n)]


# ------------------------------------------------------------------ 원뿔대
def frustums_alternating(w: float, h: float) -> list[Shape2D]:
    """체스판처럼 위아래 번갈아. 바로 옆(52.5) 은 반대 방향, 대각선(74.2) 은 같은 방향 → Ø65 보다 넓어서 OK."""
    r_big, pitch = FRUSTUM_D_BIG / 2, FRUSTUM_PAIR_PITCH
    nx = int((w - FRUSTUM_D_BIG) // pitch) + 1
    ny = int((h - FRUSTUM_D_BIG) // pitch) + 1
    return [Shape2D('frustum_up' if (i + j) % 2 == 0 else 'frustum_down', r_big + i * pitch, r_big + j * pitch)
            for i in range(nx) for j in range(ny)]


# ------------------------------------------------------------------ 상자별 후보
def cylinder_patterns(box) -> list[Pattern]:
    w, d, h = box
    out = []
    if h >= CYL_LEN:
        name, s = best_circles(w, d, CYL_D)
        out.append(Pattern(f'세움 · {name}', '위에서 본 바닥', w, d, s, 1, int(h // CYL_LEN), 'z', CYL_LEN))
    for axis_len, sec_w, label, axis in ((w, d, '눕힘 · 축 가로', 'x'), (d, w, '눕힘 · 축 세로', 'y')):
        name, s = best_circles(sec_w, h, CYL_D, gravity=True)
        out.append(Pattern(f'{label} · {name}', '앞에서 본 단면', sec_w, h, s, int(axis_len // CYL_LEN), 1,
                           axis, CYL_LEN))
    return out


def hex_patterns(box) -> list[Pattern]:
    w, d, h = box
    out = []
    if h >= HEX_LEN:
        flat, pointy = hexes_flat(w, d, HEX_SIDE), transposed(hexes_flat(d, w, HEX_SIDE))
        best = max(flat, pointy, key=len)
        out.append(Pattern('세움 · 벌집', '위에서 본 바닥', w, d, best, 1, int(h // HEX_LEN), 'z', HEX_LEN))
    for axis_len, sec_w, label, axis in ((w, d, '눕힘(면이 바닥) · 축 가로', 'x'), (d, w, '눕힘(면이 바닥) · 축 세로', 'y')):
        s = hexes_flat(sec_w, h, HEX_SIDE)
        out.append(Pattern(f'{label} · 벌집', '앞에서 본 단면', sec_w, h, s, int(axis_len // HEX_LEN), 1,
                           axis, HEX_LEN))
    return out


def frustum_patterns(box) -> list[Pattern]:
    w, d, h = box
    out = []
    if h >= FRUSTUM_H:
        layers = int(h // FRUSTUM_H)
        name, same = best_circles(w, d, FRUSTUM_D_BIG)
        upright = [Shape2D('frustum_up', s.x, s.y) for s in same]
        out.append(Pattern(f'세움 · 같은 방향 · {name}', '위에서 본 바닥', w, d, upright, 1, layers, 'z', FRUSTUM_H))
        out.append(Pattern('세움 · 위아래 번갈아', '위에서 본 바닥', w, d, frustums_alternating(w, d), 1, layers,
                           'z', FRUSTUM_H))
    # 눕힘은 원기둥 Ø65 × 121 로 근사 (실제는 5.9° 기울어 눕고 원을 그리며 굴러감)
    for axis_len, sec_w, label, axis in ((w, d, '눕힘(Ø65 근사) · 축 가로', 'x'), (d, w, '눕힘(Ø65 근사) · 축 세로', 'y')):
        name, s = best_circles(sec_w, h, FRUSTUM_D_BIG, gravity=True)
        out.append(Pattern(f'{label} · {name}', '앞에서 본 단면', sec_w, h, s, int(axis_len // FRUSTUM_H), 1,
                           axis, FRUSTUM_H))
    return out


PRODUCTS = {'다이제 (원기둥 Ø70×106)': cylinder_patterns,
            '초코비 (육각기둥 한 변 45×129)': hex_patterns,
            '초코픽 (원뿔대 Ø40/Ø65×121)': frustum_patterns}


def best_pattern(product: str, box) -> Pattern | None:
    patterns = [p for p in PRODUCTS[product](box) if p.count > 0]
    return max(patterns, key=lambda p: p.count) if patterns else None

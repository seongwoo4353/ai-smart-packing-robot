"""계획 알고리즘(바운딩 박스)이 못 보는 '모양 때문에 생기는 빈틈'을 실제 모양으로 본다.

계획 결과(box1_three.py 경우 B 1등)를 그대로 두고:
  1) 위에서 본 높이지도(1 mm 칸)를 실제 모양(눕힌 정육각기둥 · 눕힌 원기둥)으로 만든다
  2) 마이쮸를 모든 자리 · 자세에 내려놓아 보고, 닿는 면 · 상자 높이로 놓을 수 있는 자리를 찾는다
  3) 눕힌 원기둥을 육각기둥 옆면 빈틈으로 얼마나 더 붙일 수 있는지 단면으로 계산한다
Wang · Hauser (ICRA 2019) 의 '위에서 본 높이지도로 놓을 자리 찾기' 를 단순하게 따라 한 것.
실행: python3 real_shape_gaps.py
"""
import math
from dataclasses import dataclass

import numpy as np

BOX_W, BOX_D, BOX_H = 211, 180, 90          # 1호 안쪽 (mm)

HEX_SIDE = 45.0                             # 초코비 정육각형 한 변 (사용자 실측)
HEX_FLATS = HEX_SIDE * math.sqrt(3)         # 마주보는 면 거리 77.9
HEX_CORNERS = 2 * HEX_SIDE                  # 마주보는 꼭짓점 거리 90
HEX_LEN = 129.0
CYL_R = 35.0                                # 다이제 Ø70
CYL_LEN = 106.0

# 계획 결과 (box1_three.py 경우 B): 둘 다 x 방향으로 눕힘
HEX_ORIGIN = (0.0, 0.0)                     # 바운딩 박스 최소 꼭짓점 (x, y)
CYL_ORIGIN = (0.0, 93.0)                    # DB 바운딩 박스 폭 93 다음 자리

MYCHEW = (126, 31, 12)
SUPPORT_MIN = 0.5                           # 바닥 면적 중 닿는 칸 비율 하한 [추정]
CONTACT_TOL = 1.0                           # 이 높이 차 안이면 닿았다고 봄 (mm)


# ------------------------------------------------------------------ 단면 (y = 가로, z = 높이)
def hex_top_z(v: float) -> float:
    """눕힌 정육각기둥(면이 바닥)의 위쪽 표면 높이. v = 꼭짓점 폭(90) 기준 가로 위치. 없으면 0."""
    if v < 0 or v > HEX_CORNERS:
        return 0.0
    edge = min(v, HEX_CORNERS - v)          # 가장 가까운 옆 꼭짓점까지 가로 거리
    if edge >= HEX_SIDE / 2:
        return HEX_FLATS                    # 윗면 (폭 45) 은 평평
    return HEX_FLATS / 2 + edge * math.sqrt(3)


def hex_bottom_z(v: float) -> float:
    """같은 단면의 아래쪽 표면 높이 (옆 아래 빈틈 크기를 보려고)."""
    edge = min(v, HEX_CORNERS - v)
    if edge >= HEX_SIDE / 2:
        return 0.0
    return HEX_FLATS / 2 - edge * math.sqrt(3)


def cyl_top_z(v: float) -> float:
    """눕힌 원기둥 위쪽 표면 높이. v = 바운딩 박스 왼쪽 끝 기준."""
    d = v - CYL_R
    return CYL_R + math.sqrt(CYL_R ** 2 - d * d) if abs(d) <= CYL_R else 0.0


def cyl_bottom_z(v: float) -> float:
    d = v - CYL_R
    return CYL_R - math.sqrt(CYL_R ** 2 - d * d) if abs(d) <= CYL_R else 0.0


# ------------------------------------------------------------------ 높이지도
def heightmap(cyl_y0: float) -> np.ndarray:
    """1 mm 칸 높이지도. hm[x, y] = 그 칸의 맨 위 표면 높이."""
    hm = np.zeros((BOX_W, BOX_D))
    hx0, hy0 = HEX_ORIGIN
    for y in range(BOX_D):
        z_hex = hex_top_z(y + 0.5 - hy0)
        z_cyl = cyl_top_z(y + 0.5 - cyl_y0)
        hm[int(hx0):int(hx0 + HEX_LEN), y] = np.maximum(hm[int(hx0):int(hx0 + HEX_LEN), y], z_hex)
        hm[0:int(CYL_LEN), y] = np.maximum(hm[0:int(CYL_LEN), y], z_cyl)
    return hm


@dataclass(frozen=True)
class Spot:
    x: int
    y: int
    size: tuple
    z: float
    support: float

    @property
    def where(self) -> str:
        return '바닥' if self.z < CONTACT_TOL else f'물건 위 (z {self.z:.1f})'


def drop_spots(hm: np.ndarray, size: tuple) -> list[Spot]:
    """size 상자를 위에서 내려놓았을 때 상자 안 · 높이 안 · 충분히 닿는 자리 전부."""
    sx, sy, sz = size
    spots = []
    for x in range(0, BOX_W - sx + 1):
        for y in range(0, BOX_D - sy + 1):
            patch = hm[x:x + sx, y:y + sy]
            z = float(patch.max())
            if z + sz > BOX_H:
                continue
            support = float((patch >= z - CONTACT_TOL).mean())
            if support >= SUPPORT_MIN and centre_supported(patch, z):
                spots.append(Spot(x, y, size, z, support))
    return spots


def centre_supported(patch: np.ndarray, z: float) -> bool:
    """닿는 칸들의 범위 안에 무게중심(가운데)이 들어가야 넘어지지 않는다 (Hauser 지지 다각형 검사 단순판)."""
    xs, ys = np.nonzero(patch >= z - CONTACT_TOL)
    cx, cy = (patch.shape[0] - 1) / 2, (patch.shape[1] - 1) / 2
    return xs.min() <= cx <= xs.max() and ys.min() <= cy <= ys.max()


def mychew_poses() -> list[tuple]:
    l, w, h = MYCHEW
    return [(l, w, h), (w, l, h), (l, h, w), (h, l, w)]


# ------------------------------------------------------------------ 원기둥을 육각기둥 옆에 더 붙이기
def closest_cylinder_y0(step: float = 0.1) -> float:
    """원기둥 바운딩 박스 왼쪽 끝을 육각기둥 쪽으로 옮기며 단면이 안 겹치는 가장 가까운 자리."""
    y0 = HEX_CORNERS
    while y0 > 0 and not sections_overlap(y0 - step):
        y0 -= step
    return y0


def sections_overlap(cyl_y0: float) -> bool:
    for i in range(int(HEX_CORNERS * 10)):
        v = i / 10
        if v < cyl_y0 or v > cyl_y0 + 2 * CYL_R:
            continue
        hex_lo, hex_hi = hex_bottom_z(v), hex_top_z(v)
        cyl_lo, cyl_hi = cyl_bottom_z(v - cyl_y0), cyl_top_z(v - cyl_y0)
        if hex_hi > 0 and cyl_hi > 0 and min(hex_hi, cyl_hi) > max(hex_lo, cyl_lo):
            return True
    return False


def report_spots(title: str, hm: np.ndarray) -> None:
    print(f'== {title}')
    for pose in mychew_poses():
        spots = drop_spots(hm, pose)
        on_item = [s for s in spots if s.z >= CONTACT_TOL]
        print(f'  마이쮸 {pose[0]}×{pose[1]}×{pose[2]}: 놓을 자리 {len(spots)}곳 (물건 위 {len(on_item)}곳)')
        if on_item:
            best = max(on_item, key=lambda s: s.support)
            print(f'    예: ({best.x}, {best.y}) {best.where} · 닿는 면 {best.support * 100:.0f}% · '
                  f'윗면 {best.z + pose[2]:.1f} / {BOX_H}')


def main() -> None:
    print(f'초코비 실제: 면 사이 {HEX_FLATS:.1f} · 꼭짓점 사이 {HEX_CORNERS:.0f} (DB 바운딩 박스 93×77)')
    print(f'눕힌 초코비 옆 아래 빈틈: 가로 {HEX_SIDE / 2:.1f} × 높이 {HEX_FLATS / 2:.1f} 삼각형, 길이 {HEX_LEN:.0f}')
    print(f'눕힌 다이제 바닥 모서리 빈틈: 정사각형 한 변 {CYL_R * (1 - 1 / math.sqrt(2)):.1f} mm 까지')
    report_spots('계획 결과 그대로 (다이제 y 93)', heightmap(CYL_ORIGIN[1]))

    nested = closest_cylinder_y0()
    print(f'\n다이제를 초코비 옆면 빈틈에 붙이면 y {CYL_ORIGIN[1]:.0f} → {nested:.1f} '
          f'(실제 꼭짓점 폭 90 기준, 바운딩 박스끼리 {HEX_CORNERS - nested:.1f} mm 겹침)')
    report_spots(f'다이제를 붙인 경우 (y {nested:.1f})', heightmap(nested))


if __name__ == '__main__':
    main()

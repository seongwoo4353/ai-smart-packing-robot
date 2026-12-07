"""마이쮸를 먼저 바닥에 놓고, 그 위로 초코비 · 다이제를 눕혀 '아래쪽 빈틈'에 마이쮸가 들어가게 할 수 있나.

앞에서 본 단면(y-z)만 본다: 세 물건 모두 x 방향으로 길게 눕히므로 단면이 같다.
조건: 마이쮸 단면 직사각형이 초코비 육각형 · 다이제 원과 겹치지 않음 (= 위 물건이 마이쮸에 얹히지 않고 바닥에 놓임)
실행: python3 under_first.py
"""
import math
from dataclasses import dataclass

from real_shape_gaps import BOX_D, CYL_R, HEX_CORNERS, hex_bottom_z, cyl_bottom_z

STEP = 0.5                                   # 탐색 간격 (mm)
MYCHEW_SECTIONS = {'눕힘 31×12': (31.0, 12.0), '세움 12×31': (12.0, 31.0)}
CYL_D = 2 * CYL_R


@dataclass(frozen=True)
class Layout:
    hex_y0: float
    mychew_y0: float
    cyl_y0: float
    pose: str

    @property
    def width_used(self) -> float:
        return max(self.hex_y0 + HEX_CORNERS, self.cyl_y0 + CYL_D)

    @property
    def under(self) -> str:
        """마이쮸가 어느 물건 아래 빈틈에 들어갔나."""
        w, _ = MYCHEW_SECTIONS[self.pose]
        names = []
        if overlaps(self.mychew_y0, w, self.hex_y0, HEX_CORNERS):
            names.append('초코비')
        if overlaps(self.mychew_y0, w, self.cyl_y0, CYL_D):
            names.append('다이제')
        return ' · '.join(names) or '없음 (따로 바닥)'


def overlaps(a0: float, aw: float, b0: float, bw: float) -> bool:
    return a0 < b0 + bw and b0 < a0 + aw


def lower_surface_clear(y0: float, w: float, h: float, shape_y0: float, shape_w: float, bottom_z) -> bool:
    """[y0, y0+w] 구간에서 물건 아래 표면이 높이 h 보다 위에 있으면 (= 마이쮸와 안 겹침) True."""
    n = int(w / 0.1) + 1
    for i in range(n):
        y = y0 + i * 0.1
        v = y - shape_y0
        if 0 <= v <= shape_w and bottom_z(v) < h:
            return False
    return True


def frange(start: float, stop: float):
    v = start
    while v <= stop + 1e-9:
        yield v
        v += STEP


def feasible_layouts() -> list[Layout]:
    """초코비(왼쪽) · 다이제(오른쪽) 순서로 상자 폭 180 안에서 마이쮸가 안 겹치는 배치 전부."""
    found = []
    for pose, (w, h) in MYCHEW_SECTIONS.items():
        for hex_y0 in frange(0, BOX_D - HEX_CORNERS - CYL_D):
            for cyl_y0 in frange(hex_y0 + HEX_CORNERS, BOX_D - CYL_D):
                for my0 in frange(0, BOX_D - w):
                    hex_ok = lower_surface_clear(my0, w, h, hex_y0, HEX_CORNERS, hex_bottom_z)
                    if hex_ok and lower_surface_clear(my0, w, h, cyl_y0, CYL_D, cyl_bottom_z):
                        found.append(Layout(hex_y0, my0, cyl_y0, pose))
    return found


def main() -> None:
    layouts = [l for l in feasible_layouts() if l.under != '없음 (따로 바닥)']
    print(f'마이쮸가 초코비/다이제 아래 빈틈에 들어가는 배치: {len(layouts)}개')
    best_by_place: dict[str, Layout] = {}
    for l in layouts:
        key = f'{l.pose} / 아래: {l.under}'
        if key not in best_by_place or l.width_used < best_by_place[key].width_used:
            best_by_place[key] = l
    for key, l in sorted(best_by_place.items(), key=lambda kv: kv[1].width_used):
        print(f'  {key:28s} 폭 {l.width_used:5.1f} / {BOX_D}  '
              f'(초코비 y {l.hex_y0:.1f} · 마이쮸 y {l.mychew_y0:.1f} · 다이제 y {l.cyl_y0:.1f})')


if __name__ == '__main__':
    main()

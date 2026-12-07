"""1호 상자 단면(앞에서 본 y-z)과 위에서 본 그림: 계획이 보는 바운딩 박스 vs 실제 모양.

실행: python3 draw_section.py  → section.png
"""
import math

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Polygon, Rectangle  # noqa: E402

from real_shape_gaps import BOX_D, BOX_H, BOX_W, CYL_LEN, CYL_R, HEX_FLATS, HEX_LEN, HEX_SIDE  # noqa: E402

plt.rcParams['font.family'] = 'Noto Sans CJK JP'

HEX_COLOR, CYL_COLOR, MYCHEW_COLOR = '#d98c3a', '#5b8bd0', '#4caf6a'
MYCHEW_Y, MYCHEW_TOP_Y = 22, 129          # 단면: 초코비 윗면 위 / 위에서 본 그림: 계획 자리 (x 129)


def hex_section(y0: float) -> list[tuple]:
    h, s = HEX_FLATS, HEX_SIDE
    return [(y0 + s / 2, 0), (y0 + 1.5 * s, 0), (y0 + 2 * s, h / 2),
            (y0 + 1.5 * s, h), (y0 + s / 2, h), (y0, h / 2)]


def bbox(ax, xy, w, h, label=None):
    ax.add_patch(Rectangle(xy, w, h, fill=False, ls='--', lw=1, ec='gray', label=label))


def draw_front(ax) -> None:
    ax.set_title('앞에서 본 단면 (y-z): 점선 = 계획이 보는 바운딩 박스')
    ax.add_patch(Rectangle((0, 0), BOX_D, BOX_H, fill=False, lw=2, ec='black'))
    ax.add_patch(Polygon(hex_section(0), fc=HEX_COLOR, alpha=0.8, label='초코비 (눕힘, 면이 바닥)'))
    bbox(ax, (0, 0), 93, 77, label='바운딩 박스 (DB 93×77)')
    ax.add_patch(Circle((93 + CYL_R, CYL_R), CYL_R, fc=CYL_COLOR, alpha=0.8, label='다이제 (눕힘)'))
    bbox(ax, (93, 0), 70, 70)
    ax.add_patch(Rectangle((MYCHEW_Y, HEX_FLATS), 31, 12, fc=MYCHEW_COLOR, alpha=0.9,
                           label='마이쮸: 초코비 윗면 위 (윗면 89.9 / 90)'))
    lower_gap = [(0, 0), (HEX_SIDE / 2, 0), (0, HEX_FLATS / 2)]
    upper_gap = [(0, HEX_FLATS), (HEX_SIDE / 2, HEX_FLATS), (0, HEX_FLATS / 2)]
    ax.add_patch(Polygon(lower_gap, fc='none', hatch='///', ec='red', lw=0))
    ax.add_patch(Polygon(upper_gap, fc='none', hatch='...', ec='purple', lw=0))
    ax.annotate('위에서 손이 못 닿는 빈틈\n(위가 가려진 아래쪽)', (75, 8), (100, -28), color='red',
                arrowprops=dict(arrowstyle='->', color='red'), fontsize=8)
    ax.annotate('위에서 닿지만 V자로 좁음\n(마이쮸 세우면 0.8 mm 초과)', (8, 70), (-2, -28), color='purple',
                arrowprops=dict(arrowstyle='->', color='purple'), fontsize=8)
    ax.set_xlim(-5, BOX_D + 5)
    ax.set_ylim(-35, BOX_H + 10)
    ax.set_xlabel('y (mm)')
    ax.set_ylabel('z (mm)')
    ax.set_aspect('equal')
    ax.legend(loc='upper right', fontsize=7)


def draw_top(ax) -> None:
    ax.set_title('위에서 본 그림 (x-y): 계획 1등 배치')
    ax.add_patch(Rectangle((0, 0), BOX_W, BOX_D, fill=False, lw=2, ec='black'))
    ax.add_patch(Rectangle((0, 0), HEX_LEN, 93, fc=HEX_COLOR, alpha=0.6))
    ax.add_patch(Rectangle((0, 93), CYL_LEN, 70, fc=CYL_COLOR, alpha=0.6))
    ax.add_patch(Rectangle((MYCHEW_TOP_Y, 54), 31, 126, fc=MYCHEW_COLOR, alpha=0.6))
    ax.add_patch(Rectangle((0, MYCHEW_Y), 126, 31, fill=False, ec=MYCHEW_COLOR, lw=2, ls=':'))
    ax.text(5, 45, '초코비', fontsize=9)
    ax.text(5, 125, '다이제', fontsize=9)
    ax.text(131, 110, '마이쮸\n(계획)', fontsize=8)
    ax.text(30, 25, '마이쮸를 여기(초코비 위)로 올리면\n바닥 x 129~211 이 통째로 빔', fontsize=7,
            color='darkgreen')
    ax.set_xlim(-5, BOX_W + 5)
    ax.set_ylim(-5, BOX_D + 5)
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('y (mm)')
    ax.set_aspect('equal')


def main() -> None:
    fig, (front, top) = plt.subplots(1, 2, figsize=(13, 5.5))
    draw_front(front)
    draw_top(top)
    fig.suptitle('1호 상자 (211×180×90): 초코비 · 다이제 · 마이쮸', fontsize=12)
    fig.tight_layout()
    fig.savefig('section.png', dpi=130)


if __name__ == '__main__':
    main()

"""물건(가로줄) × 상자(세로줄) 별로 실제 모양 꽉 채우기 1등 배치를 그린다 → dense.png

실행: python3 draw_dense.py
"""
import math

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, RegularPolygon, Rectangle  # noqa: E402

from dense_shapes import (BOXES, CYL_D, FRUSTUM_D_BIG, FRUSTUM_D_SMALL, HEX_SIDE, PRODUCTS,  # noqa: E402
                          best_pattern)

plt.rcParams['font.family'] = 'Noto Sans CJK JP'
COLORS = {'다이제': '#5b8bd0', '초코비': '#d98c3a', '초코픽': '#b05fc0'}


def color_of(product: str) -> str:
    return COLORS[product.split()[0]]


def draw_shape(ax, shape, product: str) -> None:
    c = color_of(product)
    if shape.kind == 'circle':
        d = FRUSTUM_D_BIG if product.startswith('초코픽') else CYL_D
        ax.add_patch(Circle((shape.x, shape.y), d / 2, fc=c, ec='black', lw=0.6, alpha=0.75))
    elif shape.kind in ('hex_flat', 'hex_pointy'):
        turn = math.pi / 6 if shape.kind == 'hex_flat' else 0.0
        ax.add_patch(RegularPolygon((shape.x, shape.y), 6, radius=HEX_SIDE, orientation=turn,
                                    fc=c, ec='black', lw=0.6, alpha=0.75))
    else:
        up = shape.kind == 'frustum_up'
        ax.add_patch(Circle((shape.x, shape.y), FRUSTUM_D_BIG / 2, fc=c if up else 'white',
                            ec='black', lw=0.6, alpha=0.75))
        ax.add_patch(Circle((shape.x, shape.y), FRUSTUM_D_SMALL / 2, fc='white' if up else c,
                            ec='black', lw=0.6, ls='--', alpha=0.9))


def draw_cell(ax, product: str, box_name: str) -> None:
    pattern = best_pattern(product, BOXES[box_name])
    ax.set_xticks([])
    ax.set_yticks([])
    if pattern is None:
        ax.set_title(f'{box_name}: 안 들어감', fontsize=9)
        return
    ax.add_patch(Rectangle((0, 0), pattern.width, pattern.height, fill=False, lw=1.5))
    for s in pattern.shapes:
        draw_shape(ax, s, product)
    ax.set_xlim(-5, max(w for w, _, _ in BOXES.values()) + 5)
    ax.set_ylim(-5, max(max(d, h) for _, d, h in BOXES.values()) + 5)
    ax.set_aspect('equal')
    extra = f' × {pattern.along}줄' if pattern.along > 1 else ''
    extra += f' × {pattern.layers}층' if pattern.layers > 1 else ''
    ax.set_title(f'{box_name}: {pattern.count}개 ({len(pattern.shapes)}{extra})\n'
                 f'{pattern.name} — {pattern.view}', fontsize=8)


def main() -> None:
    fig, axes = plt.subplots(len(PRODUCTS), len(BOXES), figsize=(15, 12))
    for row, product in enumerate(PRODUCTS):
        for col, box_name in enumerate(BOXES):
            draw_cell(axes[row][col], product, box_name)
        axes[row][0].set_ylabel(product, fontsize=10)
    fig.suptitle('실제 모양으로 꽉 채우기 (손가락 자리 · 밀기 무시한 상한)\n'
                 '초코픽: 칠한 큰 원 = 바로 세움(넓은 쪽 위), 칠한 작은 원 = 뒤집음', fontsize=12)
    fig.tight_layout()
    fig.savefig('dense.png', dpi=110)


if __name__ == '__main__':
    main()

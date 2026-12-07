"""계획 알고리즘(바운딩 박스)으로 같은 물건을 몇 개까지 넣을 수 있나. 1개부터 늘려서 배치가 안 나오면 멈춘다.

계획 코드(packing_planner/bin_packing.py)는 고치지 않고 불러만 쓴다.
초코픽(원뿔대)은 계획에 모양이 없어서 'irregular' 로 넣는다 (위에 쌓기 금지).
"""
from dataclasses import replace
from pathlib import Path
import sys
import time

PLANNER_SRC = Path.home() / 'ws_cobot2_pjt/cobot2/ws/src/packing_planner'
sys.path.insert(0, str(PLANNER_SRC))
from packing_planner.bin_packing import Box, GripperSpec, Item, PackingConfig, pack_items  # noqa: E402

from dense_shapes import BOXES  # noqa: E402

# DB 크기 (작업대에 세워 놓인 자세)
PRODUCTS = {'다이제': ((70.0, 70.0, 106.0), 'cylinder'),
            '초코비': ((93.0, 77.0, 129.0), 'hex_prism'),
            '초코픽': ((65.0, 65.0, 121.0), 'irregular')}

GRIP = GripperSpec(open_margin_mm=15.0, finger_clearance_mm=0.0, finger_need_mm=10.0, finger_width_mm=30.0)
BASE_CFG = PackingConfig(tolerance_mm=0.0, height_margin_mm=0.0, min_support_ratio=0.7, branch_limit=6)
MAX_TRY = 24


def items_of(name: str, n: int) -> list[Item]:
    dims, shape = PRODUCTS[name]
    return [Item(f'{name}{i}', name, dims, shape=shape, allow_tipping=True) for i in range(n)]


def max_count(name: str, box: Box, cfg: PackingConfig):
    """(최대 개수, 그때의 1등 배치). 하나도 안 들어가면 (0, None)."""
    best = (0, None)
    for n in range(1, MAX_TRY + 1):
        solutions = pack_items(items_of(name, n), box, GRIP, cfg)
        if not solutions:
            break
        best = (n, solutions[0])
    return best


def pose_summary(solution) -> str:
    if solution is None:
        return '-'
    tipped = sum(1 for p in solution.placements if p.tipped)
    layers = len({round(p.pos_mm[2]) for p in solution.placements})
    return f'눕힘 {tipped}/{len(solution.placements)} · 층 {layers}'


def main() -> None:
    cases = {'눕히기 끔(지금)': BASE_CFG, '눕히기 켬': replace(BASE_CFG, allow_tipping=True)}
    for name in PRODUCTS:
        for box_name, inner in BOXES.items():
            box = Box(box_name.split()[0], inner)
            row = []
            for case, cfg in cases.items():
                t0 = time.monotonic()
                n, sol = max_count(name, box, cfg)
                row.append(f'{case} {n}개 ({pose_summary(sol)}, {time.monotonic() - t0:.0f}s)')
            print(f'{name} | {box_name} | ' + ' | '.join(row), flush=True)


if __name__ == '__main__':
    main()

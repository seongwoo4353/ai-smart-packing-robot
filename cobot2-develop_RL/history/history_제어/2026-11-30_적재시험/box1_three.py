"""초코비 · 다이제 · 마이쮸 3개를 1호 상자(B001)에 넣으면 계획 알고리즘이 어떻게 놓는지 본다.

계획 파트 코드(packing_planner/bin_packing.py)를 고치지 않고 그대로 불러서 돌린다.
- 경우 A: 지금 설정 그대로 (눕히기 끔)
- 경우 B: 눕히기 켬 (allow_tipping)
실행: python3 box1_three.py   (작업 폴더 어디서든)
"""
from dataclasses import replace
from pathlib import Path
import sys

PLANNER_SRC = Path.home() / 'ws_cobot2_pjt/cobot2/ws/src/packing_planner'
sys.path.insert(0, str(PLANNER_SRC))
from packing_planner.bin_packing import Box, GripperSpec, Item, PackingConfig, pack_items  # noqa: E402

# 상자 안쪽 실측 (planner.yaml boxes.inner_mm 첫 줄)
BOX_1 = Box('B001', (211.0, 180.0, 90.0))

# DB 크기 (길이 · 너비 · 높이, 작업대에 놓인 자세). 모양은 사용자가 알려 준 실제 모양
ITEMS = [
    Item('chocobi', 'P006', (93.0, 77.0, 129.0), weight_g=0, shape='hex_prism', allow_tipping=True),
    Item('digestive', 'P004', (70.0, 70.0, 106.0), weight_g=0, shape='cylinder', allow_tipping=True),
    Item('mychew', 'P003', (126.0, 31.0, 12.0), weight_g=0, shape='box', allow_tipping=True),
]

# planner.yaml gripper / packing 값
GRIP = GripperSpec(open_margin_mm=15.0, finger_clearance_mm=0.0, finger_need_mm=10.0, finger_width_mm=30.0)
BASE_CFG = PackingConfig(tolerance_mm=0.0, height_margin_mm=0.0, min_support_ratio=0.7, branch_limit=6)

CASES = {
    'A: 지금 설정 (눕히기 끔)': BASE_CFG,
    'B: 눕히기 켬': replace(BASE_CFG, allow_tipping=True),
}


def describe(solution) -> str:
    lines = [f'  점수 {solution.score:.3f} · 부피 채움 {solution.utilization * 100:.0f}%']
    for p in solution.placements:
        x, y, z = p.pos_mm
        sx, sy, sz = p.size_mm
        pose = '눕힘' if p.tipped else '그대로'
        lines.append(f'  - {p.item.instance_id:9s} 자리 ({x:5.1f}, {y:5.1f}, {z:4.1f}) '
                     f'차지 {sx:.0f}×{sy:.0f}×{sz:.0f}  {pose}  잡는 폭 {p.grip_width_mm:.0f}')
    return '\n'.join(lines)


def main() -> None:
    for name, cfg in CASES.items():
        solutions = pack_items(ITEMS, BOX_1, GRIP, cfg)
        print(f'== {name}: 배치 {len(solutions)}개')
        if solutions:
            print(describe(solutions[0]))


if __name__ == '__main__':
    main()

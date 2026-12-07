"""작업대 실측 (2026-11-28 작업대 평면도) → 가짜 인지 물건 자리 · 기본 상자 자리."""
import math

import pytest

from packing_planner.ontology import load_product_seed, seed_paths
from packing_planner.sim_scene import inventory_to_scene
from packing_planner.workbench import (BOARD_X_MM, BOARD_Y_MM, BOX_ORIGIN_MM, HOLE_SLOTS, HOLES_MM, TABLE_Z_MM,
                                       on_board, table_z_at)

PRODUCTS = load_product_seed(*seed_paths())


def test_board_contains_all_holes_and_spacing():
    assert all(on_board(x, y) for x, y, _ in HOLES_MM.values())
    assert HOLES_MM[2][0] - HOLES_MM[1][0] == pytest.approx(150, abs=2)        # 1–2 150 mm
    assert HOLES_MM[1][1] - HOLES_MM[5][1] == pytest.approx(150, abs=2)        # 1–5 150 mm
    assert HOLES_MM[8][0] - HOLES_MM[17][0] == pytest.approx(50, abs=2)        # 17–8 50 mm
    assert BOARD_X_MM[1] - BOARD_X_MM[0] == 1200 and BOARD_Y_MM[1] - BOARD_Y_MM[0] == 650


def test_table_height_plane_fits_holes():
    for x, y, z in HOLES_MM.values():
        assert abs(table_z_at(x, y) - z) < 0.7
    assert 34.0 <= TABLE_Z_MM <= 36.1


def test_fake_perception_puts_items_on_holes_inside_board_and_reach():
    objs, warns = inventory_to_scene({"빼빼로": 1, "오레오": 1, "몽쉘": 1, "마이쮸": 1}, PRODUCTS)
    assert not any("밖" in w for w in warns)
    holes_xy = {(round(x), round(y)) for x, y, _ in HOLES_MM.values()}
    for o in objs:
        assert (round(o.x_m * 1000), round(o.y_m * 1000)) in holes_xy          # 홈 중심 위
        assert o.y_m < 0                                                        # 물건은 Y− 쪽
    tall = max(objs, key=lambda o: o.z_m)                                       # 세워 둔 몽쉘이 가장 가까운 홈
    assert tall.product_id == "P004" and (round(tall.x_m * 1000), round(tall.y_m * 1000)) == \
        (round(HOLES_MM[HOLE_SLOTS[0]][0]), round(HOLES_MM[HOLE_SLOTS[0]][1]))
    # 입력 순서가 달라도 같은 자리
    objs2, _ = inventory_to_scene({"마이쮸": 1, "몽쉘": 1, "오레오": 1, "빼빼로": 1}, PRODUCTS)
    assert sorted((o.product_id, o.x_m, o.y_m) for o in objs) == sorted((o.product_id, o.x_m, o.y_m) for o in objs2)


def test_rows_layout_still_available():
    objs, _ = inventory_to_scene({"빼빼로": 1}, PRODUCTS, layout="rows")
    assert objs[0].z_m == pytest.approx(0.034 + 0.0125)


def test_default_box_spot_on_board_and_above_table():
    x, y, z = BOX_ORIGIN_MM
    assert on_board(x + 170, y + 122.5, 170, 122.5)                              # 2-1호 340 × 245 도 판 안
    assert y > 0 and z == pytest.approx(TABLE_Z_MM)

"""실제 계획 노드와 같은 설정으로 계획 함수(create_plan)를 부른다. 계획 코드는 고치지 않고 import 만.

- 계획 코드: 작업 폴더 ws/src/packing_planner (= develop 16589c2 병합본)
- 설정: planner.yaml + 노드 기본값 (PlannerNode._load_config 를 그대로 사용)
- 상품 · 상자: config/mongo_seed.json · ontology_seed.json (DB 기준 시드, 다이제 · 초코비 · 초코픽 포함)
- 바꾼 것: phase (1 | 2), 작업대 배치 검사 끔 (물건을 많이 늘어놓기 위해),
  한 주문 최대 개수 max_items 5 → 30 (꽉 채우기 시험용). 나머지는 노드와 같음
- 주의: 물건이 exact_max_items(5) 를 넘으면 계획은 기본 방식(exact) 대신 EMS(빠른 한 번 채우기)를 씀
"""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import random
import sys

import yaml

PLANNER_SRC = Path.home() / 'ws_cobot2_pjt/cobot2/ws/src/packing_planner'
sys.path.insert(0, str(PLANNER_SRC))
from packing_planner.box_frame import box_poses_from_specs  # noqa: E402
from packing_planner.grasp import SceneObj  # noqa: E402
from packing_planner.ontology import load_box_seed, load_product_seed  # noqa: E402
from packing_planner.packing_planner_node import DEFAULTS, PlannerNode  # noqa: E402
from packing_planner.planner import create_plan  # noqa: E402
from packing_planner.transforms import quat_from_yaw  # noqa: E402

CONFIG_DIR = PLANNER_SRC / 'config'
PRODUCTS = load_product_seed(str(CONFIG_DIR / 'mongo_seed.json'), str(CONFIG_DIR / 'ontology_seed.json'))
BOXES = load_box_seed(str(CONFIG_DIR / 'mongo_seed.json'))
TABLE_X_M, TABLE_Y_M = (0.42, 0.68), (-0.33, -0.08)      # 작업대 (집을 수 있는 범위 안)


def _flatten(d: dict, prefix: str = '') -> dict:
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(_flatten(v, prefix + k + '.'))
        else:
            out[prefix + k] = v
    return out


TEST_MAX_ITEMS = 30


def planner_config(phase: int):
    """노드가 planner.yaml 로 만드는 설정과 같게. phase 와 max_items 만 바꾼다."""
    params = dict(DEFAULTS)
    params.update(_flatten(yaml.safe_load((CONFIG_DIR / 'planner.yaml').read_text())['planner']['ros__parameters']))
    params['phase'] = phase
    params['max_items'] = TEST_MAX_ITEMS
    cfg = PlannerNode._load_config(SimpleNamespace(_p=lambda name: params[name]))
    return replace(cfg, box_poses=box_poses_from_specs(BOXES), table_check='off')


def table_scene(product_ids: list[str], seed: int = 0) -> list[SceneObj]:
    """작업대에 물건을 무작위로 늘어놓은 인식 결과 (세운 자세 그대로, DB 크기)."""
    rnd = random.Random(seed)
    objs = []
    for k, pid in enumerate(product_ids):
        p = PRODUCTS[pid]
        x, y = rnd.uniform(*TABLE_X_M), rnd.uniform(*TABLE_Y_M)
        yaw = rnd.choice([0.0, 1.5708])
        size_m = (p.length_mm / 1000, p.width_mm / 1000, p.height_mm / 1000)
        objs.append(SceneObj(f'I{k}', pid, 0.95, x, y, 0.034 + p.height_mm / 2000, yaw, size_m,
                             quat_from_yaw(yaw), 'PR'))
    return objs


def plan(product_ids: list[str], box_id: str, phase: int, seed: int = 0):
    """사용자가 box_id 를 고른 주문 하나를 계획. PlanResult 반환."""
    order: dict[str, int] = {}
    for pid in product_ids:
        order[pid] = order.get(pid, 0) + 1
    return create_plan(order, table_scene(product_ids, seed), PRODUCTS, BOXES, planner_config(phase),
                       'simple', box_id)

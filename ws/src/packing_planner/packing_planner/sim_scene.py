"""시험용 가짜 인지 · 가짜 제어의 계산 부분 (ROS 없이 테스트 가능).

인지 노드(/perception/objects)와 제어 노드(/pack)가 생기기 전에 음성 → 계획 → 제어 흐름을 돌려 보기 위한 것.
실제 인지 · 제어가 생기면 쓰지 않는다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .bin_packing import GripperSpec
from .ontology import ProductInfo

STAND_ON_SIDE = (math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4))   # 로컬 x 축으로 90° → 짧은 변(로컬 y)이 위로
from .order_json import NAME_ALIAS_DEFAULT


@dataclass
class SimObject:
    instance_id: str
    product_id: str
    class_name: str
    x_m: float
    y_m: float
    z_m: float                      # 물체 중심 높이
    quat: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)   # 긴 변 = 선반 x 축


def resolve_name(name: str, products: dict[str, ProductInfo]) -> str:
    """'빼빼로' · '빼빼로 아몬드' · 'pepero_almond' → product_id. 모르면 ""."""
    n = NAME_ALIAS_DEFAULT.get(name.strip(), name.strip())
    if n in products:
        return n
    return next((pid for pid, p in products.items() if p.product_name == n), "")


def inventory_to_scene(inventory: dict[str, int], products: dict[str, ProductInfo],
                       origin_m: tuple[float, float] = (0.15, -0.18), row_width_mm: float = 360.0,
                       gap_mm: float = 40.0, table_z_m: float = 0.034,
                       grip: GripperSpec = GripperSpec()) -> tuple[list[SimObject], list[str]]:
    """선반 위 수량 {"빼빼로": 2} → 작업대에 줄지어 놓인 물체 목록 (선반 좌표계, Y− 방향으로 줄 바꿈).

    instance_id 는 입력이 같으면 항상 같다 (재인식해도 같은 물체로 보이게).
    기본 배치는 로봇 베이스(선반 원점 가정)에서 수평 0.65m 안: 이동 높이(~0.25m)까지 올려도 도달 724mm 안.
    눕히면 위에서 못 집는 물건(짧은 변 + 여유 > RG2 최대, 예: 몽쉘 110mm)은 옆으로 세워 둔다 (높이 쪽을 쥠)."""
    objs: list[SimObject] = []
    warnings: list[str] = []
    x_mm, row_y_mm, row_depth = 0.0, 0.0, 0.0
    k = 0
    for name, count in inventory.items():
        pid = resolve_name(name, products)
        if not pid:
            warnings.append(f"'{name}' 은 상품 목록에 없음 → 건너뜀 (있는 것: "
                            f"{', '.join(p.product_name for p in products.values())})")
            continue
        L, W, H = products[pid].local_dims()
        quat = (0.0, 0.0, 0.0, 1.0)
        if W + grip.open_margin_mm > grip.max_open_mm and H + grip.open_margin_mm <= grip.max_open_mm:
            quat, W, H = STAND_ON_SIDE, H, W                    # 바닥 L × H, 높이 W
            warnings.append(f"{products[pid].product_name}: 눕히면 못 집어서 옆으로 세워 둠 (높이 {H:.0f}mm)")
        for _ in range(int(count)):
            if x_mm > 0 and x_mm + L > row_width_mm:          # 줄 바꿈
                x_mm, row_y_mm, row_depth = 0.0, row_y_mm + row_depth + gap_mm, 0.0
            k += 1
            cx = origin_m[0] + (x_mm + L / 2.0) / 1000.0
            cy = origin_m[1] - (row_y_mm + W / 2.0) / 1000.0
            objs.append(SimObject(f"SIM-{k}", pid, pid, cx, cy, table_z_m + H / 2000.0, quat))
            x_mm += L + gap_mm
            row_depth = max(row_depth, W)
    return objs, warnings


@dataclass
class SimPackResult:
    success: bool
    message: str
    completed_ids: list[str] = field(default_factory=list)
    failed_item_id: str = ""
    failed_stage: str = ""
    reason_code: str = ""
    placed_actual: dict[str, tuple[float, float, float]] = field(default_factory=dict)


def simulate_pack(item_ids: list[str], corners_mm: list[tuple[float, float, float]],
                  fail_at: int = -1, reason: str = "GRASP_FAILED", offset_mm: float = 8.0) -> SimPackResult:
    """goal 의 물건을 순서대로 '실행'한다. fail_at 번째(0부터)에서 reason 으로 실패시킨다 (-1 이면 전부 성공)."""
    if fail_at < 0 or fail_at >= len(item_ids):
        return SimPackResult(True, f"{len(item_ids)}개 적재 완료 (시험용)", list(item_ids))
    done = list(item_ids[:fail_at])
    fid = item_ids[fail_at]
    stage = {"GRASP_FAILED": "grasp", "PLACE_OFFSET": "place", "IK_FAILED": "pre_place",
             "OUT_OF_REACH": "pre_place"}.get(reason, "grasp")
    res = SimPackResult(False, f"{fail_at + 1}번째 {fid} {reason} (시험용)", done, fid, stage, reason)
    if reason == "PLACE_OFFSET":                           # 놓았지만 틀어짐 → 실제 위치를 같이 보고
        x, y, z = corners_mm[fail_at]
        res.placed_actual[fid] = (x + offset_mm, y, z)
    return res

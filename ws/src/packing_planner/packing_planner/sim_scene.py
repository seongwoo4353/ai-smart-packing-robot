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
                       gap_mm: float = 40.0, table_z_m: float | None = None,
                       grip: GripperSpec = GripperSpec(), layout: str = "holes",
                       keepout: list | None = None) -> tuple[list[SimObject], list[str]]:
    """선반 위 수량 {"빼빼로": 2} → 작업대 위 물체 목록 (선반 좌표계 = 로봇 베이스).

    layout = "holes" (기본, 2026-11-28 작업대 실측): 물건 중심을 작업대 Y− 쪽 원형 홈(workbench.HOLE_SLOTS) 위에 둔다.
             홈에 맞춰 실제 물건을 놓으면 이 좌표와 같아진다. 높이는 그 자리 작업면 높이(table_z_at) 기준
             keepout: 피할 다각형 목록 (mm, 예: 상자 놓는 자리 box_frame.box_region). 물건끼리도 겹치지 않게 둔다
    layout = "rows": 이전 방식. origin_m 에서 X 로 줄지어 놓고 Y− 방향으로 줄 바꿈 (table_z_m 기본 0.034)

    instance_id 는 입력이 같으면 항상 같다 (재인식해도 같은 물체로 보이게).
    기본 배치는 로봇 베이스(선반 원점 가정)에서 수평 0.65m 안: 이동 높이(~0.25m)까지 올려도 도달 724mm 안.
    눕히면 위에서 못 집는 물건(짧은 변 + 여유 > RG2 최대, 예: 몽쉘 110mm)은 옆으로 세워 둔다 (높이 쪽을 쥠)."""
    if layout == "holes":
        return _scene_on_holes(inventory, products, grip, table_z_m, keepout or [])
    table_z_m = 0.034 if table_z_m is None else table_z_m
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


def _scene_on_holes(inventory: dict[str, int], products: dict[str, ProductInfo], grip: GripperSpec,
                    table_z_m: float | None, keepout: list) -> tuple[list[SimObject], list[str]]:
    from .box_frame import overlap, rect
    from .workbench import HOLE_SLOTS, HOLES_MM, on_board, table_z_at
    objs: list[SimObject] = []
    warnings: list[str] = []
    entries = []                                   # (작업대 위 높이, 이름, pid, 크기, 쿼터니언, 개수)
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
        entries.append((H, name, pid, (L, W, H), quat, int(count)))
    entries.sort(key=lambda e: (-e[0], e[2]))      # 키 큰 물건부터 가까운 홈 (같으면 상품 ID 순, 입력 순서와 무관)
    from .transforms import quat_from_yaw, quat_multiply
    gap = 10.0                                     # 이웃 물건 사이 최소 틈 (mm)
    used: set[int] = set()
    placed: list[tuple[float, float, float, float]] = []   # (x1, x2, y1, y2) mm

    def free(x, y, hx, hy) -> bool:
        return (on_board(x, y, hx, hy)
                and all(x + hx + gap <= a or b + gap <= x - hx or y + hy + gap <= c or d + gap <= y - hy
                        for a, b, c, d in placed)
                and not any(overlap(rect(x, y, hx, hy, 0.0), k) for k in keepout))   # 상자 놓는 자리 밖
    k = 0
    for _, name, pid, (L, W, H), quat, count in entries:
        for _ in range(count):
            spot = None
            for hole in HOLE_SLOTS:                # 가까운 홈부터, 그대로 → 90° 돌려서
                if hole in used:
                    continue
                x, y, _ = HOLES_MM[hole]
                for turn, (hx, hy) in ((False, (L / 2.0, W / 2.0)), (True, (W / 2.0, L / 2.0))):
                    if free(x, y, hx, hy):
                        spot = (hole, x, y, hx, hy, turn)
                        break
                if spot:
                    break
            if spot is None:
                warnings.append(f"{products[pid].product_name}: 작업대 홈에 겹치지 않는 자리(상자 놓는 자리 밖)가 없어 건너뜀")
                continue
            hole, x, y, hx, hy, turn = spot
            used.add(hole)
            placed.append((x - hx, x + hx, y - hy, y + hy))
            q = quat_multiply(quat_from_yaw(math.pi / 2), quat) if turn else quat
            k += 1
            zt = table_z_at(x, y) / 1000.0 if table_z_m is None else table_z_m
            objs.append(SimObject(f"SIM-{k}", pid, pid, x / 1000.0, y / 1000.0, zt + H / 2000.0, q))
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

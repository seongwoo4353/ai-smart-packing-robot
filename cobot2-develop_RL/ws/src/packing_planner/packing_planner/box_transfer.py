"""상자 운반 (2026-11-28): CV 가 본 상자 위치 → 무게중심 · 잡을 위치 → 빨간 테이프 자리(DB Box.corners)로 옮겨 놓기.

순서 (제어 /pack, place_method = "box_transfer", 물건 적재 전에 goal 하나로)
  그리퍼 열기(벽 두께 + 20) → 잡을 위치 위 → 내려감 → 닫기(벽을 쥠) → 들기
  → 테이프 자리 위 → 내려놓기 → 열기 → 물러나기 → 닫기

잡을 위치
  - 상자 무게중심 = 상자 가운데 (빈 상자, 고르다고 봄)
  - RG2 최대 110mm 라 상자 전체는 못 쥠 → **긴 벽의 가운데**를 위에서 쥔다 (무게중심을 지나는 짧은 축 위,
    기울어지게 하는 거리 = 너비 / 2 로 짧은 쪽). 두 긴 벽 중 로봇 베이스에 가까운 쪽
  - 손가락은 벽 두께 방향(상자 y)으로 닫힘. 쥐는 폭 = 벽 두께 (wall_mm, [확인 필요] 실측), 벌림 = 두께 + 20
  - 쥐는 높이 = 상자 윗면 − 쥐는 깊이 min(20, 0.6 × 높이) (물건과 같은 규칙)
놓을 자리
  - 상자 좌표계(테이프 자리) = DB corners 로 구한 BoxPose. 상자 가운데 = (L/2, W/2), 쥔 벽 가운데 = (L/2, −t/2) 또는 (L/2, W + t/2)

CV 입력: 인식 결과 중 product_id 가 상자 ID(B00x) 이거나 클래스 이름이 상자 이름(box_1 · box_2 · box_2-1 등)인 것.
  위치 = 상자 가운데 (선반 = 로봇 베이스, m), yaw = 상자 긴 변 방향.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .motion_tasks import PickPlaceTask, _grip_yaw_in_box
from .transforms import BoxPose, box_to_shelf, normalize_grip_yaw, quat_from_yaw

BOX_CLASS_ALIASES = ("box", "상자")


@dataclass(frozen=True)
class BoxTransferConfig:
    enabled: bool = True
    wall_mm: float = 5.0          # 상자 벽 두께 [확인 필요: 실측]
    open_margin_mm: float = 20.0
    max_open_mm: float = 110.0


def is_box_label(label: str, box_ids: dict[str, str]) -> str:
    """인식 이름 → 상자 ID (아니면 ""). box_ids = {이름 · post_no · box_id: box_id}."""
    if not label:
        return ""
    if label in box_ids:
        return box_ids[label]
    low = label.lower()
    return box_ids.get(low, "")


def box_label_map(specs) -> dict[str, str]:
    """BoxSpec 목록 → {box_id · box_name · 'box_' + post_no · post_no: box_id}."""
    out = {}
    for b in specs:
        bid = b.box_id
        for k in (bid, bid.lower(), getattr(b, "box_name", ""), f"box_{getattr(b, 'post_no', '')}"):
            if k:
                out[k] = bid
                out[k.lower()] = bid
    return out


def box_transfer_task(box_obj, inner_mm: tuple[float, float, float], target: BoxPose,
                      cfg: BoxTransferConfig = BoxTransferConfig(), sequence: int = 0) -> PickPlaceTask:
    """CV 상자(SceneObj: 가운데 x, y, z · yaw = 긴 변) → 상자 운반 작업 (PickPlaceTask, place_method box_transfer)."""
    L, W, H = max(inner_mm[0], inner_mm[1]), min(inner_mm[0], inner_mm[1]), inner_mm[2]
    t = cfg.wall_mm
    yaw = box_obj.yaw_rad
    c, s = math.cos(yaw), math.sin(yaw)
    # 두 긴 벽 가운데 (상자 가운데 기준 로컬 y = ±(W/2 + t/2)) 중 로봇 베이스에 가까운 쪽
    cands = []
    for sign in (+1, -1):
        oy = sign * (W / 2.0 + t / 2.0)
        x = box_obj.x_m + (-s * oy) / 1000.0
        y = box_obj.y_m + (c * oy) / 1000.0
        cands.append((math.hypot(x, y), sign, (x, y)))
    _, sign, (gx, gy) = min(cands)
    grip_box = (L / 2.0, W / 2.0 + sign * (W / 2.0 + t / 2.0), 0.0)          # 테이프 자리 상자 좌표계
    center_box = (L / 2.0, W / 2.0, 0.0)
    open_w = min(t + cfg.open_margin_mm, cfg.max_open_mm)
    return PickPlaceTask(
        sequence, f"BOX-{getattr(box_obj, 'product_id', 'box')}", getattr(box_obj, "product_id", "box"),
        (box_obj.x_m, box_obj.y_m, box_obj.z_m), tuple(box_obj.quat or quat_from_yaw(yaw)),
        normalize_grip_yaw(yaw + math.pi / 2), "width",                         # 벽 두께 방향 = 상자 y
        center_box, box_to_shelf(target, center_box), _grip_yaw_in_box(target.yaw, "y"), "y",
        (L, W, H), float(open_w), float(t), 0.0, False, "box_transfer",
        com_offset_mm=(0.0, 0.0, 0.0), grip_pick_xyz_m=(gx, gy, box_obj.z_m), grip_place_box_mm=grip_box,
        release_width_mm=float(open_w))

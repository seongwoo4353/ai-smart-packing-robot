"""카메라 측정 결과(robot_control.camera_scan.ScanResult) → /perception/objects 응답 값. ROS 없이 동작 (pytest).

좌표 약속 (docs/인터페이스.md 인식 결과, robot_control perception_adapter.py)
  frame_id  : shelf (= 로봇 BASE, 결정사항 선반 기준 좌표계)
  position  : m. x · y = 물건 바닥면 중심, z = 물건 **중심** 높이 (작업면 + 높이 ÷ 2)
  quaternion: z 축 회전만 (yaw). 물건 로컬 x = 긴 변 (length)
  class_name: YOLO 클래스 그대로, product_id: robot.yaml items.product_id (= DB product_name, 계획이 P00x 로 바꿈)
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass

# DB product_name → 음성 주문 이름 (음성 노드 수량 확인 /perception/inventory 용)
KOREAN = {"pepero_almond": "빼빼로", "peppero_almond": "빼빼로", "OREO_original": "오레오",
          "jelly_red": "마이쮸", "pie": "몽쉘"}


@dataclass
class SceneItem:
    instance_id: str
    class_name: str
    product_id: str
    confidence: float
    position_m: tuple[float, float, float]
    quat: tuple[float, float, float, float]
    dims_m: tuple[float, float, float]


def quat_from_yaw_deg(yaw_deg: float) -> tuple[float, float, float, float]:
    h = math.radians(yaw_deg) / 2.0
    return (0.0, 0.0, math.sin(h), math.cos(h))


def _confidence(label: str) -> float:
    """ScanObject.label 'OREO_original(0.93)' → 0.93."""
    m = re.search(r"\(([0-9.]+)\)\s*$", label or "")
    return float(m.group(1)) if m else 0.0


def _class_name(label: str) -> str:
    return re.sub(r"\([0-9.]+\)\s*$", "", label or "").strip()


def scene_from_scan(scan, table_z_mm: float, prefix: str = "CAM") -> list[SceneItem]:
    """통과한 물건만 (scan.items 와 accepted objects 는 같은 순서로 만들어진다: camera_scan.scan_items)."""
    accepted = [o for o in scan.objects if o.accepted]
    if len(accepted) != len(scan.items):
        raise ValueError(f"통과 물건 수가 다름: objects {len(accepted)} / items {len(scan.items)}")
    out = []
    for k, (obj, item) in enumerate(zip(accepted, scan.items), 1):
        length, width, height = item.size_mm
        cx, cy = item.center_mm
        out.append(SceneItem(
            instance_id=f"{prefix}-{k:03d}", class_name=_class_name(obj.label), product_id=item.product_id,
            confidence=_confidence(obj.label),
            position_m=(cx / 1000.0, cy / 1000.0, (table_z_mm + height / 2.0) / 1000.0),
            quat=quat_from_yaw_deg(item.yaw_deg), dims_m=(length / 1000.0, width / 1000.0, height / 1000.0)))
    return out


def inventory(items: list[SceneItem]) -> dict:
    """선반 위 수량 {"빼빼로": 2, ...} (음성 노드 count_check 형식)."""
    out: dict[str, int] = {}
    for it in items:
        name = KOREAN.get(it.product_id) or KOREAN.get(it.class_name) or it.product_id
        out[name] = out.get(name, 0) + 1
    return out


def stable_pick(signatures: list[tuple], needed: int) -> int:
    """연속으로 같은 목록이 needed 장이면 그 장의 번호, 없으면 -1 (scan_runner 와 같은 규칙, 빈 목록은 안 셈)."""
    run, last = 0, None
    for i, sig in enumerate(signatures):
        run = run + 1 if (sig and sig == last) else (1 if sig else 0)
        last = sig
        if run >= needed:
            return i
    return -1

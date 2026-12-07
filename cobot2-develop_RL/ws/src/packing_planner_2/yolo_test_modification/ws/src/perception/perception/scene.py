"""카메라 측정 결과(robot_control.camera_scan.ScanResult) → /perception/objects 응답 값. ROS 없이 동작 (pytest).

좌표 약속 (docs/인터페이스.md 인식 결과, robot_control perception_adapter.py)
  frame_id  : shelf (= 로봇 BASE, 결정사항 선반 기준 좌표계)
  position  : m. x · y = 물건 바닥면 중심, z = 물건 **중심** 높이 (작업면 + 높이 ÷ 2)
  quaternion: z 축 회전만 (yaw). 물건 로컬 x = 긴 변 (length)
  class_name: YOLO 클래스 그대로, product_id: robot.yaml items.product_id (= DB product_name, 계획이 P00x 로 바꿈)
  dims_m    : **카메라로 잰 값** (위에서 본 긴 변, 짧은 변, 잰 높이 = 윗면 − 작업면). 2026-11-29 결정:
              잰 값은 오검출 확인(계획 fp_reject_mm)과 놓인 방향(세워짐) 판단에만 쓰고, 적재 계산은 DB 크기
              (계획 planner.py [1단계]: 잰 값으로 위 축을 정한 뒤 DB 크기로 바꿈, use_measured_dims: true 의 뜻)
              잴 수 없으면 robot.yaml 크기
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass

# DB product_name → 음성 주문 이름 (음성 노드 수량 확인 /perception/inventory 용)
KOREAN = {"pepero_almond": "빼빼로", "peppero_almond": "빼빼로", "OREO_original": "오레오",
          "jelly_red": "마이쮸", "pie": "몽쉘", "Diget": "다이제", "chocoss": "초코송이",
          "chocob": "초코비", "chocopick": "초코픽"}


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


def measured_dims_mm(obj, table_z_mm: float, fallback: tuple[float, float, float]) -> tuple[float, float, float]:
    """ScanObject.measurement → (긴 변, 짧은 변, 높이) mm. 못 쟀거나 값이 이상하면 fallback (robot.yaml)."""
    m = getattr(obj, "measurement", None)
    if m is None:
        return fallback
    height = float(m.top_z_mm) - table_z_mm
    length, width = float(m.size_mm[0]), float(m.size_mm[1])
    if not all(math.isfinite(v) and v > 0 for v in (length, width, height)):
        return fallback
    return (length, width, height)


def local_dims_mm(item) -> tuple[float, float, float]:
    """누운 물건 (pose_quat 있음, 2026-12-03): 지금 자세 크기 (긴 변, 짧은 변, 높이) → 물건 로컬 축 (x, y, z) 순서 크기.
    계획이 쿼터니언으로 다시 돌려 높이 · 긴 변을 찾는다 (box_selector.measure_from_pose)."""
    x, y, z, w = item.pose_quat
    rot = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
           [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
           [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    up = max(range(3), key=lambda i: abs(rot[2][i]))
    r = math.radians(item.yaw_deg)
    flat = [i for i in range(3) if i != up]
    along = max(flat, key=lambda i: abs(rot[0][i] * math.cos(r) + rot[1][i] * math.sin(r)))
    out = [0.0, 0.0, 0.0]
    out[along], out[up] = item.size_mm[0], item.size_mm[2]
    out[[i for i in flat if i != along][0]] = item.size_mm[1]
    return tuple(out)


def scene_from_scan(scan, table_z_mm: float, prefix: str = "CAM") -> list[SceneItem]:
    """통과한 물건만 (scan.items 와 accepted objects 는 같은 순서로 만들어진다: camera_scan.scan_items).

    위치 z 는 robot.yaml 높이로 계산한 물건 중심 (제어 perception_adapter 가 이 값과 비교해 경고), 크기는 잰 값."""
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
            quat=tuple(item.pose_quat) if getattr(item, "pose_quat", None) else quat_from_yaw_deg(item.yaw_deg),
            dims_m=tuple(v / 1000.0 for v in (local_dims_mm(item) if getattr(item, "pose_quat", None)
                                               else measured_dims_mm(obj, table_z_mm, (length, width, height))))))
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


def edge_sides(bbox, image_shape, margin_px: int) -> list[str]:
    """바운딩박스가 화면 가장자리 margin 안에 걸친 쪽 (camera_scan.fully_visible 과 같은 기준)."""
    h, w = image_shape[:2]
    x1, y1, x2, y2 = bbox
    sides = []
    if x1 <= margin_px:
        sides.append("왼쪽")
    if x2 >= w - margin_px:
        sides.append("오른쪽")
    if y1 <= margin_px:
        sides.append("위")
    if y2 >= h - margin_px:
        sides.append("아래")
    return sides


def frame_report(dets, image_shape, margin_px: int) -> str:
    """한 장의 인식 결과를 한 줄로: 'peppero_almond 0.96, OREO_original 0.94(가장자리: 아래)'. 인식 실패 로그용."""
    if not dets:
        return "인식 0개"
    parts = []
    for d in dets:
        sides = edge_sides(d.bbox, image_shape, margin_px)
        parts.append(f"{d.class_name} {d.confidence:.2f}" + (f"(가장자리: {'·'.join(sides)})" if sides else ""))
    return ", ".join(parts)


# ---------------------------------------------------------------- 상품 크기: DB 우선, 없으면 robot.yaml (2026-11-29)
def db_item_sizes(items_cfg: dict, db_dict: dict) -> tuple[dict, list[str]]:
    """robot.yaml items(키 → product_id) + /ontology/dict 응답 → ({키: [긴 변, 짧은 변, 높이] mm}, DB 에 없는 product_id).

    DB size = [length, width, height] mm (db_server ontology_dict). 순서가 바뀌어 와도 위에서 본 긴 변을 앞으로."""
    sizes, missing = {}, []
    for kind, raw in items_cfg.items():
        pid = raw.get("product_id", "")
        size = (db_dict.get(pid) or {}).get("size")
        if not size or len(size) < 3 or not all(isinstance(v, (int, float)) and v > 0 for v in size[:3]):
            missing.append(pid)
            continue
        a, b, h = (float(v) for v in size[:3])
        sizes[kind] = [max(a, b), min(a, b), h]
    return sizes, missing


def apply_item_sizes(cfg_items: dict, yaml_items: dict, sizes: dict) -> None:
    """cfg_items(실제로 쓰는 설정)의 size_mm 를 DB 값으로, DB 에 없는 키는 robot.yaml 원본으로. size_source 표시."""
    for kind, raw in yaml_items.items():
        if kind in sizes:
            cfg_items[kind]["size_mm"], cfg_items[kind]["size_source"] = list(sizes[kind]), "DB"
        else:
            cfg_items[kind]["size_mm"], cfg_items[kind]["size_source"] = list(raw["size_mm"]), "robot.yaml"

"""파지 RL 용 물건 7종 표: 모양 · DB 크기 · 질량 · 작업대 위 안정 자세.

크기는 계획 파트 DB(mongo_seed.json) 를 그대로 쓴다. DB 에 weight_g 가 없어서 질량은 MASS_G 표를 쓴다.
안정 자세는 "어느 면이 바닥에 닿는가" 이며, 벽에 기대거나 비스듬히 놓인 경우는 다루지 않는다 (사용자 12-01).
180° 뒤집기(같은 면 위아래)는 같은 자세로 본다.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np

from .environment import SEED

# DB weight_g 가 비어 있어 여기 값을 쓴다. 사용자 실측 (12-01).
MASS_G = {
    "P001": 37.0,    # 아몬드 빼빼로
    "P002": 100.0,   # 오레오
    "P003": 48.0,    # jelly_red (사용자: 마이쮸 48 g. README 는 아이셔츄로 적혀 있음 → 이름 확인 필요)
    "P004": 225.0,   # 다이제
    "P005": 50.0,    # 초코송이
    "P006": 20.0,    # 초코비
    "P007": 45.0,    # 초코픽
}

# 충돌 모양 (environment._add_product 와 같음). 메시 물건의 반폭은 메시 꼭짓점 범위 (m).
SHAPE = {"P001": "box", "P002": "box", "P003": "box", "P004": "cylinder", "P005": "box",
         "P006": "hex", "P007": "frustum"}
MESH_HALF_EXTENTS_M = {"P006": (0.045, 0.039, 0.0645), "P007": (0.0325, 0.0325, 0.0605)}

_UPRIGHT = (1.0, 0.0, 0.0, 0.0)
_ROLL_90 = (np.sqrt(0.5), np.sqrt(0.5), 0.0, 0.0)    # 물건 x 축으로 90°: 폭(y) 방향이 위로
_PITCH_90 = (np.sqrt(0.5), 0.0, np.sqrt(0.5), 0.0)   # 물건 y 축으로 90°: 길이(x) 방향이 위로

# 자세 이름 → 물건 좌표에서의 회전 (w, x, y, z). 원기둥 · 육각 · 원뿔대의 "lying" 은 옆면이 바닥.
STABLE_POSES = {
    "P001": {"flat": _UPRIGHT, "side": _ROLL_90, "end": _PITCH_90},
    "P002": {"flat": _UPRIGHT, "end": _PITCH_90},           # 52 × 52 단면이라 side = flat
    "P003": {"flat": _UPRIGHT, "side": _ROLL_90},           # 12 mm 면으로 세우기는 불안정해서 뺌
    "P004": {"standing": _UPRIGHT, "lying": _ROLL_90},
    "P005": {"flat": _UPRIGHT, "side": _ROLL_90, "end": _PITCH_90},
    "P006": {"standing": _UPRIGHT, "lying": _ROLL_90},      # 육각 면(y = ±39 mm) 이 바닥
    "P007": {"standing": _UPRIGHT, "lying": _ROLL_90},      # 누우면 지름 차이로 약 6° 기울어 멈춤
}


@dataclass(frozen=True)
class GraspItem:
    """정책 · 로봇이 아는 물건 정보 (DB 값). 크기는 물건 좌표 x · y · z 방향 전체 길이 (m)."""

    product_id: str
    name: str
    shape: str
    size_m: tuple[float, float, float]
    mass_kg: float
    poses: dict[str, tuple[float, float, float, float]]

    def half_extents_m(self) -> np.ndarray:
        if self.product_id in MESH_HALF_EXTENTS_M:
            return np.array(MESH_HALF_EXTENTS_M[self.product_id])
        return np.array(self.size_m) / 2


def load_items(seed_path: Path = SEED) -> dict[str, GraspItem]:
    rows = {row["product_id"]: row for row in json.loads(seed_path.read_text(encoding="utf-8"))["products"]}
    return {pid: _grasp_item(rows[pid]) for pid in STABLE_POSES}


def _grasp_item(row: dict) -> GraspItem:
    pid = row["product_id"]
    size = tuple(row[key] / 1000 for key in ("length", "width", "height"))
    return GraspItem(pid, row["product_name"], SHAPE[pid], size, MASS_G[pid] / 1000, STABLE_POSES[pid])

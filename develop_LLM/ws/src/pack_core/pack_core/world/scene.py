"""장면 상태 (설계 4.2 의 S): 작업대 평면 + 상자형 물건들.

물건 하나 = 바닥이 수평인 직육면체. dims = (L 가장 긴 변, W, H 높이) mm, (x, y) = 바닥 중심 BASE mm,
yaw = L 축이 BASE x 에서 돈 각 (rad), z = 작업대에서 바닥까지 높이 (쌓였을 때).
원통 · 육각 · 원뿔대는 geom 꼭짓점 → 볼록 껍질 렌더로 나중에 늘린다 (지금 4종 과자는 모두 상자형).
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np


@dataclass(frozen=True)
class Obj:
    id: str
    dims: tuple[float, float, float]
    x: float
    y: float
    yaw: float = 0.0
    z: float = 0.0

    def moved(self, dx: float = 0.0, dy: float = 0.0, dyaw: float = 0.0) -> "Obj":
        return replace(self, x=self.x + dx, y=self.y + dy, yaw=self.yaw + dyaw)

    def corners_xy(self, margin: float = 0.0) -> np.ndarray:
        """위에서 본 네 꼭짓점 (4, 2), margin 만큼 넓힘."""
        hl, hw = self.dims[0] / 2 + margin, self.dims[1] / 2 + margin
        local = np.array([[hl, hw], [-hl, hw], [-hl, -hw], [hl, -hw]])
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        return local @ np.array([[c, s], [-s, c]]) + (self.x, self.y)


@dataclass
class Scene:
    table_z: float
    objects: list[Obj] = field(default_factory=list)

    def index(self, obj_id: str) -> int:
        for i, o in enumerate(self.objects):
            if o.id == obj_id:
                return i
        raise KeyError(obj_id)

    def get(self, obj_id: str) -> Obj:
        return self.objects[self.index(obj_id)]

    def with_obj(self, obj: Obj) -> "Scene":
        """같은 id 물건을 바꾼 새 장면 (없으면 추가)."""
        out = list(self.objects)
        try:
            out[self.index(obj.id)] = obj
        except KeyError:
            out.append(obj)
        return Scene(self.table_z, out)

    def without(self, obj_id: str) -> "Scene":
        return Scene(self.table_z, [o for o in self.objects if o.id != obj_id])

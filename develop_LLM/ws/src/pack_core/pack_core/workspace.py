"""작업 공간 = 작업대 평면도(docs/설계/작업대 평면도.html)의 실측 홈 18개가 덮는 영역만 쓴다.

실측 (닫힌 RG2 끝을 홈 중심에 댄 BASE 좌표, mm). Z 가 x 쪽으로 약 2 mm 올라가므로 작업대 높이는 평면으로 맞춘다
  table_z(x, y) = a x + b y + c   (최소제곱)
쓰는 곳
  - 자가 측정(calib): 이동 목표가 이 사각형 안인지 (SafetyBounds 와 함께)
  - 가상 세계 · 계획: 물건 · 상자 자리가 이 안인지, 작업대 높이
홈 자세 (설정 홈 J 0, 0, 90, 0, 90, 0) 의 그리퍼 끝 = ROBOT_HOME.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

HOLES: dict[int, tuple[float, float, float]] = {
    1: (275.26, 224.15, 34.16), 2: (426.11, 223.19, 34.23), 3: (576.88, 222.03, 34.57), 4: (713.40, 222.19, 35.69),
    5: (276.44, 75.81, 33.99), 6: (423.21, 72.33, 34.33), 7: (577.11, 72.39, 34.60), 17: (673.23, 76.40, 35.50),
    8: (724.14, 73.22, 35.14), 9: (274.10, -73.52, 34.26), 10: (426.49, -74.47, 34.35), 11: (574.26, -75.99, 34.64),
    18: (673.22, -77.82, 36.05), 12: (723.83, -75.62, 35.36), 13: (274.78, -218.37, 34.22),
    14: (424.78, -225.32, 34.28), 15: (573.35, -227.09, 35.01), 16: (695.42, -223.46, 36.08),
}
ROBOT_HOME = (367.41, 3.06, 219.28)


@dataclass(frozen=True)
class Workspace:
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    plane: tuple[float, float, float]     # a, b, c : z = a x + b y + c
    fit_rms_mm: float

    def table_z(self, x: float, y: float) -> float:
        a, b, c = self.plane
        return float(a * x + b * y + c)

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        return (self.x_min + margin <= x <= self.x_max - margin) and (self.y_min + margin <= y <= self.y_max - margin)

    def clamp(self, x: float, y: float, margin: float = 0.0) -> tuple[float, float]:
        return (float(np.clip(x, self.x_min + margin, self.x_max - margin)),
                float(np.clip(y, self.y_min + margin, self.y_max - margin)))

    @property
    def center(self) -> tuple[float, float]:
        return ((self.x_min + self.x_max) / 2, (self.y_min + self.y_max) / 2)

    def to_dict(self) -> dict:
        return {"x": [self.x_min, self.x_max], "y": [self.y_min, self.y_max], "plane": list(self.plane),
                "fit_rms_mm": self.fit_rms_mm, "holes": HOLES, "robot_home": ROBOT_HOME}


def from_holes(holes: dict[int, tuple[float, float, float]] = HOLES, margin_mm: float = 0.0) -> Workspace:
    """홈 중심들을 감싸는 사각형 (margin 만큼 안쪽으로) + 작업대 평면."""
    p = np.array(list(holes.values()), float)
    a = np.c_[p[:, 0], p[:, 1], np.ones(len(p))]
    coef, *_ = np.linalg.lstsq(a, p[:, 2], rcond=None)
    rms = float(np.sqrt(np.mean((a @ coef - p[:, 2]) ** 2)))
    return Workspace(float(p[:, 0].min() + margin_mm), float(p[:, 0].max() - margin_mm),
                     float(p[:, 1].min() + margin_mm), float(p[:, 1].max() - margin_mm),
                     (float(coef[0]), float(coef[1]), float(coef[2])), rms)


WORKSPACE = from_holes()

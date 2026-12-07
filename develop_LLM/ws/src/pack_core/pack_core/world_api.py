"""연결층 경계 (설계 5장 world_api): 실물(RosWorld) · 가상(pack_sim) 이 같은 함수를 갖는다.

자가 측정(calib) 이 쓰는 최소 함수만 여기 정한다. 좌표는 BASE mm, 시각은 s (단조 시계).
  joint_states 의 q 는 '관절값' 이지만, 자가 측정은 fk(q) 로 TCP 위치만 쓴다 (가상은 fk = 그대로).
음성 정지: stop_requested() 가 True 면 (/voice/command "stop") 측정 루틴은 즉시 stop() 하고 멈춘다.
"""
from __future__ import annotations

from typing import Protocol, Sequence

import numpy as np


class CalibWorld(Protocol):
    table_z: float                                     # 작업대 높이 (BASE z, mm). 실물: lower_until_contact 로 잼

    def now(self) -> float: ...
    def wait(self, seconds: float) -> None: ...
    def joint_states(self) -> list[tuple[float, np.ndarray]]: ...      # (찍힌 시각, q) 최근 것들, 시각 오름차순
    def fk(self, q: Sequence[float]) -> np.ndarray: ...                # q → TCP xyz (mm)
    def tcp(self) -> np.ndarray: ...
    def move_async(self, target_xyz: Sequence[float], speed_mm_s: float) -> float: ...   # 보낸 시각
    def stop(self) -> float: ...                                       # 보낸 시각
    def wrist_depth(self) -> tuple[np.ndarray, np.ndarray, float]: ... # (깊이 mm, T_base_cam, 찍힌 시각)
    def fixed_marker_pixel(self) -> np.ndarray | None: ...             # 고정 카메라에서 그리퍼 마커 픽셀 (실물: ArUco)
    def stop_requested(self) -> bool: ...                              # 음성 정지

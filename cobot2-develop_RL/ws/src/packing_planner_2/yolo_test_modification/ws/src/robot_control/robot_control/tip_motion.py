"""세워진 물건을 계획대로 눕혀 담기 (2026-12-02, B · E). ROS · DSR_ROBOT2 를 import 하지 않는다.

계획이 눕힌 배치(tipped, tip_axis = 상자에서 위를 향할 물건 로컬 축)를 보냈는데 작업대에는 세워져 있을 때:
  B. 작업대 멈춤턱 (station) : 세운 채 집어 멈춤턱 앞에 세움 → 닫은 손가락으로 윗부분을 밀어 넘어뜨림
                               → 넘어진 자리(예상)에서 다시 집어 계획 자리에 놓음
  E. 상자 안 (in_box)        : 계획 자리 바로 옆에 세운 채 놓음 → 윗부분을 밀어 계획 자리로 넘어뜨림
                               (넘어진 결과는 학습 루프가 CV 바닥 면적으로 계획과 비교해 점수에 반영)
mode: auto = 상자 안에 세울 자리 · 손가락 자리가 있으면 E, 없으면 B / station / in_box /
      push (yolo_real 1203) = E, 안 되면 작업대 제자리에서 밀어 넘어뜨리고 끝 → 계획이 다시 인식해 누운 채로 집음 (멈춤턱 불필요).
넘어지는 축: 앞 아래 모서리. 미는 거리 = 무게중심이 그 모서리를 넘을 만큼 + 여유 (계획 grasp.push_distance_mm 과 같음).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .grasp_geometry import tip_offset_mm, wrist_deg_for_close_dir
from .motion_steps import GRIPPER_OPEN, MOVE_JOINT, MOVE_LINE, Step, hub_step
from .task import ItemSpec, PlaceTarget
from .transforms import tool_down_posx


@dataclass(frozen=True)
class TipConfig:
    """robot.yaml tipping (없으면 꺼짐)."""
    enabled: bool = False
    mode: str = 'auto'                         # auto | station | in_box | push
    stopper_xy_mm: tuple = (360.0, 10.0)       # 작업대 멈춤턱 앞면 위 한 점 (BASE)
    push_deg: float = 0.0                      # 작업대에서 미는 방향 (BASE 각도)
    stopper_h_mm: float = 5.0
    push_height_ratio: float = 0.75            # 미는 높이 = 물건 높이 × 이 값
    finger_half_mm: float = 12.0               # 닫은 손가락 두께의 반 (미는 방향)
    approach_mm: float = 20.0                  # 밀기 전 물건 뒤에서 떨어진 거리
    push_margin_mm: float = 15.0               # 무게중심이 모서리를 넘은 뒤 더 미는 거리
    above_mm: float = 40.0                     # 밀기 시작점 위 접근 높이

    @classmethod
    def from_config(cls, cfg: dict) -> 'TipConfig':
        t = cfg.get('tipping') or {}
        if not t:
            return cls()
        return cls(bool(t.get('enabled', False)), str(t.get('mode', 'auto')),
                   tuple(float(v) for v in t.get('stopper_xy_mm', (360.0, 10.0))), float(t.get('push_deg', 0.0)),
                   float(t.get('stopper_h_mm', 5.0)), float(t.get('push_height_ratio', 0.75)),
                   float(t.get('finger_half_mm', 12.0)), float(t.get('approach_mm', 20.0)),
                   float(t.get('push_margin_mm', 15.0)), float(t.get('above_mm', 40.0)))


class TipError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


def push_distance_mm(width: float, height: float, push_h: float, margin: float) -> float:
    """무게중심이 앞 아래 모서리를 넘어가도록 미는 수평 거리."""
    return push_h * width / math.hypot(width, height) + margin


def _unit(deg: float) -> tuple[float, float]:
    r = math.radians(deg)
    return math.cos(r), math.sin(r)


def push_steps_at(center_xy, floor_z: float, d: float, h: float, push_deg: float, top_z: float,
                  tcfg: TipConfig, grasp_cfg, stage: str, slow_vel: float, hub: str, motion_cfg) -> list[Step]:
    """세워 둔 물건(바닥 중심 center_xy, 미는 방향 폭 d, 높이 h)을 push_deg 방향으로 밀어 넘어뜨리는 단계.
    손가락은 다 닫고, 닫힘 방향은 미는 방향과 90° (손가락 두 개가 나란히 넓게 닿음)."""
    ux, uy = _unit(push_deg)
    back = d / 2.0 + tcfg.finger_half_mm + tcfg.approach_mm
    sx, sy = center_xy[0] - ux * back, center_xy[1] - uy * back
    push_h = tcfg.push_height_ratio * h
    dist = tcfg.approach_mm + push_distance_mm(d, h, push_h, tcfg.push_margin_mm)
    ex, ey = sx + ux * dist, sy + uy * dist
    tip = tip_offset_mm(0.0, grasp_cfg)
    z = floor_z + push_h + tip
    above = max(top_z, floor_z + h) + tcfg.above_mm + tip
    wrist = wrist_deg_for_close_dir(push_deg + 90.0, grasp_cfg)
    return [
        Step('⤵ 그리퍼 닫기 (밀어 눕히기)', GRIPPER_OPEN, width_mm=0.0, stage=stage),
        Step('⤵ 물건 뒤 위', MOVE_JOINT, tuple(tool_down_posx(sx, sy, above, wrist)), stage=stage),
        Step('⤵ 미는 높이로', MOVE_LINE, tuple(tool_down_posx(sx, sy, z, wrist)), slow_vel, stage=stage),
        Step(f'⤵ 밀어 넘어뜨리기 ({dist:.0f} mm)', MOVE_LINE, tuple(tool_down_posx(ex, ey, z, wrist)), slow_vel,
             stage=stage),
        Step('⤵ 위로 빠지기', MOVE_LINE, tuple(tool_down_posx(ex, ey, above, wrist)), slow_vel, stage=stage),
        hub_step('⤵ 거점', hub, motion_cfg, stage),
    ]


def fallen_item(item_up: ItemSpec, size_local, k: int, center_xy, push_deg: float, grip_axis_obj: str) -> ItemSpec:
    """넘어진 뒤 예상 자세: 미는 방향으로 원래 높이 H, 옆으로 남은 수평 변 w, 높이 = 로컬 축 k.
    grip_axis_obj: 계획이 상자 안에서 쥐는 물건 로컬 축 (height = 원래 높이 변 = 미는 방향, 그 밖 = 옆 변)."""
    h_len, w, d = size_local[2], size_local[1 - k], size_local[k]
    long_along_push = h_len >= w
    yaw = push_deg if long_along_push else push_deg + 90.0
    close_along_push = grip_axis_obj == 'height'
    grip_axis = 'length' if close_along_push == long_along_push else 'width'
    return ItemSpec(name=item_up.name, product_id=item_up.product_id,
                    size_mm=(max(h_len, w), min(h_len, w), d), center_mm=tuple(center_xy), yaw_deg=yaw,
                    grip_force_n=item_up.grip_force_n, kind=item_up.kind, grip_axis=grip_axis)


def station_place(size_local, k: int, long_axis: int, table_z: float, tcfg: TipConfig) -> PlaceTarget:
    """멈춤턱 앞에 세워 놓을 자리: 로컬 축 k 가 미는 방향, 앞면이 멈춤턱에서 2 mm."""
    ux, uy = _unit(tcfg.push_deg)
    off = size_local[k] / 2.0 + 2.0
    c = (tcfg.stopper_xy_mm[0] - ux * off, tcfg.stopper_xy_mm[1] - uy * off)
    yaw = tcfg.push_deg if long_axis == k else tcfg.push_deg + 90.0
    return PlaceTarget(center_mm=c, floor_z_mm=table_z, yaw_deg=yaw, grip_close_deg=tcfg.push_deg + 90.0)


def station_fallen_xy(size_local, tcfg: TipConfig) -> tuple[float, float]:
    """넘어진 물건 중심 (예상): 멈춤턱 앞면에서 미는 방향으로 원래 높이의 반 + 1 mm."""
    ux, uy = _unit(tcfg.push_deg)
    off = size_local[2] / 2.0 + 1.0
    return tcfg.stopper_xy_mm[0] + ux * off, tcfg.stopper_xy_mm[1] + uy * off


def in_box_spot(gi, goal_items, inner, size_local, k: int, tcfg: TipConfig, release_mm: float):
    """상자 안에서 눕힐 자리 (E). → (상자 좌표 세울 중심 (x, y), 미는 상자 축 j, 부호) 또는 이유 문자열.
    조건: 계획 자리가 상자 바닥(z 0), 미는 방향으로 놓인 변이 원래 높이, 세울 자리 + 손가락 자리가 벽 · 먼저 놓인 물건과 안 겹침."""
    c, s = gi.place_center_box_mm, gi.placed_size_mm
    if c[2] > 1.0:
        return '계획 자리가 바닥이 아님 (위에 쌓는 눕힘은 작업대에서 눕힘)'
    h_len, d, w = size_local[2], size_local[k], size_local[1 - k]
    js = [j for j in (0, 1) if abs(s[j] - h_len) < 3.0]
    if not js:
        return '계획 크기에 원래 높이 변이 수평으로 없음'
    before = [o for o in goal_items if o.sequence < gi.sequence]
    for j in js:
        b = 1 - j
        lo, hi = c[j] - h_len / 2.0, c[j] + h_len / 2.0
        band = (c[b] - max(w, release_mm) / 2.0 - tcfg.finger_half_mm, c[b] + max(w, release_mm) / 2.0 + tcfg.finger_half_mm)
        if band[0] < 0 or band[1] > inner[b]:
            continue
        for sign in (1, -1):
            edge = lo if sign > 0 else hi
            up_c = edge - sign * d / 2.0
            need = edge - sign * (d + 2 * tcfg.finger_half_mm + tcfg.approach_mm)
            a0, a1 = min(edge, need), max(edge, need)
            if a0 < 0 or a1 > inner[j]:
                continue
            hit = False
            for o in before:
                oc, osz = o.place_center_box_mm, o.placed_size_mm
                if oc[2] < h_len and oc[j] - osz[j] / 2 < a1 and oc[j] + osz[j] / 2 > a0 \
                        and oc[b] - osz[b] / 2 < band[1] and oc[b] + osz[b] / 2 > band[0]:
                    hit = True
                    break
            if not hit:
                xy = [0.0, 0.0]
                xy[j], xy[b] = up_c, c[b]
                return (tuple(xy), j, sign)
    return '세울 자리 · 손가락 자리가 벽이나 먼저 놓인 물건과 겹침'

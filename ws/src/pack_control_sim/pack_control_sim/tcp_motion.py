"""/pack 작업(PickPlaceTask) → 로봇 TCP 경유점 (두산 posx: x, y, z [mm], A, B, C [deg, ZYZ]).

계획 파트가 만든 **제어 파트 참고 구현** (2026-11-27). 실제 값(작업면 높이, RG2 장착 방향, 선반 → 로봇 베이스 변환)은
제어 파트가 실측해 ControlConfig 로 바꾼다. 계산식은 docs/계획-제어_역할분담_TCP제어담당안.md 4장과 같다.

  보통 물건 (tipped = false)
    open → pre_grasp → grasp → close → lift → pre_place → place → open → retreat
  밀어서 세우기 · 눕히기 (tipped = true)
    open → pre_grasp → grasp → close → lift                     (tip_axis 쪽을 쥐고 집기)
    → station_pre → station_place → open → station_retreat      (멈춤턱 앞에 세워 놓기)
    → close → push_pre → push_start → push_end → push_retreat    (닫은 그리퍼로 밀어 넘어뜨리기)
    → [재인식 자리] → open → re_pre_grasp → re_grasp → close → re_lift (넘어진 물건 다시 잡기, 예측 위치)
    → pre_place → place → open → retreat

ROS · 두산 API 를 import 하지 않는다 (테스트 · RViz · 두산 공용).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from packing_planner.motion_tasks import PickPlaceTask
from packing_planner.transforms import Pose, normalize_grip_yaw, pose_to_posx, tool_down_quat


@dataclass(frozen=True)
class ControlConfig:
    """제어 파트가 실측해서 바꿀 값. 단위: m (위치), mm (높이 · 폭), deg."""
    shelf_to_base: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)  # 선반 원점의 로봇 베이스 좌표 x,y,z [m], yaw [deg] [확인 필요]
    table_z_m: float = 0.034                 # 작업면 높이 (선반 좌표계) — 제어 실측 34~36mm [확인 필요]
    box_pose: tuple[float, float, float, float] = (0.45, -0.30, 0.0, 0.0)  # goal 의 box_pose 가 우선. 없을 때만
    transit_clearance_mm: float = 80.0       # 이동 높이 여유
    grasp_depth_max_mm: float = 20.0         # 파지 깊이 = min(20, 0.6 × 높이)
    release_gap_mm: float = 2.0              # 놓을 때 바닥 위 띄우는 높이
    finger_axis: str = "y"                   # RG2 손가락이 닫히는 TCP 축 (x | y) [확인 필요]
    tool_b_deg: float = 180.0                # 툴이 아래를 향함
    station: tuple[float, float, float] = (0.40, -0.05, 0.0)   # 멈춤턱 x, y [m], 미는 방향 yaw [deg] [확인 필요]
    stopper_height_mm: float = 8.0
    push_height_ratio: float = 0.8
    push_margin_mm: float = 15.0
    push_approach_mm: float = 30.0
    reach_max_mm: float = 724.0              # 실측 도달 범위 끝 (구 근사, 최종 판단은 ikin)
    reach_min_mm: float = 200.0


@dataclass
class Step:
    name: str
    kind: str                                # move | gripper | perceive
    posx: list[float] = field(default_factory=list)   # move: 로봇 베이스 posx
    shelf_xyz_m: tuple[float, float, float] = (0.0, 0.0, 0.0)   # move: 같은 점 (선반 좌표계, RViz 표시용)
    width_mm: float = 0.0                    # gripper: 벌림 폭 (0 = 닫기)
    carrying: bool = False                   # 이 이동 동안 물건을 들고 있는지 (RViz 표시용)
    stage: str = ""                          # /pack feedback · failed_stage 에 쓸 단계 이름


@dataclass
class MotionPlan:
    instance_id: str
    steps: list[Step]
    unreachable_step: str = ""               # 도달 범위 밖 경유점 (있으면 실행 전에 OUT_OF_REACH 로 보고)
    place_shelf_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    place_yaw_rad: float = 0.0


def _grasp_depth(h_mm: float, cfg: ControlConfig) -> float:
    return min(cfg.grasp_depth_max_mm, 0.6 * h_mm)


def tcp_yaw(grip_line_yaw: float, cfg: ControlConfig) -> float:
    """손가락이 닫히는 선의 방향(선반 좌표계) → TCP yaw. RG2 장착 방향 보정 후 ±90° 로 정규화."""
    return normalize_grip_yaw(grip_line_yaw - (math.pi / 2 if cfg.finger_axis == "y" else 0.0))


def shelf_to_base(p: tuple[float, float, float], yaw: float, cfg: ControlConfig) -> tuple[tuple, float]:
    bx, by, bz, byaw = cfg.shelf_to_base
    c, s = math.cos(math.radians(byaw)), math.sin(math.radians(byaw))
    return (bx + c * p[0] - s * p[1], by + s * p[0] + c * p[1], bz + p[2]), yaw + math.radians(byaw)


def _move(name: str, shelf_xyz, yaw: float, cfg: ControlConfig, carrying=False, stage="") -> Step:
    base_xyz, base_yaw = shelf_to_base(shelf_xyz, yaw, cfg)
    q = tool_down_quat(base_yaw)
    posx = pose_to_posx(Pose(base_xyz, q))
    posx[4] = cfg.tool_b_deg if abs(abs(posx[4]) - 180.0) < 1e-6 else posx[4]
    return Step(name, "move", [round(v, 3) for v in posx], tuple(shelf_xyz), carrying=carrying, stage=stage or name)


def _grip(name: str, width: float, stage: str) -> Step:
    return Step(name, "gripper", width_mm=width, stage=stage)


def _box_to_shelf(box_pose, p_mm):
    x0, y0, z0, yaw = box_pose
    c, s = math.cos(yaw), math.sin(yaw)
    x, y, z = (v / 1000.0 for v in p_mm)
    return (x0 + c * x - s * y, y0 + s * x + c * y, z0 + z)


def plan_task(t: PickPlaceTask, box_pose: tuple[float, float, float, float], box_height_mm: float,
              table_max_h_mm: float, cfg: ControlConfig = ControlConfig()) -> MotionPlan:
    """작업 1개 → 경유점. box_pose = (x, y, z [m], yaw [rad]) 선반 좌표계 상자 내부 바닥 모서리."""
    h = t.height_mm                                         # 놓일 때 높이
    gd = _grasp_depth(h, cfg)
    box_top = box_pose[2] + box_height_mm / 1000.0
    obstacle = max(cfg.table_z_m + table_max_h_mm / 1000.0, box_top)
    px, py, pz = t.pick_xyz_m
    if not t.tipped:
        pick_h = h                                          # 작업대 위에서도 같은 자세 (z 축 회전만 다름)
    else:
        # 밀기 전 높이: pick_pose 가 물체 중심이면 (중심 z − 작업면) × 2, 아니면 수평 크기 중 작은 쪽 (예: 빼빼로 20)
        pick_h = (pz - cfg.table_z_m) * 2000.0
        if pick_h < 5.0:
            pick_h = min(t.placed_size_mm[0], t.placed_size_mm[1])
    steps: list[Step] = []

    def transit(hang_mm: float) -> float:
        return obstacle + (hang_mm + cfg.transit_clearance_mm) / 1000.0

    place_center = _box_to_shelf(box_pose, t.place_center_box_mm)
    place_yaw = tcp_yaw(t.place_grip_yaw_rad, cfg)
    pick_yaw = tcp_yaw(t.pick_grip_yaw_rad, cfg)

    if not t.tipped:
        gd_pick = _grasp_depth(pick_h, cfg)
        zt = transit(pick_h - gd_pick)
        steps += [_grip("open", t.open_width_mm, "grasp"),
                  _move("pre_grasp", (px, py, zt), pick_yaw, cfg),
                  _move("grasp", (px, py, cfg.table_z_m + (pick_h - gd_pick) / 1000.0), pick_yaw, cfg),
                  _grip("close", t.grip_width_mm, "grasp"),
                  _move("lift", (px, py, zt), pick_yaw, cfg, True)]
    else:
        # ---- 1) 집어서 멈춤턱 앞에 세워 놓기 (tip_axis 쪽 = 처음 쥐는 변)
        sx, sy, syaw_deg = cfg.station
        th = math.radians(syaw_deg)
        d = (math.cos(th), math.sin(th))
        L_push = h                                          # 넘어진 뒤 높이 = 미는 축 길이
        gd0 = _grasp_depth(pick_h, cfg)
        zt0 = transit(max(pick_h, L_push) - gd0)
        cxs, cys = sx - (L_push / 2 + 2) / 1000.0 * d[0], sy - (L_push / 2 + 2) / 1000.0 * d[1]
        station_yaw = tcp_yaw(th + math.pi / 2, cfg)        # 미는 축(= 쥐는 변)이 미는 방향을 보게
        steps += [_grip("open", min(110.0, t.open_width_mm + 40), "tip_grasp"),
                  _move("pre_grasp", (px, py, zt0), pick_yaw, cfg, stage="tip_grasp"),
                  _move("grasp", (px, py, cfg.table_z_m + (pick_h - gd0) / 1000.0), pick_yaw, cfg, stage="tip_grasp"),
                  _grip("close", 0.0, "tip_grasp"),
                  _move("lift", (px, py, zt0), pick_yaw, cfg, True, "tip_grasp"),
                  _move("station_pre", (cxs, cys, zt0), station_yaw, cfg, True, "tip_station"),
                  _move("station_place", (cxs, cys, cfg.table_z_m + (pick_h - gd0 + cfg.release_gap_mm) / 1000.0),
                        station_yaw, cfg, True, "tip_station"),
                  _grip("open", min(110.0, t.open_width_mm + 40), "tip_station"),
                  _move("station_retreat", (cxs, cys, zt0), station_yaw, cfg, stage="tip_station")]
        # ---- 2) 닫은 그리퍼로 뒤쪽 윗부분을 수평으로 밀기
        push_h = max(pick_h * cfg.push_height_ratio, cfg.stopper_height_mm + 10.0)
        dist = push_h * L_push / math.hypot(L_push, pick_h) + cfg.push_margin_mm
        back = (cxs - (L_push / 2) / 1000.0 * d[0], cys - (L_push / 2) / 1000.0 * d[1])
        pz_push = cfg.table_z_m + push_h / 1000.0
        a = cfg.push_approach_mm / 1000.0
        start = (back[0] - 0.005 * d[0], back[1] - 0.005 * d[1], pz_push)
        end = (start[0] + dist / 1000.0 * d[0], start[1] + dist / 1000.0 * d[1], pz_push)
        push_yaw = tcp_yaw(th, cfg)
        steps += [_grip("close", 0.0, "tip_push"),
                  _move("push_pre", (back[0] - a * d[0], back[1] - a * d[1], zt0), push_yaw, cfg, stage="tip_push"),
                  _move("push_start", start, push_yaw, cfg, stage="tip_push"),
                  _move("push_end", end, push_yaw, cfg, stage="tip_push"),
                  _move("push_retreat", (end[0], end[1], zt0), push_yaw, cfg, stage="tip_push"),
                  Step("perceive", "perceive", stage="tip_perceive")]
        # ---- 3) 넘어진 물건 다시 잡기 (예측 위치: 멈춤턱 + 원래 높이 / 2, 실제로는 재인식 값으로 바꿀 것)
        nx, ny = sx + (pick_h / 2) / 1000.0 * d[0], sy + (pick_h / 2) / 1000.0 * d[1]
        zt1 = transit(h - gd)
        re_yaw = place_yaw                                  # 다시 잡는 방향 = 상자 안 손가락 방향과 같은 선
        steps += [_grip("open", t.open_width_mm, "grasp"),
                  _move("re_pre_grasp", (nx, ny, zt1), re_yaw, cfg, stage="grasp"),
                  _move("re_grasp", (nx, ny, cfg.table_z_m + (h - gd) / 1000.0), re_yaw, cfg, stage="grasp"),
                  _grip("close", t.grip_width_mm, "grasp"),
                  _move("re_lift", (nx, ny, zt1), re_yaw, cfg, True, "lift")]

    zt = transit(h - gd)
    place_z = place_center[2] + (h - gd + cfg.release_gap_mm) / 1000.0
    steps += [_move("pre_place", (place_center[0], place_center[1], zt), place_yaw, cfg, True),
              _move("place", (place_center[0], place_center[1], place_z), place_yaw, cfg, True),
              _grip("open", t.open_width_mm, "place"),
              _move("retreat", (place_center[0], place_center[1], zt), place_yaw, cfg)]

    bad = ""
    for s in steps:
        if s.kind != "move":
            continue
        d_mm = math.dist(s.posx[:3], (0.0, 0.0, 0.0))
        if not cfg.reach_min_mm <= d_mm <= cfg.reach_max_mm:
            bad = s.name
            break
    return MotionPlan(t.instance_id, steps, bad, place_center, place_yaw)


def plan_all(tasks: list[PickPlaceTask], box_pose, box_inner_mm, cfg: ControlConfig = ControlConfig()) -> list[MotionPlan]:
    """goal 전체. 작업대 위 가장 높은 물건 높이로 이동 높이를 잡는다."""
    table_max = max((max(t.height_mm, (t.pick_xyz_m[2] - cfg.table_z_m) * 2000.0) for t in tasks), default=0.0)
    return [plan_task(t, box_pose, box_inner_mm[2], table_max, cfg) for t in tasks]

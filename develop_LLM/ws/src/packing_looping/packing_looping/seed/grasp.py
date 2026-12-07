"""배치 결과(box_frame) + 인식 결과(선반 좌표계) -> 물건별 TCP 경유 자세 6개.

2026-11-27: 실제 TCP 자세 · 손목 회전은 제어가 계산한다. 이 파일의 자세는 계획 안에서만 쓴다
  (도달 거리 대략 검사, 선반 Y− 검사, 미리 보기). /pack 으로는 보내지 않는다.

    pre_grasp -> grasp -> lift  (파지)
    pre_place -> place -> retreat (적재)

모든 출력 자세는 선반 기준 좌표계(결정사항: Y축 음(-) 방향 사용).
제어 파트가 로봇 베이스 좌표로 바꿀 때는 TF(선반 -> base_link)를 쓴다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from ..planning.bin_packing import Box, GripperSpec, Placement
from .transforms import BoxPose, Pose, box_to_shelf, normalize_grip_yaw, tool_down_quat


@dataclass(frozen=True)
class MotionConfig:
    table_z_m: float = 0.034                # 작업면 높이. 제어 실측 Z 34~36mm (선반 좌표계 = BASE 가정) [확인 필요]
    transit_clearance_mm: float = 80.0
    release_gap_mm: float = 2.0
    finger_axis: str = "x"                  # RG2 손가락이 닫히는 도구 축. 2026-11-28 실물 실험으로 "x" (계획 미리 보기 · 도달 검사용)
    robot_base_in_shelf_m: tuple[float, float, float] = (0.0, 0.0, 0.0)  # [확인 필요] 보정 후 값
    reach_max_mm: float = 724.0             # 제어 실측 도달 범위 끝 (작업대 평면도 X 274~724) [확인 필요]
    reach_min_mm: float = 200.0
    enforce_negative_y: bool = True         # 결정사항: 선반 좌표계 Y− 영역에서만 작업


@dataclass(frozen=True)
class SceneObj:
    """선반 좌표계로 변환된 인식 결과."""
    instance_id: str
    product_id: str
    confidence: float
    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float                          # 물건 긴 변(로컬 x) 방향
    dims_m: tuple[float, float, float] = (0.0, 0.0, 0.0)   # 인지 측정 치수 (물건 좌표계 x, y, z)
    quat: tuple[float, float, float, float] | None = None   # 인지 측정 자세 (x, y, z, w)
    perception_result_id: str = ""                           # [FK] PerceptionResult.perception_result_id


@dataclass
class PlannedItem:
    sequence: int
    placement: Placement
    instance_id: str
    product_id: str
    poses: dict[str, Pose]
    open_width_mm: float                    # 집으러 내려갈 때 벌림 (기본 최대 110, 2026-11-28)
    grip_width_mm: float
    reachable: bool
    unreachable_pose: str = ""
    warnings: list[str] = field(default_factory=list)
    pick_obj: SceneObj | None = None        # 집을 물체 (인지 결과). /pack 의 pick_pose 로 보낸다
    # 무게중심 · 그리퍼 위치 (2026-11-28, grip_point.py)
    com_offset_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)   # 무게중심 − 중심 (물건 로컬 x = 긴 변, y, z)
    grip_offset_mm: tuple[float, float] = (0.0, 0.0)              # 그리퍼 TCP − 중심 (물건 로컬 x, y)
    com_box_mm: tuple[float, float, float] | None = None          # 상자 안 무게중심 (상자 좌표계)
    com_local_mm: tuple[float, float, float] | None = None        # 상품 좌표계 무게중심 (DB X=길이 · Y=너비 · Z=높이 기준, 원점 최소 모서리)
    grip_place_box_mm: tuple[float, float, float] | None = None   # 놓을 때 그리퍼 수평 위치 (상자 좌표계, z = 바닥 높이)
    release_width_mm: float = 0.0           # 상자 안에서 놓을 때 벌림 (쥐는 폭 + 20, 최대 110). 0 = open_width_mm
    tool_push: object | None = None          # tool_push.ToolPush: 손가락 자리가 없어 도구로 밀어 넣을 때 (2026-11-27)


POSE_NAMES = ("pre_grasp", "grasp", "lift", "pre_place", "place", "retreat")


def _grip_line_yaw(item_yaw: float, grip_axis_local: int) -> float:
    return item_yaw + (0.0 if grip_axis_local == 0 else math.pi / 2)


def _tcp_yaw(grip_line_yaw: float, finger_axis: str) -> float:
    offset = math.pi / 2 if finger_axis == "y" else 0.0
    return normalize_grip_yaw(grip_line_yaw - offset)


def is_reachable(p: tuple[float, float, float], cfg: MotionConfig) -> bool:
    """로봇 베이스 축(J1)에서 손끝(TCP)까지 **수평 거리**가 reach_min ~ reach_max 안인지.

    2026-11-29: 3차원 거리 → 수평 거리 (제어 robot.yaml safety.reach_max_mm 과 같은 기준).
      이전에는 집으러 갈 때 높이를 상자 높이로 잡아 거리에 넣어서, 같은 물건도 높은 상자(2호)일 때만 '도달 불가'가 됐다.
    높이 방향 한도(팔 길이)와 역기구학은 제어가 실행 전에 검사하고, 안 되면 OUT_OF_REACH 로 돌려준다."""
    bx, by, _ = cfg.robot_base_in_shelf_m
    d = math.hypot(p[0] - bx, p[1] - by) * 1000.0
    return cfg.reach_min_mm <= d <= cfg.reach_max_mm


def plan_item_motion(sequence: int, pl: Placement, obj: SceneObj, box: Box, box_pose: BoxPose,
                     grip: GripperSpec, cfg: MotionConfig, max_table_item_h_mm: float,
                     tipping: "TippingConfig | None" = None) -> PlannedItem:
    if pl.tipped:
        if tipping is None or not tipping.enabled:
            raise ValueError(f"{pl.item.instance_id}: 눕힌 배치인데 눕히기(밀기) 기능이 꺼져 있음")
        return plan_tipped_motion(sequence, pl, obj, box, box_pose, grip, cfg, tipping, max_table_item_h_mm)

    h = pl.item.dims_mm[2]
    gd = grip.grasp_depth_for(h)
    box_top_z = box_pose.z + box.inner_mm[2] / 1000.0
    obstacle_top = max(cfg.table_z_m + max_table_item_h_mm / 1000.0, box_top_z)
    transit_z = obstacle_top + (h - gd + cfg.transit_clearance_mm) / 1000.0

    grasp_z = cfg.table_z_m + (h - gd) / 1000.0  # 높이는 온톨로지 크기로 계산
    q_pick = tool_down_quat(_tcp_yaw(_grip_line_yaw(obj.yaw_rad, pl.grip_axis_local), cfg.finger_axis))

    # 무게중심을 지나는 수직선 위를 쥔다 (쥐는 축 방향은 그리퍼가 가운데로 맞추므로 0, 다른 수평 축만 옮김)
    from .grip_point import com_in_box, grip_offset_local, pick_grip_point, place_grip_point_box
    com_off = tuple(pl.item.com_offset_mm)
    g_off = grip_offset_local(pl.item.dims_mm, com_off, pl.grip_axis_local, grip.finger_width_mm)
    gx, gy, _ = pick_grip_point((obj.x_m, obj.y_m, obj.z_m), obj.yaw_rad, g_off)
    cx, cy, _ = place_grip_point_box(pl.pos_mm, pl.size_mm, pl.axes, g_off)
    px, py, pz = box_to_shelf(box_pose, (cx, cy, pl.pos_mm[2] + h - gd + cfg.release_gap_mm))
    item_yaw = box_pose.yaw + math.radians(pl.yaw_in_box_deg)
    q_place = tool_down_quat(_tcp_yaw(_grip_line_yaw(item_yaw, pl.grip_axis_local), cfg.finger_axis))

    poses = {
        "pre_grasp": Pose((gx, gy, transit_z), q_pick),
        "grasp": Pose((gx, gy, grasp_z), q_pick),
        "lift": Pose((gx, gy, transit_z), q_pick),
        "pre_place": Pose((px, py, transit_z), q_place),
        "place": Pose((px, py, pz), q_place),
        "retreat": Pose((px, py, transit_z), q_place),
    }
    bad = next((n for n in POSE_NAMES if not is_reachable(poses[n].position, cfg)), "")
    # 쥐는 폭 = DB 크기 (무게중심을 지나는 선에서 손가락이 닫히는 방향의 물건 길이, Item.grip_width)
    # 벌림 = 쥐는 폭 + 여유 20 (최대 110) 으로 열고 내려가 → 쥐는 폭까지 닫아서 잡는다
    open_w = grip.approach_open_mm(pl.grip_width_mm)
    return PlannedItem(sequence, pl, obj.instance_id, pl.item.product_id, poses, open_w,
                       pl.grip_width_mm, reachable=not bad, unreachable_pose=bad, pick_obj=obj,
                       release_width_mm=grip.release_open_mm(pl.grip_width_mm),
                       com_offset_mm=com_off, grip_offset_mm=g_off,
                       com_box_mm=com_in_box(pl.pos_mm, pl.size_mm, pl.axes, com_off),
                       com_local_mm=tuple(d / 2.0 + o for d, o in zip(pl.item.dims_mm, com_off)),
                       grip_place_box_mm=(cx, cy, pl.pos_mm[2]))


# =============================================================================================
# 밀어서 눕히기 (push-topple, 비파지 조작) — 기본 off (TippingConfig.enabled=False)
#
# 순서 (물건 하나)
#   T1 처음 위치에서 위로 집기          tip_pre_grasp → tip_grasp → tip_lift
#   T2 밀기 스테이션에 세워 놓기         station_pre → station_place → station_retreat (놓기)
#      스테이션 = 작업대에 고정한 낮은 멈춤턱. 물건의 '미는 방향 앞쪽 아래 모서리'가 멈춤턱에 닿게 놓는다
#   T3 그리퍼를 닫고 뒤쪽 윗부분을 수평으로 밀기  push_pre → push_start → push_end → push_retreat
#      멈춤턱이 아래 모서리의 미끄러짐을 막아 → 그 모서리를 축으로 90° 넘어간다
#   T4 (제어) 다시 인식 → 넘어진 물건을 위에서 다시 잡기   pre_grasp → grasp → lift  (재파지)
#   T5 상자에 넣기                     pre_place → place → retreat
#
# 넘어지는 조건 (멈춤턱 없이 마찰만 쓸 때): 마찰계수 μ > 미는 방향 폭 / (2 × 미는 높이)
#   멈춤턱이 있으면 미끄러짐이 막혀 미는 높이가 멈춤턱보다 높기만 하면 넘어간다.
# 밀어야 하는 거리: 무게중심이 축(앞 아래 모서리)을 넘을 때까지 = h · w / √(w² + H²) + 여유
# 넘어진 뒤 예상 자세: 원래 위를 향하던 면이 미는 방향을 향하고, 미는 축이 아래를 향함.
#   위치는 예측값이고 실제로는 어긋날 수 있으므로 T4 전에 반드시 재인식한다 [확인 필요: 실험]
# 쓰면 안 되는 물건: 취급주의·귀중품(충격), 원통·구(굴러감), 비정형 → planner 에서 대상 제외
# =============================================================================================
@dataclass(frozen=True)
class TippingConfig:
    enabled: bool = True                                    # 기본 on (2026-11-27 계획): 보통 자세로 실패하면 밀어서 세우기 · 눕히기
    # 세우기 규칙 (2026-11-28): 눕힌 자세(가로 · 세로)로 먼저 계획하고, 세우면 **더 작은 상자**에 들어갈 때만 세운다
    #   (눕혀서는 어느 상자에도 안 들어가면 세운 계획을 씀). True 면 처음부터 6방향을 모두 같은 기준으로 비교
    all_faces: bool = False
                                                            #   False 면 이전처럼 보통 자세로 안 될 때만 방향을 바꿈
    method: str = "push"                                    # 밀어서 넘어뜨리기
    station: tuple[float, float, float] = (0.40, -0.05, 0.0)  # 멈춤턱 중심 x, y (m), 미는 방향 yaw (deg). 도달 724mm 안 가정값 [확인 필요]
    stopper_height_mm: float = 8.0                          # 멈춤턱 높이 [확인 필요]
    push_height_ratio: float = 0.8                          # 미는 높이 = 물건 높이 × 0.8
    push_margin_mm: float = 15.0                            # 무게중심이 축을 넘은 뒤 더 미는 거리
    approach_offset_mm: float = 30.0                        # 밀기 전 물건 뒤에서 떨어진 거리
    closed_width_mm: float = 0.0                            # 밀 때 그리퍼 폭 (닫음)


TIP_STEP_NAMES = ("tip_pre_grasp", "tip_grasp", "tip_lift",
                  "station_pre", "station_place", "station_retreat",
                  "push_pre", "push_start", "push_end", "push_retreat")


def push_distance_mm(push_width: float, height: float, push_h: float, margin: float) -> float:
    """무게중심이 앞 아래 모서리를 넘어가도록 밀어야 하는 수평 거리."""
    return push_h * push_width / math.hypot(push_width, height) + margin


def plan_tipped_motion(sequence: int, pl: Placement, obj: SceneObj, box: Box, box_pose: BoxPose,
                       grip: GripperSpec, cfg: MotionConfig, tcfg: TippingConfig,
                       max_table_item_h_mm: float) -> PlannedItem:
    """눕혀야 하는 배치(pl.tipped)의 전체 자세: T1~T3 는 tip 자세, T4·T5 는 표준 6개 자세 자리에."""
    dims = pl.item.dims_mm                    # 원래(세운) 로컬 치수 L, W, H
    up_new = pl.axes[2]                       # 넘어진 뒤 위를 향하는 로컬 축 (0 또는 1) = 미는 축
    push_axis = up_new
    other = 1 - push_axis                     # 넘어져도 방향이 그대로인 수평 축 (0 또는 1)
    L_push, H0 = dims[push_axis], dims[2]
    th = math.radians(tcfg.station[2])        # 미는 방향
    d = (math.cos(th), math.sin(th))
    sx, sy = tcfg.station[0], tcfg.station[1]

    # ---- T1: 처음 위치에서 위로 집기 (세운 상태, 로컬 0/1 중 잡을 수 있는 축)
    g0 = min((g for g in (0, 1) if pl.item.grip_width(g) + grip.open_margin_mm <= grip.max_open_mm),
             key=lambda g: pl.item.grip_width(g), default=None)
    if g0 is None:
        raise ValueError(f"{pl.item.instance_id}: 세운 상태에서 잡을 수 있는 방향 없음")
    gd0 = grip.grasp_depth_for(H0)
    box_top_z = box_pose.z + box.inner_mm[2] / 1000.0
    obstacle = max(cfg.table_z_m + max(max_table_item_h_mm, H0) / 1000.0, box_top_z)
    transit = lambda hang_mm: obstacle + (hang_mm + cfg.transit_clearance_mm) / 1000.0
    z_up = transit(H0 - gd0)
    q0 = tool_down_quat(_tcp_yaw(_grip_line_yaw(obj.yaw_rad, g0), cfg.finger_axis))
    grasp0_z = cfg.table_z_m + (H0 - gd0) / 1000.0

    # ---- T2: 스테이션에 세워 놓기. 미는 축을 미는 방향에 맞추고, 앞 아래 모서리를 멈춤턱에 붙임
    yaw_station = th - (0.0 if push_axis == 0 else math.pi / 2)        # 로컬 push 축이 d 방향
    cxs = sx - (L_push / 2.0 + 2.0) / 1000.0 * d[0]
    cys = sy - (L_push / 2.0 + 2.0) / 1000.0 * d[1]
    qs = tool_down_quat(_tcp_yaw(_grip_line_yaw(yaw_station, g0), cfg.finger_axis))
    place_s_z = cfg.table_z_m + (H0 - gd0 + cfg.release_gap_mm) / 1000.0

    # ---- T3: 닫은 그리퍼로 뒤쪽 윗부분을 수평으로 밀기
    push_h = max(H0 * tcfg.push_height_ratio, tcfg.stopper_height_mm + 10.0)
    dist = push_distance_mm(L_push, H0, push_h, tcfg.push_margin_mm)
    back = (cxs - (L_push / 2.0) / 1000.0 * d[0], cys - (L_push / 2.0) / 1000.0 * d[1])
    qp = tool_down_quat(th)                                            # 손가락 면이 미는 방향을 보게
    pz = cfg.table_z_m + push_h / 1000.0
    off = tcfg.approach_offset_mm / 1000.0
    push_pre = (back[0] - off * d[0], back[1] - off * d[1], z_up)
    push_start = (back[0] - 0.005 * d[0], back[1] - 0.005 * d[1], pz)
    push_end = (push_start[0] + dist / 1000.0 * d[0], push_start[1] + dist / 1000.0 * d[1], pz)

    # ---- 넘어진 뒤 예상 자세: 앞 아래 모서리(멈춤턱)를 축으로 90°
    #      원래 z 축 → 미는 방향, push 축 → 아래, other 축 → 그대로 (yaw_station 기준 방향 유지)
    H_new = L_push
    cx_new = sx + (H0 / 2.0) / 1000.0 * d[0]
    cy_new = sy + (H0 / 2.0) / 1000.0 * d[1]
    ang = {2: th, other: yaw_station + (0.0 if other == 0 else math.pi / 2)}   # 수평 로컬 축의 세계 각도

    # ---- T4: 넘어진 물건을 위에서 다시 잡기 (잡는 축 = pl.grip_axis_local, 수평 축 중 하나)
    g = pl.grip_axis_local
    gd = grip.grasp_depth_for(H_new)
    q_re = tool_down_quat(_tcp_yaw(ang[g], cfg.finger_axis))
    grasp_z = cfg.table_z_m + (H_new - gd) / 1000.0
    z_up2 = transit(H_new - gd)

    # ---- T5: 상자에 넣기. 상자 x 축에 로컬 axes[0] 이 오도록
    cx = pl.pos_mm[0] + pl.size_mm[0] / 2.0
    cy = pl.pos_mm[1] + pl.size_mm[1] / 2.0
    px, py, pz2 = box_to_shelf(box_pose, (cx, cy, pl.pos_mm[2] + H_new - gd + cfg.release_gap_mm))
    line_place = box_pose.yaw + (0.0 if g == pl.axes[0] else math.pi / 2)
    q_place = tool_down_quat(_tcp_yaw(line_place, cfg.finger_axis))

    poses = {
        "tip_pre_grasp": Pose((obj.x_m, obj.y_m, z_up), q0),
        "tip_grasp": Pose((obj.x_m, obj.y_m, grasp0_z), q0),
        "tip_lift": Pose((obj.x_m, obj.y_m, z_up), q0),
        "station_pre": Pose((cxs, cys, z_up), qs),
        "station_place": Pose((cxs, cys, place_s_z), qs),
        "station_retreat": Pose((cxs, cys, z_up), qs),
        "push_pre": Pose(push_pre, qp),
        "push_start": Pose(push_start, qp),
        "push_end": Pose(push_end, qp),
        "push_retreat": Pose((push_end[0], push_end[1], z_up), qp),
        "pre_grasp": Pose((cx_new, cy_new, z_up2), q_re),
        "grasp": Pose((cx_new, cy_new, grasp_z), q_re),
        "lift": Pose((cx_new, cy_new, z_up2), q_re),
        "pre_place": Pose((px, py, z_up2), q_place),
        "place": Pose((px, py, pz2), q_place),
        "retreat": Pose((px, py, z_up2), q_place),
    }
    bad = next((n for n, p in poses.items() if not is_reachable(p.position, cfg)), "")
    open_w = grip.approach_open_mm(pl.grip_width_mm)
    pi = PlannedItem(sequence, pl, obj.instance_id, pl.item.product_id, poses, open_w, pl.grip_width_mm,
                     reachable=not bad, unreachable_pose=bad, pick_obj=obj,
                     release_width_mm=grip.release_open_mm(pl.grip_width_mm))
    pi.warnings.append(f"밀어서 눕힘: 로컬 {'xy'[push_axis]}축 방향으로 {dist:.0f}mm 밀기 (높이 {push_h:.0f}mm), "
                       f"재인식 후 재파지")
    return pi

"""/pack goal (PackingPlan) → 제어 실행 계획. ROS · DSR_ROBOT2 를 import 하지 않는다.

계획이 보내는 것 (PackingItem, 배열 순서 = 넣는 순서)
  pick_pose            : 인지가 준 물체 중심 (선반 좌표계 m, 쿼터니언)
  place_center_mm      : 상자 안 놓일 바닥면 중심 (상자 좌표계 mm, z = 놓일 바닥 높이)
  grip_axis_on_object  : 물건의 어느 변을 쥘지 ('length' = 로컬 x, 'width' = 로컬 y)
  grip_axis_in_box     : 상자 안에서 손가락이 닫히는 방향 ('x' | 'y')
  tipped · tip_axis    : 밀어서 세우기 · 눕히기 → 아직 동작이 없어 UNSUPPORTED (ABORTED 로 보고)
  place_method         : "push_down"(몽쉘 밀어 놓기) · "tool_push"(도구로 밀어 넣기) → 아직 동작이 없어 UNSUPPORTED.
                         tool_push 는 최종 자리에 손가락이 못 들어간다는 뜻이라, 그대로 놓으면 충돌한다
                         2026-11-29 개선 4: pack_server -p finger_push:=line | force 면 tool_push 를
                         '내려놓을 자리에 놓고 → 손가락 오므려 → 밀어 넣기' 로 실행 (finger_push.py). 기본 off
  gripper_open_width_mm    : 집으러 내려갈 때 벌림 (계획 기본 110). 작업대 옆 물건에 손가락이 닿으면
                             쥐는 폭 + 20 으로 줄이고 경고 (fingers_clear_on_table)
  gripper_release_width_mm : 상자 안에서 놓을 때 벌림 (쥐는 폭 + 20). 없으면 (예전 계획) 쥐는 폭 + 20
  use_grip_point · grip_point_pick_m · grip_point_place_mm : 무게중심 쪽 쥐는 점 (11-28).
                             집는 점은 물건 좌표 오프셋으로 바꿔 두어 카메라 보정 뒤에도 따라간다

제어가 정하는 것: TCP 자세 6개 · 접근점 높이 · 경로 (grasp_geometry · motion_steps, 집기 시험과 같은 코드)

상자 위치 (robot.yaml pack.box_frame)
  plan   : goal 의 box_pose · box_inner_mm (계획이 DB Box.corners 로 계산) [기본, 2026-11-29]. 사용자가 고른 상자가
           robot.yaml 에 없어도 실행. robot.yaml 에 실측한 같은 상자가 있으면 모서리 · yaw 를 비교해 경고만.
           벽 윗면 = max(계획 바닥 + 내부 높이 + 여유, robot.yaml 실측 벽 윗면)
  config : robot.yaml 실측 상자 (box · other_boxes). goal 상자가 거기 없으면 실행하지 않음 (상자 불일치)

미리 검사 (움직이기 전, 물건 순서대로)
  변환 · 그리퍼 폭 · 안전 검사 · (vision 이면) 촬영 자세까지 계산해 보고, 처음 안 되는 물건 k 에서 멈춘다.
  → 0 ~ k−1 번째는 실행하고, k 번째를 failed_item_id 로 보고한다 (make_result 규칙: 실패 물건 = 성공한 다음 물건).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

from .box_layout import BoxSpec, configured_boxes
from .dsr_safe import SafetyError, SafetyLimits, check_task
from .finger_push import (FingerPushConfig, FingerPushError, base_direction, check_push_steps,
                          finger_push_steps, item_at, need_behind_mm, push_task_for,
                          wall_gap_behind_mm)
from .grasp_geometry import (GraspConfig, GraspError, build_pick_place_task,
                             fingers_clear_on_table, local_obstacle_top_mm, open_width_mm)
from .motion_steps import MotionConfig, pick_place_steps, pick_steps, transfer_steps
from .pack_result import PackFailure
from .perception_adapter import PerceptionConfig, PerceptionError, footprint_axes, resolve_kind
from .pick_test import PlannedPick, add_look_pose
from .push import PushConfig
from .task import ItemSpec, PlaceTarget
from .transforms import quat_to_matrix, wrap_deg
from .vision_refine import VisionConfig, VisionError

LOCAL_AXIS = {'length': 0, 'width': 1, 'height': 2}


class PackItemError(Exception):
    """goal 의 물건 1개를 실행 계획으로 바꿀 수 없다."""

    def __init__(self, code: str, stage: str, message: str):
        super().__init__(f'{code}: {message}')
        self.code = code
        self.stage = stage


# ---------------------------------------------------------------- goal 읽기
@dataclass(frozen=True)
class GoalItem:
    """PackingItem 1개 (msg 타입과 떨어뜨려 pytest 로 시험할 수 있게)."""
    sequence: int
    instance_id: str
    product_id: str
    pick_xyz_mm: tuple[float, float, float]
    pick_quat: tuple[float, float, float, float]
    place_center_box_mm: tuple[float, float, float]
    placed_size_mm: tuple[float, float, float]
    yaw_in_box_deg: float
    grip_axis_on_object: str
    grip_axis_in_box: str
    open_width_mm: float
    grip_width_mm: float
    tipped: bool = False
    place_method: str = ''
    release_width_mm: float = 0.0
    use_grip_point: bool = False
    grip_point_pick_mm: tuple[float, float] = (0.0, 0.0)     # 선반(BASE) 좌표
    grip_point_place_mm: tuple[float, float] = (0.0, 0.0)    # 상자 좌표
    # tool_push (2026-11-29 개선 4): 먼저 내려놓을 자리 · 미는 축 · 방향 · 거리 (상자 좌표계 mm)
    release_center_box_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
    push_axis_in_box: str = ''
    push_dir: int = 0
    push_distance_mm: float = 0.0

    @classmethod
    def from_msg(cls, it) -> 'GoalItem':
        p, q = it.pick_pose.pose.position, it.pick_pose.pose.orientation
        c, s = it.place_center_mm, it.placed_size_mm
        gp = getattr(it, 'grip_point_pick_m', None)
        gq = getattr(it, 'grip_point_place_mm', None)
        return cls(int(it.sequence), it.instance_id, it.product_id,
                   (p.x * 1000.0, p.y * 1000.0, p.z * 1000.0), (q.x, q.y, q.z, q.w),
                   (c.x, c.y, c.z), (s.x, s.y, s.z), float(it.yaw_in_box_deg),
                   it.grip_axis_on_object, it.grip_axis_in_box,
                   float(it.gripper_open_width_mm), float(it.gripper_grip_width_mm),
                   bool(it.tipped),
                   place_method=str(getattr(it, 'place_method', '') or ''),
                   release_width_mm=float(getattr(it, 'gripper_release_width_mm', 0.0) or 0.0),
                   use_grip_point=bool(getattr(it, 'use_grip_point', False)),
                   grip_point_pick_mm=(gp.x * 1000.0, gp.y * 1000.0) if gp else (0.0, 0.0),
                   grip_point_place_mm=(gq.x, gq.y) if gq else (0.0, 0.0),
                   **_tool_push_fields(it))

    def at_release(self) -> 'GoalItem':
        """tool_push: 최종 자리 대신 '내려놓을 자리' 에 놓는 goal (쥐는 점도 같이 옮김)."""
        from dataclasses import replace
        dx = self.release_center_box_mm[0] - self.place_center_box_mm[0]
        dy = self.release_center_box_mm[1] - self.place_center_box_mm[1]
        gq = (self.grip_point_place_mm[0] + dx, self.grip_point_place_mm[1] + dy)
        return replace(self, place_center_box_mm=self.release_center_box_mm, grip_point_place_mm=gq)


def _tool_push_fields(it) -> dict:
    rc = getattr(it, 'release_center_mm', None)
    if str(getattr(it, 'place_method', '') or '') != 'tool_push' or rc is None:
        return {}
    return {'release_center_box_mm': (float(rc.x), float(rc.y), float(rc.z)),
            'push_axis_in_box': str(getattr(it, 'push_axis_in_box', '') or ''),
            'push_dir': int(getattr(it, 'push_dir', 0) or 0),
            'push_distance_mm': float(getattr(it, 'push_distance_mm', 0.0) or 0.0)}


@dataclass(frozen=True)
class BoxFrame:
    """상자 좌표계 (내부 바닥 최소 모서리 원점) → BASE."""
    corner_mm: tuple[float, float]
    floor_z_mm: float
    yaw_deg: float
    wall_top_z_mm: float
    source: str

    @classmethod
    def from_config(cls, cfg: dict, box_id: str = '') -> 'BoxFrame':
        """robot.yaml 실측 상자 (box_id 가 없거나 모르는 값이면 기본 box)."""
        raw = configured_boxes(cfg).get(box_id, cfg['box'])
        box = BoxSpec.from_dict(raw)
        return cls(box.inner_corner_mm, box.floor_z_mm, float(raw.get('yaw_deg', 0.0)),
                   box.wall_top_z_mm, f"config {raw.get('name', '')}")

    @classmethod
    def from_plan(cls, plan) -> 'BoxFrame':
        bp = plan.box_pose
        q = bp.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        floor = bp.position.z * 1000.0
        return cls((bp.position.x * 1000.0, bp.position.y * 1000.0), floor, yaw,
                   floor + float(plan.box_inner_mm.z), 'plan')

    def describe(self) -> str:
        x, y = self.corner_mm
        return (f'{self.source} (모서리 {x:.1f}, {y:.1f}, 바닥 {self.floor_z_mm:.1f}, '
                f'벽 윗면 {self.wall_top_z_mm:.1f}, yaw {self.yaw_deg:.2f}°)')

    def to_base_xy(self, x_mm: float, y_mm: float) -> tuple[float, float]:
        c, s = math.cos(math.radians(self.yaw_deg)), math.sin(math.radians(self.yaw_deg))
        return (self.corner_mm[0] + c * x_mm - s * y_mm, self.corner_mm[1] + s * x_mm + c * y_mm)


def uses_plan_box(cfg: dict) -> bool:
    """상자 위치 · 크기를 계획 goal 값으로 쓰는지 (robot.yaml pack.box_frame: plan)."""
    return cfg['pack']['box_frame'] == 'plan'


def box_frame_for(plan, cfg: dict) -> tuple[BoxFrame, list[str]]:
    """pack.box_frame 에 따라 상자 좌표계를 고르고, 다른 쪽 값과 다르면 경고."""
    measured_id = match_box_id(plan, cfg)
    measured = BoxFrame.from_config(cfg, measured_id) if measured_id else None
    from_plan = BoxFrame.from_plan(plan)
    if not uses_plan_box(cfg):
        chosen = measured or BoxFrame.from_config(cfg)
        return chosen, frame_differences(chosen, from_plan, cfg)
    if measured is None:
        return _with_wall_top(from_plan, None, cfg), [
            f'상자 {getattr(plan, "box_id", "")}: robot.yaml 에 실측 없음 → 계획 box_pose 만 사용 '
            f'({from_plan.describe()})']
    return _with_wall_top(from_plan, measured, cfg), frame_differences(from_plan, measured, cfg)


def _with_wall_top(frame: BoxFrame, measured: BoxFrame | None, cfg: dict) -> BoxFrame:
    """계획 값의 벽 윗면은 '바닥 + 내부 높이' 라 바닥 두께만큼 낮음 → 여유를 더하고, 실측이 더 높으면 실측."""
    top = frame.wall_top_z_mm + float(cfg['pack']['plan_wall_top_margin_mm'])
    if measured is not None:
        top = max(top, measured.wall_top_z_mm)
    return replace(frame, wall_top_z_mm=top)


def frame_differences(chosen: BoxFrame, other: BoxFrame, cfg: dict) -> list[str]:
    """쓰는 상자 좌표와 다른 쪽(계획 · 실측) 이 모서리 · yaw 로 많이 다르면 경고 문장."""
    warnings = []
    gap = math.hypot(chosen.corner_mm[0] - other.corner_mm[0],
                     chosen.corner_mm[1] - other.corner_mm[1])
    if gap > float(cfg['pack']['box_mismatch_warn_mm']):
        warnings.append(f'상자 모서리: {chosen.source} ({chosen.corner_mm[0]:.0f}, '
                        f'{chosen.corner_mm[1]:.0f}) · {other.source} ({other.corner_mm[0]:.0f}, '
                        f'{other.corner_mm[1]:.0f}) 가 {gap:.0f} mm 다름 → {chosen.source} 사용')
    yaw_gap = abs(wrap_deg(chosen.yaw_deg - other.yaw_deg))
    if yaw_gap > float(cfg['pack']['box_yaw_warn_deg']):
        warnings.append(f'상자 yaw: {chosen.source} {chosen.yaw_deg:.2f}° · {other.source} '
                        f'{other.yaw_deg:.2f}° 가 {yaw_gap:.2f}° 다름 → {chosen.source} 사용')
    return warnings


def plan_box_problem(plan) -> str:
    """계획 상자 값을 쓸 때: 내부 크기가 비었으면 이유, 괜찮으면 ''."""
    inner = plan.box_inner_mm
    if min(float(inner.x), float(inner.y), float(inner.z)) <= 0.0:
        return (f'상자 {getattr(plan, "box_id", "")}: 계획 box_inner_mm '
                f'{inner.x:.0f}×{inner.y:.0f}×{inner.z:.0f} 가 비어 있음')
    return ''


def match_box_id(plan, cfg: dict) -> str:
    """goal 상자에 맞는 robot.yaml 상자 id. box_id 가 같고 내부 크기도 맞으면 그것,
    box_id 가 없거나 모르면 내부 크기로 찾음. 없으면 ''."""
    inner = plan.box_inner_mm
    got = (float(inner.x), float(inner.y), float(inner.z))
    tol = float(cfg['pack']['box_size_tol_mm'])

    def size_ok(raw):
        return all(abs(a - float(b)) <= tol for a, b in zip(got, raw['inner_mm']))
    boxes = configured_boxes(cfg)
    wanted = str(getattr(plan, 'box_id', '') or '')
    if wanted in boxes and size_ok(boxes[wanted]):
        return wanted
    return next((box_id for box_id, raw in boxes.items() if size_ok(raw)), '')


def box_size_mismatch(plan, cfg: dict) -> str:
    """goal 상자가 robot.yaml 에 실측해 둔 어느 상자와도 맞지 않으면 이유, 맞으면 ''.

    제어는 robot.yaml 에 실측한 상자 위치에 놓으므로, 모르는 상자로 계획했으면
    엉뚱한 자리에 놓게 된다 → 실행하지 않고 보고한다.
    """
    if match_box_id(plan, cfg):
        return ''
    inner = plan.box_inner_mm
    known = ', '.join(f"{k}({v['name']} {'×'.join(str(int(x)) for x in v['inner_mm'])})"
                      for k, v in configured_boxes(cfg).items())
    return (f'상자 불일치: 계획 {getattr(plan, "box_id", "")} 내부 '
            f'{inner.x:.0f}×{inner.y:.0f}×{inner.z:.0f} mm 는 robot.yaml 에 실측한 상자 [{known}] 에 없음 '
            f'→ 그 상자를 실측해 other_boxes 에 넣거나 계획 상자를 바꾸기')


# ---------------------------------------------------------------- 물건 1개 변환
def pick_item_spec(gi: GoalItem, pcfg: PerceptionConfig, allow_tool_push: bool = False) -> ItemSpec:
    """pick_pose + 상품 크기(robot.yaml) → ItemSpec (계획이 고른 쥐는 변 포함)."""
    if gi.tipped:
        raise PackItemError('UNSUPPORTED', 'pre_grasp',
                            f'{gi.instance_id}: 밀어서 세우기(tipped) 동작은 아직 없음')
    if gi.place_method and not (allow_tool_push and gi.place_method == 'tool_push'):
        raise PackItemError('UNSUPPORTED', 'pre_place',
                            f'{gi.instance_id}: place_method {gi.place_method!r} 동작은 아직 없음 '
                            f'(tool_push 는 최종 자리에 손가락이 못 들어가 그대로 놓으면 충돌)')
    try:
        kind, product_id = resolve_kind(gi.product_id, '', pcfg)
    except PerceptionError as e:
        raise PackItemError(e.code, 'pre_grasp', str(e)) from e
    raw = pcfg.items[kind]
    try:
        fp = footprint_axes(quat_to_matrix(gi.pick_quat), tuple(float(v) for v in raw['size_mm']))
    except PerceptionError as e:
        raise PackItemError(e.code, 'pre_grasp', f'{gi.instance_id}: {e}') from e
    axis = LOCAL_AXIS.get(gi.grip_axis_on_object)
    if axis is None or axis == fp.up_axis:
        raise PackItemError('ABORTED', 'grasp', f'{gi.instance_id}: grip_axis_on_object '
                                                f'{gi.grip_axis_on_object!r} 를 위에서 쥘 수 없음')
    center = gi.pick_xyz_mm[:2]
    return ItemSpec(name=gi.instance_id, product_id=product_id, size_mm=fp.size_mm,
                    center_mm=center, yaw_deg=fp.yaw_deg,
                    grip_force_n=float(raw.get('grip_force_n', 0.0)), kind=kind,
                    grip_axis='length' if axis == fp.long_axis else 'width',
                    grip_offset_mm=grip_offset_local(gi, center, fp.yaw_deg))


def grip_offset_local(gi: GoalItem, center: tuple[float, float], yaw_deg: float) -> tuple:
    """계획 grip_point_pick − 물체 중심 (BASE) → 물건 좌표 (긴 변, 짧은 변). use_grip_point 가 아니면 0."""
    if not gi.use_grip_point:
        return (0.0, 0.0)
    dx, dy = gi.grip_point_pick_mm[0] - center[0], gi.grip_point_pick_mm[1] - center[1]
    yaw = math.radians(yaw_deg)
    return (dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw))


def place_target_for(gi: GoalItem, frame: BoxFrame) -> PlaceTarget:
    """place_center_mm (상자 좌표계) → BASE PlaceTarget. 손가락은 grip_axis_in_box 방향으로 닫힌 채 놓는다."""
    if gi.grip_axis_in_box not in ('x', 'y'):
        raise PackItemError('ABORTED', 'pre_place',
                            f'{gi.instance_id}: grip_axis_in_box {gi.grip_axis_in_box!r}')
    x, y, z = gi.place_center_box_mm
    close = frame.yaw_deg + (0.0 if gi.grip_axis_in_box == 'x' else 90.0)
    grip_xy = frame.to_base_xy(*gi.grip_point_place_mm) if gi.use_grip_point else None
    return PlaceTarget(center_mm=frame.to_base_xy(x, y), floor_z_mm=frame.floor_z_mm + z,
                       yaw_deg=wrap_deg(frame.yaw_deg + gi.yaw_in_box_deg), grip_close_deg=close,
                       grip_xy_mm=grip_xy)


def approach_open_for(gi: GoalItem, item: ItemSpec, neighbors: list[ItemSpec],
                      cfg: GraspConfig) -> tuple[float, list[str]]:
    """집으러 내려갈 때 벌림: 계획 값(보통 110). 옆 물건에 손가락이 닿으면 쥐는 폭 + 여유로 줄임."""
    narrow = open_width_mm(item.grip_span_mm, cfg)
    wanted = min(gi.open_width_mm, cfg.max_open_mm)
    if wanted <= narrow:
        return narrow, []
    hits = fingers_clear_on_table(item, neighbors, wanted, cfg)
    if not hits:
        return wanted, []
    note = (f'{gi.instance_id}: 벌림 {wanted:.0f} 이면 손가락이 {", ".join(hits)} 에 닿음 → '
            f'{narrow:.0f} 로 줄임')
    still = fingers_clear_on_table(item, neighbors, narrow, cfg)
    if still:
        note += f' (그래도 {", ".join(still)} 와 가까움 — 작업대 배치 확인)'
    return narrow, [note]


def width_warnings(gi: GoalItem, item: ItemSpec, tol_mm: float) -> list[str]:
    """계획이 보낸 폭과 제어가 robot.yaml 크기로 계산한 폭 비교 (경고만, 실행은 제어 값)."""
    out = []
    if abs(gi.grip_width_mm - item.grip_span_mm) > tol_mm:
        out.append(f'{gi.instance_id}: 계획 쥐는 폭 {gi.grip_width_mm:.0f} · 제어 '
                   f'{item.grip_span_mm:.0f} mm (robot.yaml 크기) 다름 → 제어 값 사용')
    in_box = gi.placed_size_mm[0 if gi.grip_axis_in_box == 'x' else 1]
    if abs(in_box - item.grip_span_mm) > tol_mm:
        out.append(f'{gi.instance_id}: 상자 {gi.grip_axis_in_box}축 크기 {in_box:.0f} 가 쥐는 변 '
                   f'{item.grip_span_mm:.0f} mm 와 다름 (놓는 방향 확인 필요)')
    return out


# ---------------------------------------------------------------- goal 전체
@dataclass
class GoalPlan:
    """실행할 계획. picks 는 앞에서부터 실행할 수 있는 물건, failure 는 그다음 물건이 안 되는 이유."""
    task_ids: list[str]
    picks: list[PlannedPick] = field(default_factory=list)
    failure: PackFailure | None = None
    warnings: list[str] = field(default_factory=list)
    box_frame: BoxFrame | None = None


def plan_goal(plan, cfg: dict, vision: bool | None = None) -> GoalPlan:
    """PackingPlan msg (또는 같은 속성 객체) → GoalPlan."""
    goal_items = [GoalItem.from_msg(it) for it in plan.items]
    ids = [gi.instance_id for gi in goal_items]
    result = GoalPlan(ids)
    if len(set(ids)) != len(ids):
        result.failure = PackFailure.from_error(ids[0], 'pre_grasp', 'ABORTED',
                                                f'instance_id 중복: {ids}')
        return result
    frame, warnings = box_frame_for(plan, cfg)
    result.box_frame, result.warnings = frame, warnings
    mismatch = plan_box_problem(plan) if uses_plan_box(cfg) else box_size_mismatch(plan, cfg)
    if mismatch and goal_items:
        result.failure = PackFailure.from_error(ids[0], 'pre_place', 'ABORTED', mismatch)
        return result
    if vision is None:
        vision = bool(cfg['vision']['enabled'])

    pcfg = PerceptionConfig.from_config(cfg)
    fcfg = FingerPushConfig.from_config(cfg)
    specs = _convert_all(goal_items, pcfg, fcfg.enabled)
    grasp_cfg, limits = GraspConfig.from_config(cfg), SafetyLimits.from_config(cfg)
    motion_cfg = MotionConfig.from_config(cfg)
    vision_cfg = VisionConfig.from_config(cfg) if vision else None
    neighbor_gap = float(cfg['approach']['neighbor_gap_mm'])
    tol = float(cfg['pack']['grip_width_warn_mm'])

    for k, gi in enumerate(goal_items):
        try:
            item = specs[k]
            if isinstance(item, PackItemError):
                raise item
            result.warnings.extend(width_warnings(gi, item, tol))
            finger_push = gi.place_method == 'tool_push' and fcfg.enabled
            if finger_push and vision_cfg is not None:
                raise PackItemError('UNSUPPORTED', 'pre_place',
                                    f'{gi.instance_id}: 손가락 밀기(finger_push)는 손목 카메라 보정(vision)과 '
                                    f'같이 쓰지 않음')
            place = place_target_for(gi.at_release() if finger_push else gi, frame)
            # 아직 작업대에 남은 물건 (k 번째부터) 만 집는 자리 장애물
            remaining = [s for s in specs[k:] if isinstance(s, ItemSpec)]
            pick_obstacle = local_obstacle_top_mm(item, remaining, grasp_cfg, neighbor_gap)
            approach_open, notes = approach_open_for(gi, item, remaining, grasp_cfg)
            result.warnings.extend(notes)
            task = build_pick_place_task(item, place, pick_obstacle, frame.wall_top_z_mm, grasp_cfg,
                                         pick_hub='table_hub', place_hub='box_hub',
                                         approach_open_mm=approach_open,
                                         release_open_mm=gi.release_width_mm or None)
            check_task(task, limits)
            if finger_push:
                steps = pick_steps(task, motion_cfg) + transfer_steps(task, motion_cfg) + \
                    _finger_push_part(gi, item, place, task, frame, plan, cfg, fcfg, grasp_cfg,
                                      motion_cfg, limits)
                result.warnings.append(f'{gi.instance_id}: 손가락 밀기 ({fcfg.mode}) — 내려놓을 자리 '
                                       f'{tuple(round(v) for v in gi.release_center_box_mm[:2])} → '
                                       f'{gi.push_axis_in_box}{"+" if gi.push_dir > 0 else "−"} '
                                       f'{gi.push_distance_mm:.0f} mm')
            else:
                steps = pick_place_steps(task, motion_cfg)
            pick = PlannedPick(gi.instance_id, task, steps, item, place, pick_obstacle,
                               frame.wall_top_z_mm)
            if vision_cfg is not None:
                add_look_pose(pick, limits, vision_cfg, motion_cfg)
        except (PackItemError, SafetyError) as e:
            result.failure = PackFailure.from_error(gi.instance_id, e.stage, e.code, str(e))
            break
        except (GraspError, VisionError) as e:
            result.failure = PackFailure.from_error(gi.instance_id, 'pre_grasp', e.code, str(e))
            break
        except FingerPushError as e:
            result.failure = PackFailure.from_error(gi.instance_id, 'pre_place', e.code, str(e))
            break
        result.picks.append(pick)
    return result


def _finger_push_part(gi: GoalItem, item: ItemSpec, release: PlaceTarget, task, frame: BoxFrame,
                      plan, cfg: dict, fcfg: FingerPushConfig, grasp_cfg: GraspConfig,
                      motion_cfg: MotionConfig, limits: SafetyLimits) -> list:
    """tool_push 물건: 내려놓을 자리에 놓은 뒤 손가락으로 밀기 단계 (finger_push.py)."""
    pcfg = PushConfig.from_config(cfg)
    if gi.push_distance_mm <= 0.0:
        raise FingerPushError('ABORTED', f'{gi.instance_id}: push_distance_mm {gi.push_distance_mm}')
    inner = plan.box_inner_mm
    gap = wall_gap_behind_mm(gi.release_center_box_mm, gi.placed_size_mm, (inner.x, inner.y, inner.z),
                             gi.push_axis_in_box, gi.push_dir)
    if gap < need_behind_mm(pcfg):
        raise FingerPushError('UNSUPPORTED', f'{gi.instance_id}: 물건 뒤 벽까지 {gap:.0f} mm < 오므린 손가락 자리 '
                                             f'{need_behind_mm(pcfg):.0f} mm')
    direction = base_direction(frame.yaw_deg, gi.push_axis_in_box, gi.push_dir, fcfg.max_skew_deg)
    placed = item_at(item, release.center_mm, release.yaw_deg)
    try:
        push = push_task_for(placed, release.floor_z_mm, direction, gi.push_distance_mm, cfg, pcfg,
                             grasp_cfg)
    except GraspError as e:
        raise FingerPushError(e.code, str(e)) from e
    steps = finger_push_steps(task, push, motion_cfg, fcfg, pcfg)
    check_push_steps(steps, gi.instance_id, limits, grasp_cfg)
    return steps


def _convert_all(goal_items: list[GoalItem], pcfg: PerceptionConfig,
                 allow_tool_push: bool = False) -> list:
    """물건마다 ItemSpec 또는 (실패면) PackItemError."""
    out = []
    for gi in goal_items:
        try:
            out.append(pick_item_spec(gi, pcfg, allow_tool_push))
        except PackItemError as e:
            out.append(e)
    return out

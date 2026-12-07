"""/pack goal (PackingPlan) → 제어 실행 계획. ROS · DSR_ROBOT2 를 import 하지 않는다.

계획이 보내는 것 (PackingItem, 배열 순서 = 넣는 순서)
  pick_pose            : 인지가 준 물체 중심 (선반 좌표계 m, 쿼터니언)
  place_center_mm      : 상자 안 놓일 바닥면 중심 (상자 좌표계 mm, z = 놓일 바닥 높이)
  grip_axis_on_object  : 물건의 어느 변을 쥘지 ('length' = 로컬 x, 'width' = 로컬 y)
  grip_axis_in_box     : 상자 안에서 손가락이 닫히는 방향 ('x' | 'y')
  tipped · tip_axis    : 세워진 물건을 눕힌 계획대로 담기 (2026-12-02, tip_motion.py: 상자 안 밀어 눕히기 E 또는
                         작업대 멈춤턱에서 눕힌 뒤 다시 집기 B). robot.yaml tipping.enabled 가 꺼져 있으면 UNSUPPORTED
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
  config : robot.yaml box (사용자 실측 꼭짓점 · 바닥 높이) [기본]. 계획 box_pose 가 아직 임시값이라서
  plan   : goal 의 box_pose (선반 좌표계 = BASE 가정)

미리 검사 (움직이기 전, 물건 순서대로)
  변환 · 그리퍼 폭 · 안전 검사 · (vision 이면) 촬영 자세까지 계산해 보고, 처음 안 되는 물건 k 에서 멈춘다.
  → 0 ~ k−1 번째는 실행하고, k 번째를 failed_item_id 로 보고한다 (make_result 규칙: 실패 물건 = 성공한 다음 물건).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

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
    tip_axis: str = ''                  # 눕힌 뒤 위를 향하는 로컬 축 (length | width)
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
                   tip_axis=str(getattr(it, 'tip_axis', '') or ''),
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


def box_frame_for(plan, cfg: dict) -> tuple[BoxFrame, list[str]]:
    """robot.yaml pack.box_frame 에 따라 상자 좌표계를 고르고, 계획 값과 다르면 경고."""
    from_cfg = BoxFrame.from_config(cfg, match_box_id(plan, cfg))
    from_plan = BoxFrame.from_plan(plan)
    chosen = from_plan if cfg['pack']['box_frame'] == 'plan' else from_cfg
    warnings = []
    other = from_cfg if chosen is from_plan else from_plan
    gap = math.hypot(chosen.corner_mm[0] - other.corner_mm[0],
                     chosen.corner_mm[1] - other.corner_mm[1])
    if gap > float(cfg['pack']['box_mismatch_warn_mm']):
        warnings.append(f'상자 모서리: 계획 box_pose ({from_plan.corner_mm[0]:.0f}, '
                        f'{from_plan.corner_mm[1]:.0f}) · robot.yaml ({from_cfg.corner_mm[0]:.0f}, '
                        f'{from_cfg.corner_mm[1]:.0f}) 가 {gap:.0f} mm 다름 → {chosen.source} 사용')
    return chosen, warnings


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
def tip_need(gi: GoalItem, pcfg: PerceptionConfig):
    """눕힌 계획(tipped)인데 작업대에 세워져 있으면 (k, 크기, footprint). 이미 그 축이 위를 향하면 None (보통 집기)."""
    if not gi.tipped:
        return None
    k = LOCAL_AXIS.get(gi.tip_axis)
    if k not in (0, 1):
        raise PackItemError('ABORTED', 'pre_grasp', f'{gi.instance_id}: tip_axis {gi.tip_axis!r}')
    try:
        kind, _ = resolve_kind(gi.product_id, '', pcfg)
        size = tuple(float(v) for v in pcfg.items[kind]['size_mm'])
        fp = footprint_axes(quat_to_matrix(gi.pick_quat), size)
    except PerceptionError as e:
        raise PackItemError(e.code, 'pre_grasp', f'{gi.instance_id}: {e}') from e
    if fp.up_axis == k:
        return None
    if fp.up_axis != 2:
        raise PackItemError('UNSUPPORTED', 'pre_grasp', f'{gi.instance_id}: 다른 축으로 누워 있어 계획 방향으로 눕힐 수 없음')
    return k, size, fp


def pick_item_spec(gi: GoalItem, pcfg: PerceptionConfig, allow_tool_push: bool = False,
                   tip_ok: bool = False) -> ItemSpec:
    """pick_pose + 상품 크기(robot.yaml) → ItemSpec (계획이 고른 쥐는 변 포함).
    눕혀야 하는 물건(tip_need)은 세운 채 집으므로 미는 축과 90° 인 수평 변을 쥔다."""
    need = None
    if gi.tipped:
        if not tip_ok:
            raise PackItemError('UNSUPPORTED', 'pre_grasp',
                                f'{gi.instance_id}: 눕힌 배치(tipped)인데 robot.yaml tipping.enabled 가 꺼져 있음')
        need = tip_need(gi, pcfg)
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
    axis = LOCAL_AXIS.get(gi.grip_axis_on_object) if need is None else 1 - need[0]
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
    mismatch = box_size_mismatch(plan, cfg)
    if mismatch and goal_items:
        result.failure = PackFailure.from_error(ids[0], 'pre_place', 'ABORTED', mismatch)
        return result
    if vision is None:
        vision = bool(cfg['vision']['enabled'])

    pcfg = PerceptionConfig.from_config(cfg)
    fcfg = FingerPushConfig.from_config(cfg)
    from .tip_motion import TipConfig
    tcfg = TipConfig.from_config(cfg)
    specs = _convert_all(goal_items, pcfg, fcfg.enabled, tcfg.enabled)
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
            need = tip_need(gi, pcfg) if gi.tipped else None
            if need is not None:                    # 세워진 물건을 눕혀 담기 (2026-12-02, B · E)
                if vision_cfg is not None:
                    raise PackItemError('UNSUPPORTED', 'pre_grasp', f'{gi.instance_id}: 눕히기는 카메라 보정(vision)과 같이 쓰지 않음')
                remaining = [s for s in specs[k:] if isinstance(s, ItemSpec)]
                pick = tipped_pick(gi, item, need, goal_items, plan, frame, cfg, tcfg, grasp_cfg, motion_cfg, limits,
                                   remaining, neighbor_gap, result.warnings)
                result.picks.append(pick)
                continue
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
                inner = getattr(plan, 'box_inner_mm', None)
                box = (frame, (float(inner.x), float(inner.y))) if inner is not None else None
                carry, up, entry, note = carry_height(task, cfg, frame.wall_top_z_mm, box, max(item.size_mm[:2]))
                if note:
                    result.warnings.append(f'{gi.instance_id}: {note}')
                steps = pick_place_steps(task, motion_cfg, carry, up, entry)
            pick = PlannedPick(gi.instance_id, task, steps, item, place, pick_obstacle,
                               frame.wall_top_z_mm)
            if not finger_push and cfg['pack'].get('grasp_retry_other_side', False) and vision_cfg is None:
                pick.alt, why = alt_pick(gi, goal_items, plan, pcfg, frame, cfg, grasp_cfg, motion_cfg, limits,
                                         remaining, neighbor_gap)
                if why:
                    result.warnings.append(f'{gi.instance_id}: 다른 변 쥐기 없음 ({why})')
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


def tipped_pick(gi, item_up, need, goal_items, plan, frame, cfg, tcfg, grasp_cfg, motion_cfg, limits, remaining,
                neighbor_gap, warnings) -> PlannedPick:
    """눕힌 계획 · 세워진 물건 (2026-12-02). E: 상자 안 계획 자리 옆에 세워 놓고 밀어 넘어뜨림 (자리가 있을 때).
    B: 작업대 멈춤턱 앞에 세워 놓고 밀어 넘어뜨린 뒤, 넘어진 예상 자리에서 다시 집어 계획 자리에 놓음."""
    from .motion_steps import place_steps
    from .tip_motion import fallen_item, in_box_spot, push_steps_at, station_fallen_xy, station_place
    k, size, fp = need
    release = size[1 - k] + grasp_cfg.open_margin_mm
    if release > grasp_cfg.max_open_mm:
        raise PackItemError('UNSUPPORTED', 'pre_grasp', f'{gi.instance_id}: 세운 채 쥘 변 {size[1 - k]:.0f} mm + 여유가 '
                                                        f'최대 벌림 {grasp_cfg.max_open_mm:.0f} 초과 (눕히기 불가)')
    pick_obstacle = local_obstacle_top_mm(item_up, remaining, grasp_cfg, neighbor_gap)
    inner = getattr(plan, 'box_inner_mm', None)
    inner3 = (float(inner.x), float(inner.y), float(inner.z)) if inner is not None else None
    box = (frame, inner3[:2]) if inner3 else None
    place = place_target_for(gi, frame)
    spot = '상자 안 눕히기 꺼짐 (mode station)'
    if tcfg.mode in ('auto', 'in_box', 'push') and inner3:
        spot = in_box_spot(gi, goal_items, inner3, size, k, tcfg, release)
    if isinstance(spot, tuple):                                 # E: 상자 안에서 밀어 눕히기
        xy, j, sign = spot
        push_deg = frame.yaw_deg + (0.0 if j == 0 else 90.0) + (0.0 if sign > 0 else 180.0)
        up = PlaceTarget(center_mm=frame.to_base_xy(*xy), floor_z_mm=frame.floor_z_mm,
                         yaw_deg=wrap_deg(push_deg if fp.long_axis == k else push_deg + 90.0),
                         grip_close_deg=push_deg + 90.0)
        task = build_pick_place_task(item_up, up, pick_obstacle, frame.wall_top_z_mm, grasp_cfg, pick_hub='table_hub',
                                     place_hub='box_hub', release_open_mm=release)
        check_task(task, limits)
        carry, upz, entry, _ = carry_height(task, cfg, frame.wall_top_z_mm, box, max(item_up.size_mm[:2]))
        steps = pick_place_steps(task, motion_cfg, carry, upz, entry) + \
            push_steps_at(up.center_mm, frame.floor_z_mm, size[k], size[2], push_deg, frame.wall_top_z_mm, tcfg,
                          grasp_cfg, 'place', motion_cfg.slow_vel_mm_s, 'box_hub', motion_cfg)
        warnings.append(f'{gi.instance_id}: 상자 안에서 밀어 눕히기 (E, 상자 {"xy"[j]}{"+" if sign > 0 else "−"})')
        return PlannedPick(gi.instance_id, task, steps, item_up, place, pick_obstacle, frame.wall_top_z_mm)
    if tcfg.mode == 'in_box':
        raise PackItemError('UNSUPPORTED', 'pre_place', f'{gi.instance_id}: 상자 안 눕히기 불가 ({spot})')
    if tcfg.mode == 'push':                                    # yolo_real 1203: 멈춤턱 없이 작업대 제자리에서 밀어 넘어뜨림
        return table_push_pick(gi, item_up, need, place, pick_obstacle, frame, tcfg, grasp_cfg, motion_cfg, limits,
                               remaining, warnings, spot)
    # B: 작업대 멈춤턱
    table_z = grasp_cfg.table_z_mm
    st = station_place(size, k, fp.long_axis, table_z, tcfg)
    task1 = build_pick_place_task(item_up, st, pick_obstacle, pick_obstacle, grasp_cfg, pick_hub='table_hub',
                                  place_hub='table_hub', release_open_mm=release)
    check_task(task1, limits)
    steps = pick_steps(task1, motion_cfg) + place_steps(task1, motion_cfg) + \
        push_steps_at(st.center_mm, table_z, size[k], size[2], tcfg.push_deg, pick_obstacle, tcfg, grasp_cfg,
                      'pre_place', motion_cfg.slow_vel_mm_s, 'table_hub', motion_cfg)
    lying = fallen_item(item_up, size, k, station_fallen_xy(size, tcfg), tcfg.push_deg, gi.grip_axis_on_object)
    others = [s for s in remaining if s.name != gi.instance_id]
    obstacle2 = local_obstacle_top_mm(lying, others, grasp_cfg, neighbor_gap)
    task2 = build_pick_place_task(lying, place, obstacle2, frame.wall_top_z_mm, grasp_cfg, pick_hub='table_hub',
                                  place_hub='box_hub', release_open_mm=gi.release_width_mm or None)
    check_task(task2, limits)
    carry, upz, entry, _ = carry_height(task2, cfg, frame.wall_top_z_mm, box, max(lying.size_mm[:2]))
    steps += pick_place_steps(task2, motion_cfg, carry, upz, entry)
    warnings.append(f'{gi.instance_id}: 작업대 멈춤턱에서 밀어 눕힌 뒤 다시 집기 (B; 상자 안 불가: {spot})')
    return PlannedPick(gi.instance_id, task2, steps, lying, place, obstacle2, frame.wall_top_z_mm)


def table_push_pick(gi, item_up, need, place, pick_obstacle, frame, tcfg, grasp_cfg, motion_cfg, limits,
                    remaining, warnings, why_not_box) -> PlannedPick:
    """yolo_real 1203 (tipping.mode: push): 멈춤턱 없는 실물 작업대에서, 세워진 물건을 **집지 않고 그 자리에서**
    윗부분을 밀어 넘어뜨린다. 넘어진 자리는 예상하지 않고, 이 물건은 여기서 끝낸다 → 계획이 적재 확인(CV)에서
    '작업대에 남음'을 보고 다시 인식 · 재계획 → 누운 물건 집기로 상자에 넣는다 (미끄러져도 실제 자리로 집음).
    미는 방향: 넘어진 뒤 위를 향할 축(k)을 따라 두 방향 중, 넘어질 자리 · 손가락 자리에 다른 물건이 없고
    모든 자세가 작업 범위 안인 쪽."""
    from .dsr_safe import pose_problems
    from .grasp_geometry import tip_offset_mm
    from .tip_motion import push_steps_at
    k, size, fp = need
    d, h, w = size[k], size[2], size[1 - k]
    cx, cy = item_up.center_mm
    base = item_up.yaw_deg if fp.long_axis == k else item_up.yaw_deg + 90.0
    table_z = grasp_cfg.table_z_mm
    tip = tip_offset_mm(0.0, grasp_cfg)
    others = [s for s in remaining if s.name != gi.instance_id]
    reasons = []
    for push_deg in (base, base + 180.0):
        ux, uy = math.cos(math.radians(push_deg)), math.sin(math.radians(push_deg))
        vx, vy = -uy, ux
        back = d / 2.0 + tcfg.finger_half_mm + tcfg.approach_mm
        hit = None
        for o in others:                                    # 넘어질 자리(앞으로 d/2 + h) · 손가락 자리(뒤로 back)와 겹침
            ox, oy = o.center_mm[0] - cx, o.center_mm[1] - cy
            along, side = ox * ux + oy * uy, ox * vx + oy * vy
            r = max(o.size_mm[0], o.size_mm[1]) / 2.0 + 20.0
            if -back - r <= along <= d / 2.0 + h + r and abs(side) <= w / 2.0 + r:
                hit = o.name
                break
        if hit:
            reasons.append(f'{push_deg % 360:.0f}°: {hit} 와 겹침')
            continue
        steps = push_steps_at((cx, cy), table_z, d, h, push_deg, pick_obstacle, tcfg, grasp_cfg, 'pre_place',
                              motion_cfg.slow_vel_mm_s, 'table_hub', motion_cfg)
        bad = next((pr for s in steps if s.posx and not s.label.startswith('⤵ 거점')      # 거점은 관절 각도라 빼고 직교 자세만
                    for pr in pose_problems(s.posx, limits, tip)), None)
        if bad:
            reasons.append(f'{push_deg % 360:.0f}°: {bad[1]}')
            continue
        task = build_pick_place_task(item_up, place, pick_obstacle, frame.wall_top_z_mm, grasp_cfg,
                                     pick_hub='table_hub', place_hub='box_hub')
        warnings.append(f'{gi.instance_id}: 작업대 제자리에서 밀어 넘어뜨림 ({push_deg % 360:.0f}°, {d:.0f}×{h:.0f} mm) '
                        f'→ 계획이 다시 인식해 누운 채로 집음 (상자 안 불가: {why_not_box})')
        return PlannedPick(gi.instance_id, task, steps, item_up, place, pick_obstacle, frame.wall_top_z_mm)
    raise PackItemError('UNSUPPORTED', 'pre_place', f'{gi.instance_id}: 작업대에서 밀어 넘어뜨릴 방향 없음 ('
                                                    + '; '.join(reasons) + f') · 상자 안 불가 ({why_not_box})')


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


SWAP_OBJ = {'length': 'width', 'width': 'length'}
SWAP_BOX = {'x': 'y', 'y': 'x'}
FINGER_MM = 10.0        # 손가락 두께 (상자 안에서 다른 변으로 놓을 때 벽 · 옆 물건과의 여유 검사)


def alt_pick(gi, goal_items, plan, pcfg, frame, cfg, grasp_cfg, motion_cfg, limits, remaining, neighbor_gap):
    """다른 변을 쥐는 대체 집기 (2026-12-02): 계획이 고른 변(grip_axis_on_object)의 반대 수평 변을 쥐고,
    상자 안에서는 손가락이 반대 축(grip_axis_in_box)으로 닫힌 채 같은 자리에 놓는다. → (PlannedPick | None, 안 되는 이유)
    조건: 그 변 + 벌림 여유 ≤ 그리퍼 최대 벌림, 상자 안에서 벌린 손가락이 벽 · 다른 물건과 겹치지 않음."""
    from dataclasses import replace
    axis_obj, axis_box = SWAP_OBJ.get(gi.grip_axis_on_object), SWAP_BOX.get(gi.grip_axis_in_box)
    if not axis_obj or not axis_box:
        return None, '쥐는 변이 길이 · 폭이 아님'
    try:
        kind, _ = resolve_kind(gi.product_id, '', pcfg)
    except PerceptionError as e:
        return None, str(e)
    size = [float(v) for v in pcfg.items[kind]['size_mm']]
    width = size[LOCAL_AXIS[axis_obj]]
    release = width + grasp_cfg.open_margin_mm
    if release > grasp_cfg.max_open_mm:
        return None, f'그 변 {width:.0f} mm + 여유가 최대 벌림 {grasp_cfg.max_open_mm:.0f} 초과'
    # 상자 안: 닫히는 축 방향으로 손가락 바깥면까지 벽 · 다른 물건과 겹치는지 (상자 좌표)
    a = 0 if axis_box == 'x' else 1
    inner = getattr(plan, 'box_inner_mm', None)
    c, s = gi.place_center_box_mm, gi.placed_size_mm
    lo, hi = c[a] - release / 2 - FINGER_MM, c[a] + release / 2 + FINGER_MM
    if inner is not None and (lo < 0 or hi > (float(inner.x), float(inner.y))[a]):
        return None, '상자 벽과 손가락이 겹침'
    b = 1 - a
    for other in goal_items:
        if other.instance_id == gi.instance_id:
            continue
        oc, osz = other.place_center_box_mm, other.placed_size_mm
        if abs(oc[b] - c[b]) < (osz[b] + s[b]) / 2 and oc[a] - osz[a] / 2 < hi and oc[a] + osz[a] / 2 > lo \
                and oc[2] + osz[2] > c[2]:
            return None, f'상자 안 {other.instance_id} 와 손가락이 겹침'
    alt_gi = replace(gi, grip_axis_on_object=axis_obj, grip_axis_in_box=axis_box, grip_width_mm=width,
                     open_width_mm=release, release_width_mm=release, use_grip_point=False)
    try:
        item = pick_item_spec(alt_gi, pcfg)
        place = place_target_for(alt_gi, frame)
        pick_obstacle = local_obstacle_top_mm(item, remaining, grasp_cfg, neighbor_gap)
        task = build_pick_place_task(item, place, pick_obstacle, frame.wall_top_z_mm, grasp_cfg,
                                     pick_hub='table_hub', place_hub='box_hub', approach_open_mm=release,
                                     release_open_mm=release)
        check_task(task, limits)
    except (PackItemError, SafetyError, GraspError) as e:
        return None, str(e)
    inner_xy = (frame, (float(inner.x), float(inner.y))) if inner is not None else None
    carry, up, entry, _ = carry_height(task, cfg, frame.wall_top_z_mm, inner_xy, max(item.size_mm[:2]))
    return PlannedPick(gi.instance_id, task, pick_place_steps(task, motion_cfg, carry, up, entry), item, place,
                       pick_obstacle, frame.wall_top_z_mm), ''


HUB_MARGIN_MM = 5.0     # 거점을 지날 때 쥔 물건 아랫면이 벽 윗면보다 이만큼은 높아야 그대로 지나감


def box_entry_xy(start_xy, end_xy, frame, inner_xy, margin_mm, limit=None):
    """작업대(start) → 상자 안(end)으로 갈 때 벽을 넘기 직전 점 (BASE xy). 처음부터 안이면 None.
    후보: start 가 바깥에 있는 벽마다, end 에서 그 벽에 수직으로 margin 만큼 바깥인 점. start → 후보 직선이 상자를 지나지 않는 것 중
    팔 높이 한도(limit)가 가장 높은 점 (로봇에 가까운 쪽). 후보가 없으면 start → end 직선이 벽을 만나는 점."""
    c, s = math.cos(math.radians(frame.yaw_deg)), math.sin(math.radians(frame.yaw_deg))

    def to_box(p):
        dx, dy = p[0] - frame.corner_mm[0], p[1] - frame.corner_mm[1]
        return c * dx + s * dy, -s * dx + c * dy

    def to_base(u, v):
        return frame.corner_mm[0] + c * u - s * v, frame.corner_mm[1] + s * u + c * v

    def inside(p):
        u, v = to_box(p)
        return -margin_mm < u < inner_xy[0] + margin_mm and -margin_mm < v < inner_xy[1] + margin_mm
    if inside(start_xy):
        return None
    (su, sv), (eu, ev) = to_box(start_xy), to_box(end_xy)
    cands = []
    if sv <= -margin_mm:
        cands.append(to_base(eu, -margin_mm - 1))
    if sv >= inner_xy[1] + margin_mm:
        cands.append(to_base(eu, inner_xy[1] + margin_mm + 1))
    if su <= -margin_mm:
        cands.append(to_base(-margin_mm - 1, ev))
    if su >= inner_xy[0] + margin_mm:
        cands.append(to_base(inner_xy[0] + margin_mm + 1, ev))

    def clear(p):                                   # start → p 직선이 상자(여유 포함)를 지나지 않음
        return not any(inside((start_xy[0] + (p[0] - start_xy[0]) * k / 40, start_xy[1] + (p[1] - start_xy[1]) * k / 40))
                       for k in range(41))
    good = [p for p in cands if clear(p)]
    if good:
        return max(good, key=limit) if limit else good[0]
    lo, hi = 0.0, 1.0                               # 후보가 없으면 직선이 경계를 만나는 점
    for _ in range(30):
        mid = (lo + hi) / 2
        p = (start_xy[0] + (end_xy[0] - start_xy[0]) * mid, start_xy[1] + (end_xy[1] - start_xy[1]) * mid)
        lo, hi = (lo, mid) if inside(p) else (mid, hi)
    return (start_xy[0] + (end_xy[0] - start_xy[0]) * lo, start_xy[1] + (end_xy[1] - start_xy[1]) * lo)


def carry_height(task, cfg: dict, wall_top_z_mm: float, box=None, item_span_mm: float = 0.0):
    """거점(box_hub)을 지날 때 쥔 물건 아랫면이 상자 벽 윗면 + 여유보다 낮으면 (carry_z, up_z, entry_xy, 안내) (2026-12-02).
    carry_z: 벽을 넘는 TCP 높이 (벽 + 여유 + 물건이 늘어지는 길이). up_z: 집은 자리에서 곧게 드는 높이 (그 거리의 팔 높이 한도까지).
    entry_xy: 상자 벽 바로 바깥 점 (물건 반 폭 + 20 mm 떨어짐). 여기서 이미 carry_z 라 벽을 넘는 동안 높이가 유지된다.
    box: (BoxFrame, (내부 x, y)) 가 없으면 entry 없이 놓을 곳 위에서 높이를 맞춘다.
    approach.carry_over 가 true 이고 waypoints_tcp_z_mm.box_hub 가 있을 때만. 벽을 넘는 점이 팔 높이 한도를 넘으면 거점 그대로 + 경고."""
    hub_z = (cfg.get('waypoints_tcp_z_mm') or {}).get('box_hub')
    if not cfg['approach'].get('carry_over', False) or hub_z is None:
        return None, None, None, ''
    clearance = float(cfg['approach']['clearance_mm'])
    hang = task.poses['grasp'][2] - float(cfg['table']['z_mm'])          # TCP 에서 물건 아랫면까지 (작업대 위 물건)
    if float(hub_z) - hang >= wall_top_z_mm + HUB_MARGIN_MM:      # 거점으로 넘어도 벽에 안 닿음 (지난 196 에포크: 낮은 물건 9 mm 위로 지나감)
        return None, None, None, ''
    from .reach import ArmModel, horizontal_distance_mm, max_tcp_z_mm
    arm, margin = ArmModel.from_config(cfg), float(cfg['approach']['reach_margin_mm'])

    def limit(xy):
        return max_tcp_z_mm(horizontal_distance_mm(*xy), arm) - margin
    carry = max(wall_top_z_mm + clearance + hang, task.poses['pre_place'][2])
    entry = box_entry_xy(task.poses['lift'][:2], task.poses['pre_place'][:2], box[0], box[1],
                         item_span_mm / 2 + 20.0, limit) if box is not None else None
    for name, xy in (('놓을 곳 위', task.poses['pre_place'][:2]), ('벽 바로 바깥', entry)):
        if xy is not None and carry > limit(xy):
            return None, None, None, (f'상자 벽을 넘을 높이 {carry:.0f} mm 가 {name}의 팔 높이 한도({limit(xy):.0f})를 넘어 '
                                      f'거점으로 옮김 (벽에 걸릴 수 있음)')
    up = max(task.poses['lift'][2], min(carry, limit(task.poses['lift'][:2])))
    return carry, up, entry, (f'키 큰 물건: 거점 대신 들어 올려 옮김 (집은 곳 {up:.0f} → 벽 바깥 · 상자 위 {carry:.0f} mm, '
                              f'거점이면 아랫면 {float(hub_z) - hang:.0f} < 벽 {wall_top_z_mm:.0f} + {HUB_MARGIN_MM:.0f})')


def _convert_all(goal_items: list[GoalItem], pcfg: PerceptionConfig,
                 allow_tool_push: bool = False, tip_ok: bool = False) -> list:
    """물건마다 ItemSpec 또는 (실패면) PackItemError."""
    out = []
    for gi in goal_items:
        try:
            out.append(pick_item_spec(gi, pcfg, allow_tool_push, tip_ok))
        except PackItemError as e:
            out.append(e)
    return out

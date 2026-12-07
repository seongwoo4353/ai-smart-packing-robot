"""④ 동작 계획 계층 오케스트레이터 (ROS 비의존). docs/Phase별 흐름도의 D1~D11 순서를 따른다.

    D1  주문 상품과 실제 물품 매칭              ontology.match_order
    D2  적재 우선순위 (같은 물체·온도 층)       box_selector.stacking_order / loading_priority
    D6  무게 기반 층 배치 (Phase 2~)            우선순위·점수에 무게 반영
    D8  파손·귀중품 배치 (Phase 3~)             위 적재 금지, 벽 회피
    D3  층별 적재 계획 + 상자 자동 선택          box_selector.select_box (규칙 2~4)
    D7  형태별 점유 공간 (Phase 2~)             원통·육각기둥 지지 면적, 굴림
    D4  3D Bin Packing (기본)                   ems_packing: 큰 것부터 + EMS 빈 공간 최적 맞춤 (16:44 팀 결정)
        보조                                     bin_packing.pack_items (전수에 가까운 탐색, EMS 실패 시)
    D11 아이스팩 배치 (Phase 3~)                차가운 물건이 있으면 아이스팩 포함
    D5  배치 유효성 검사                        validator.validate_plan
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

from dataclasses import replace

from .bin_packing import (TEMP_RANK, Box, GripperSpec, Item, PackingConfig, PackingSolution, Placement,
                          check_placement, pack_items, reorder_by_priority)
from .box_selector import RuleConfig, measure_from_pose, select_box
from .ems_packing import ems_pack_best, select_box_ems
from .exact_packing import exact_pack, select_box_exact
from .grasp import MotionConfig, PlannedItem, SceneObj, TippingConfig, plan_item_motion
from .ontology import ProductInfo, PlanningError, match_order
from .db_schema import BoxSpec, PackingResult, PlacementDoc, ProductInstance
from .transforms import BoxPose
from .validator import validate_plan

OK = "OK"
NO_FEASIBLE_BOX = "NO_FEASIBLE_BOX"   # 예외 정책: 상자 용량 초과
UNREACHABLE = "UNREACHABLE"
# 상자는 사용자가 고른다 (결정사항 2026-11-27 공통): 알고리즘이 고르거나 바꾸지 않는다
BOX_NOT_SELECTED = "BOX_NOT_SELECTED"   # 상자를 안 고름 → /alert "상자를 고르세요"
BOX_TOO_SMALL = "BOX_TOO_SMALL"         # 고른 상자에 다 안 들어감 → /alert "더 큰 상자로 바꾸세요", 주문 중단
TABLE_LAYOUT_INVALID = "TABLE_LAYOUT_INVALID"   # 시작 시 작업대 배치 제약 위반 (판 밖 · 겹침 · 상자 놓는 자리 안)
UNKNOWN_BOX = "UNKNOWN_BOX"             # 고른 box_id 가 상자 목록에 없음
BOX_LABELS = {"B001": "소(1호)", "B002": "중(2호)", "B003": "대(2-1호)",   # DB box_id (2026-11-27)
              "1": "소(1호)", "2": "중(2호)", "2-1": "대(2-1호)"}
INVALID_PLAN = "INVALID_PLAN"
GRIP_WIDTH_EXCEEDED = "GRIP_WIDTH_EXCEEDED"
TOO_MANY_ITEMS = "TOO_MANY_ITEMS"
# 부분 재계획
REPLAN_NO_SPACE = "REPLAN_NO_SPACE"        # 이미 놓인 물건을 두고는 남은 물건을 넣을 자리가 없음
REPLAN_NEEDS_POSE = "REPLAN_NEEDS_POSE"    # 상자 안에서 틀어진 물건의 실제 위치를 모름
REPLAN_BAD_INPUT = "REPLAN_BAD_INPUT"      # completed_count 가 이전 계획과 맞지 않음

# 제어(/pack result.reason_code) 실패 이유 [제안]
#   GRASP_FAILED : 집기 실패. 실패한 물건은 선반(작업대)에 남아 있음 → 남은 물건에 포함, 재인식
#   PLACE_OFFSET : 놓았지만 계획 위치에서 벗어남. 실패한 물건은 상자 안에 있음 → 실제 위치를 받아 고정 장애물로
#   IK_FAILED / OUT_OF_REACH : 제어가 그 자리에 놓을 수 없음 → 그 자리(바닥 ~ 상자 윗면 기둥)를 막고 재계획 (2026-11-27)
#   COLLISION / TIMEOUT / ABORTED / 그 외 : 집기 실패와 같이 처리 (물건은 상자 밖에 있다고 봄)
REASON_PLACE_OFFSET = "PLACE_OFFSET"
REASONS_BLOCK_SPOT = ("IK_FAILED", "OUT_OF_REACH")


@dataclass(frozen=True)
class IcePackConfig:
    enabled: bool = True
    product_id: str = "icepack"                          # 인지가 아이스팩을 인식하면 이 ID로 보낸다 [제안]
    dims_mm: tuple[float, float, float] = (150.0, 100.0, 20.0)  # [확인 필요] 실물 측정
    weight_g: float = 300.0                           # [확인 필요]
    count: int = 1
    pick_pose: tuple[float, float, float, float] = (0.20, -0.60, 0.0, 0.0)  # x,y,z(m),yaw(rad) [확인 필요]


@dataclass(frozen=True)
class PlannerConfig:
    gripper: GripperSpec = GripperSpec()
    packing: PackingConfig = PackingConfig()
    motion: MotionConfig = MotionConfig()
    icepack: IcePackConfig = IcePackConfig()
    box_pose: BoxPose = BoxPose(0.45, -0.30, 0.0, 0.0)  # 상자별 자리(box_poses)가 없을 때 쓰는 기본값
    # 상자별 놓는 자리 (2026-11-28 DB Box.corners → box_frame.box_pose_from_corners): {box_id: BoxPose}
    box_poses: dict = field(default_factory=dict)
    # 시작 시 작업대 배치 제약 (판 안 · 물건끼리 안 겹침 · 상자 놓는 자리 밖): off | warn | error
    table_check: str = "off"
    keepout_margin_mm: float = 10.0       # 상자 놓는 자리 둘레 여유
    board_mm: tuple | None = None          # 작업대 판 ((x_min, x_max), (y_min, y_max)) mm. None 이면 판 검사 안 함

    def pose_for(self, box) -> BoxPose:
        """그 상자를 놓는 자리 (상자 좌표계 원점). DB 꼭짓점이 없으면 box_pose."""
        return self.box_poses.get(getattr(box, "box_id", box), self.box_pose)
    min_confidence: float = 0.6
    dim_tolerance_mm: float = 10.0
    fp_reject_mm: float = 40.0         # 측정 크기가 DB 와 이만큼 넘게 다르면 YOLO 오검출로 보고 제외 [제안]
    max_items: int = 5                 # 한 주문의 물건 수 상한 (아이스팩 제외)
    phase: int = 1                     # 1: 크기·온도 / 2: +무게·형태 / 3: +귀중품·파손·아이스팩 / 4: +귀중품 포장
    mode: str = "exact"                # exact: [3]~[6] EMS 첫 답 + 분기 한정(기본, Phase 1) / ems: EMS 만 / rule: 규칙 2~4 / search: 3D 탐색
    ppo_checkpoint: str = ""
    ppo_grid_mm: int = 5
    ppo_offset: bool = True
    ppo_time_budget_s: float = 15.0    # PPO 계산 시간 제한 (모든 상자 합). 넘으면 기존 알고리즘
    ppo_objective: str = "floor_j4"    # floor_j4: ① 바닥 최대 ② J4 최소 (2026-12-01 결정) / j1234: 이전 가중합
    ppo_learn_dir: str = ""            # 실제 로봇 강화학습: 처음 계획은 정책에서 뽑고 선택을 여기에 남김. "" = 끔
    ppo_greedy: bool = False           # 실제 로봇 비교: 뽑지 않고 가장 좋은 자리 (배우지 않음)
    ppo_fallback: bool = True          # PPO 가 배치를 못 찾으면 기존 알고리즘(EMS + 분기 한정)
    tipping: TippingConfig = TippingConfig()   # 밀어서 세우기 · 눕히기. 기본 on (2026-11-27 계획, 이전: off 17:17)
    exact_max_items: int = 5           # 이보다 물건이 많으면 exact 대신 ems
    exact_time_budget_s: float = 2.0   # 상자 하나당 분기 한정 시간 상한
    rule: RuleConfig = RuleConfig()
    fallback_search: bool = True       # 규칙 배치가 물리 검사에 걸리면 3D 탐색으로 다시 계획
    use_measured_dims: bool = True     # 인지 치수(x,y,z)+쿼터니언이 있으면 온톨로지 크기 대신 사용
    max_solutions_to_check: int = 50


@dataclass
class PlanResult:
    success: bool
    error_code: str
    message: str
    box: Box | None = None
    items: list[PlannedItem] = field(default_factory=list)
    utilization: float = 0.0
    icepack_contact_ratio: float = 0.0
    score: float = 0.0
    compute_ms: float = 0.0
    warnings: list[str] = field(default_factory=list)
    box_traces: list[str] = field(default_factory=list)   # 상자별 검토 결과
    method: str = ""                                       # ems | rule | search
    free_spaces: list[tuple] = field(default_factory=list)  # 남은 빈 최대 공간 (x,y,z,dx,dy,dz) mm, UI 표시용
    # 부분 재계획: items 는 '새로 놓을 물건'만, fixed_items 는 이미 상자에 있는 물건 (실제 위치 반영)
    is_replan: bool = False
    fixed_items: list[PlannedItem] = field(default_factory=list)
    blocked: list[Placement] = field(default_factory=list)  # 제어가 놓지 못한 자리 (재계획에서 비워 둠)
    # 한 상자 적재 (2026-11-27): 가장 큰 상자에도 다 안 들어가면 들어가는 만큼만 계획하고 남은 물건 {product_id: 개수}
    leftover: dict[str, int] = field(default_factory=dict)
    support_dependencies: dict[str, list[str]] = field(default_factory=dict)
    validation: list[str] = field(default_factory=list)


def to_box(b) -> Box:
    """MongoDB Box(width, length, height) -> 계산용 Box(x=길이, y=너비, z=높이)."""
    if isinstance(b, BoxSpec):
        return Box(b.box_id, (max(b.width, b.length), min(b.width, b.length), b.height))
    return b


def placement_rotation(pl) -> tuple[float, float, float]:
    """배치 회전 (deg, x·y·z) — PackingResult.placements[].rotation.
    세운 그대로: (0, 0, 상자 안 yaw). 밀어서 눕힌 경우: 넘어간 축 90° + yaw [제안: 회전 표기 규칙 DB 파트와 확정]."""
    yaw = float(pl.yaw_in_box_deg or 0.0)
    up = pl.axes[2]                  # 상자 z축 방향을 향한 물건 축
    if up == 2:
        return (0.0, 0.0, yaw)
    return (90.0, 0.0, yaw) if up == 1 else (0.0, 90.0, yaw)


def to_packing_result(res: "PlanResult", order_id: str, packing_result_id: str,
                      packing_status: str | None = None) -> PackingResult:
    """계획 결과 → MongoDB PackingResult 문서.
    placements 순서 = 적재 순서. position = 상자 좌표계 최소 모서리(mm), rotation = 배치 회전(deg).
    부분 재계획 결과면 이미 놓인 물건(fixed_items)을 앞에 붙인다."""
    status = packing_status or ("planned" if res.success else "failed")
    items = list(res.fixed_items) + list(res.items)
    return PackingResult(packing_result_id, order_id, res.box.box_id if res.box else "", status,
                         [PlacementDoc(it.instance_id, tuple(it.placement.pos_mm), placement_rotation(it.placement))
                          for it in items])


def loading_priority(pairs: list[tuple[SceneObj, ProductInfo]], pcfg: PackingConfig) -> dict[str, int]:
    """온톨로지 기반 적재 순서 [제안].

    0) 냉동 → 냉장 → 상온 (온도 층 규칙: 차가운 것을 먼저·아래에)
    1) 위에 쌓을 수 있는 물건 먼저 (취급주의·귀중품·윗면 비평탄 물건은 나중, 위쪽)
    2) 파손 위험 낮은 것 먼저
    3) 무거운 것 먼저
    4) 큰 것 먼저
    """
    from .bin_packing import TEMP_RANK
    def key(pair):
        _, o = pair
        probe = Item("", o.product_id, o.local_dims(), fragility=o.fragility, is_valuable=o.is_valuable,
                     shape=o.shape)
        no_stack = bool(probe.no_stack_reason(pcfg))
        return (TEMP_RANK.get(o.temperature, 2), no_stack, round(o.fragility, 3), -o.weight_g, -(o.width_mm * o.length_mm * o.height_mm))
    return {obj.instance_id: rank for rank, (obj, _) in enumerate(sorted(pairs, key=key))}


def _icepack_items(objects: list[SceneObj], cfg: IcePackConfig) -> tuple[list[Item], dict[str, SceneObj]]:
    seen = [o for o in objects if o.product_id == cfg.product_id][:cfg.count]
    x, y, z, yaw = cfg.pick_pose
    while len(seen) < cfg.count:  # 인지가 못 찾으면 고정 공급 위치에서 집는다고 가정
        seen.append(SceneObj(f"ICEPACK-{len(seen) + 1}", cfg.product_id, 1.0, x, y, z, yaw))
    l, w, h = cfg.dims_mm
    items = [Item(o.instance_id, cfg.product_id, (max(l, w), min(l, w), h), cfg.weight_g,
                  fragility=0.0, temperature="frozen", is_icepack=True, priority=-1) for o in seen]
    return items, {o.instance_id: o for o in seen}


def _try_boxes(items: list[Item], boxes: list[Box], objs: dict[str, SceneObj], cfg: PlannerConfig,
               max_table_h: float) -> tuple[str, PlanResult | None, str]:
    """작은 상자부터 시도. (상태, 결과, 마지막 실패 사유)"""
    packable = False
    reason = ""
    for box in sorted(boxes, key=lambda b: b.volume):
        sols: list[PackingSolution] = pack_items(items, box, cfg.gripper, cfg.packing)
        if not sols:
            continue
        packable = True
        for sol in sols[:cfg.max_solutions_to_check]:
            planned: list[PlannedItem] = []
            ordered = reorder_by_priority(sol.placements, box, cfg.gripper, cfg.packing)
            for seq, pl in enumerate(ordered, start=1):
                pi = plan_item_motion(seq, pl, objs[pl.item.instance_id], box, cfg.pose_for(box),
                                      cfg.gripper, cfg.motion, max_table_h)
                if not pi.reachable:
                    reason = f"{box.box_id}: {pi.instance_id} {pi.unreachable_pose} 도달 불가"
                    break
                planned.append(pi)
            else:
                errors = validate_plan(planned, box, cfg.gripper, cfg.packing, cfg.motion)
                errors += _apply_tool_push(planned, box, cfg)
                if errors:
                    reason = "; ".join(errors[:3])
                    continue
                return OK, PlanResult(True, OK, f"상자 {box.box_id} 선택, {len(planned)}개 적재",
                                      box=box, items=planned, utilization=sol.utilization,
                                      icepack_contact_ratio=sol.icepack_contact_ratio,
                                      score=sol.score), ""
    return ("UNREACHABLE_OR_INVALID" if packable else NO_FEASIBLE_BOX), None, reason


SAME_KIND_MODES = ("same_kind", "group", "같은 물체끼리")


def _phase_mask(o: ProductInfo, phase: int) -> ProductInfo:
    """Phase 에서 아직 쓰지 않는 온톨로지 속성은 기본값으로 둔다 (흐름도 '온톨로지 항목 → Phase' 표)."""
    if phase < 2:
        o = replace(o, weight_g=0.0, shape="box")
    if phase < 3:
        o = replace(o, is_valuable=False, fragility=0.0)
    return o


def _match_db_dims(measured: tuple[float, float, float], db: tuple[float, float, float]) -> tuple[float, float, float]:
    """잰 크기 (긴 변, 짧은 변, 높이) 순서에 DB 크기 세 개를 가장 가깝게 맞춘다 (높이 축 · 수평 두 변 구분 유지)."""
    from itertools import permutations
    best = min(permutations(db), key=lambda p: sum(abs(a - b) for a, b in zip(p, measured)))
    L, W, H = best
    return (max(L, W), min(L, W), H)


def _table_lying(obj) -> bool:
    """인지 쿼터니언의 위를 향한 축이 물건 로컬 z(높이)가 아니면 작업대에 누운 물건 (2026-12-03)."""
    if getattr(obj, "quat", None) is None:
        return False
    import numpy as np
    from .transforms import quat_to_matrix
    return int(np.argmax(np.abs(quat_to_matrix(obj.quat)[2, :]))) != 2


def pick_xy_in_box(obj, bp: BoxPose) -> tuple[float, float]:
    """집을 자리(선반 좌표계 m) → 상자 좌표계 mm. [5단계] 동작 시간 계산용 (상자 밖 좌표)."""
    c_, s_ = math.cos(bp.yaw), math.sin(bp.yaw)
    dx, dy = (obj.x_m - bp.x) * 1000.0, (obj.y_m - bp.y) * 1000.0
    return (c_ * dx + s_ * dy, -s_ * dx + c_ * dy)


def _items_for_box(items: list[Item], objs: dict[str, SceneObj], cfg: PlannerConfig, box) -> list[Item]:
    """상자마다 놓는 자리가 다르면(DB corners) 집는 자리를 그 상자 좌표계로 다시 계산한다."""
    if not cfg.box_poses:
        return items
    bp = cfg.pose_for(box)
    return [replace(i, pick_xy_mm=pick_xy_in_box(objs[i.instance_id], bp)) if i.instance_id in objs else i
            for i in items]


def table_layout_problems(objects: list[SceneObj], products: dict[str, ProductInfo], boxes, cfg: PlannerConfig
                          ) -> list[str]:
    """시작 시 작업대 배치 제약 (2026-11-28): 판 안 · 물건끼리 안 겹침 · 상자 놓는 자리 밖."""
    from .box_frame import box_region, check_table_layout
    regions = {}
    for b in boxes:
        bx = to_box(b)
        if bx.box_id in cfg.box_poses or not cfg.box_poses:
            regions[bx.box_id] = box_region(cfg.pose_for(bx), bx.inner_mm, cfg.keepout_margin_mm)
    return check_table_layout(objects, products, regions, cfg.board_mm)


def _executable(pls: list[Placement], box: Box, pcfg: PackingConfig, objs: dict[str, SceneObj], cfg: PlannerConfig,
                table_h: float, fixed: list[Placement] = (), check_reach: bool = True) -> list[str]:
    """완성된 배치(pls, 앞쪽 len(fixed) 개는 이미 놓인 물건)를 실행할 수 있는지. 반환: 오류 목록.
    check_reach=False: 로봇 도달은 보지 않고 들어가는지(손가락 자리 · 도구 밀기 길)만 본다 — 상자를 고르는 기준."""
    from .tool_push import assign_tool_push
    new = list(pls)[len(fixed):]
    key = lambda p: (round(p.pos_mm[2], 1), TEMP_RANK.get(p.item.temperature, 2), -p.item.volume)
    ordered = reorder_by_priority(new, box, cfg.gripper, pcfg, key, list(fixed))
    for k, pl in enumerate(ordered if check_reach else (), 1):
        obj = objs.get(pl.item.instance_id)
        if obj is None:
            continue
        pi = plan_item_motion(k, pl, obj, box, cfg.pose_for(box), cfg.gripper, cfg.motion, table_h, cfg.tipping)
        if not pi.reachable:
            return [f"{pl.item.instance_id}: {pi.unreachable_pose} 도달 불가"]
    return assign_tool_push(ordered, box, cfg.gripper, pcfg, list(fixed))[1]


def pick_reach_problems(items: list[Item], objs: dict[str, SceneObj], cfg: PlannerConfig) -> list[str]:
    """집을 자리가 로봇 도달 범위 밖인 물건 (베이스 축에서 수평 거리, 상자와 상관없음). 2026-11-29."""
    bx, by, _ = cfg.motion.robot_base_in_shelf_m
    out = []
    for it in items:
        o = objs.get(it.instance_id)
        if o is None:
            continue
        d = math.hypot(o.x_m - bx, o.y_m - by) * 1000.0
        if not cfg.motion.reach_min_mm <= d <= cfg.motion.reach_max_mm:
            out.append(f"{it.instance_id}({it.product_id}) 집을 자리 ({o.x_m * 1000:.0f}, {o.y_m * 1000:.0f}) 가 로봇에서 "
                       f"{d:.0f} mm — 범위 {cfg.motion.reach_min_mm:.0f} ~ {cfg.motion.reach_max_mm:.0f} mm 밖")
    return out


def _apply_tool_push(planned: list[PlannedItem], box: Box, cfg: PlannerConfig,
                     fixed: list[Placement] | None = None) -> list[str]:
    """손가락 여유를 배치 제약에서 뺐으므로(2026-11-27) 넣는 순서대로 손가락 자리를 보고,
    없으면 도구로 밀어 넣을 '먼저 내려놓을 자리'를 정한다. 반환: 오류 목록."""
    from .tool_push import assign_tool_push
    tps, errors = assign_tool_push([it.placement for it in planned], box, cfg.gripper, cfg.packing, fixed or [])
    for it, tp in zip(planned, tps):
        it.tool_push = tp
        if tp is not None:
            it.warnings.append(f"{it.instance_id}: 손가락 자리가 좁아 {tp.dist_mm:.0f}mm 옆에 내려놓고 도구로 "
                               f"{'+' if tp.sign > 0 else '−'}{tp.axis_name} 방향으로 밀어 넣음")
    return errors


PPO_TIP_SHAPES = ("box", "cylinder", "hex_prism")   # 2026-12-02: PPO 는 원통 · 육각기둥도 눕힘 (구르면 CV 바닥 면적 벌점으로 배움)


def tip_eligible(it: Item, pcfg: PackingConfig, shapes=("box",)) -> bool:
    """밀어서 눕혀도 되는 물건: 네모난 상자형(기존 계획) 또는 shapes, 위 적재 금지 아님(취급주의·귀중품 제외), 아이스팩 아님."""
    return it.shape in shapes and not it.no_stack_reason(pcfg) and not it.is_icepack and not it.push_down


def product_instances(objects: list[SceneObj], frame_id: str = "shelf") -> list[ProductInstance]:
    """인식된 개별 물체 → MongoDB ProductInstance 문서 (instance_id, product_id, perception_result_id, instance_pose).
    측정 크기는 실제 스키마에 필드가 없어 저장하지 않는다 (계획 계산에만 사용)."""
    from .transforms import quat_from_yaw
    return [ProductInstance(o.instance_id, o.product_id, o.perception_result_id, (o.x_m, o.y_m, o.z_m),
                            o.quat if o.quat is not None else quat_from_yaw(o.yaw_rad), frame_id)
            for o in objects]


measured_instances = product_instances   # 이전 이름 호환


def _prepare_items(order: dict[str, int], objects: list[SceneObj], products: dict[str, ProductInfo],
                   cfg: PlannerConfig) -> tuple[list[Item], dict[str, SceneObj], list[str]]:
    """D1 매칭 → 파지 폭 검사 → [1단계] 크기 검출 → Item 목록. 실패하면 PlanningError.
    create_plan(처음 계획)과 replan_remaining(부분 재계획)이 같이 쓴다."""
    # ---------------------------------------------------------------- D1 매칭
    # 주문 수량만큼 인식된 개별 상품(instance)을 신뢰도 순으로 고른다
    # 인지(YOLO) 클래스 이름 → product_id, 크기로 오검출 거르기 (perception_map.py)
    from .perception_map import filter_false_positives, map_objects
    objects, fp_warn = filter_false_positives(map_objects(objects), products, cfg.fp_reject_mm)
    pairs, warnings = match_order(order, objects, products, cfg.min_confidence, cfg.dim_tolerance_mm)
    warnings = fp_warn + warnings

    # ---------------------------------------------------------------- [1단계] 크기 검출
    # 인지 치수(x,y,z) + 쿼터니언 → 위를 향한 축 = 높이, 나머지 긴 쪽 = 긴 변 (box_selector.measure_from_pose)
    #   입력: CV 물체 검출 후 나오는 쿼터니언 (+ CV 가 재면 치수 x,y,z)
    #   (a) CV 치수 + 쿼터니언 → 그 치수를 쿼터니언으로 돌려 높이·긴 변·짧은 변 결정
    #   (b) 쿼터니언만 → DB Product 크기를 상품 좌표계(x=length, y=width, z=height)로 보고 쿼터니언으로 돌림
    #       [확인 필요] 인지 파트의 상품 좌표계 정의가 이 축 순서와 같아야 한다
    #   (c) 쿼터니언도 없음 → DB 크기를 '바닥에 그대로 놓였다'고 보고 사용
    dims_of: dict[str, tuple[float, float, float]] = {}
    measured_pairs = []
    for obj, o in pairs:
        if obj.quat is not None:
            if cfg.use_measured_dims and min(obj.dims_m) > 0:                      # (a)
                src = obj.dims_m
            else:                                                                   # (b)
                src = (o.length_mm / 1000.0, o.width_mm / 1000.0, o.height_mm / 1000.0)
            L, W, H, yaw = measure_from_pose(src, obj.quat)
            # 크기는 DB 값 (2026-11-28): CV 치수는 놓인 방향을 정하는 데만 쓰고, 그 방향에 DB 크기를 맞춘다
            #   → 쥐는 폭 · 벌림 폭 · 배치가 모두 DB 실측 크기 기준
            db = _match_db_dims((L, W, H), (o.length_mm, o.width_mm, o.height_mm))
            if max(abs(a - b) for a, b in zip(db, (L, W, H))) > cfg.dim_tolerance_mm:
                warnings.append(f"{obj.instance_id}({o.product_id}): 잰 크기 {L:.0f}×{W:.0f}×{H:.0f} ≠ DB "
                                f"{db[0]:.0f}×{db[1]:.0f}×{db[2]:.0f} → DB 크기 사용")
            dims_of[obj.instance_id] = db
            obj = replace(obj, yaw_rad=yaw)
        else:                                                                       # (c)
            dims_of[obj.instance_id] = o.local_dims()
        measured_pairs.append((obj, o))
    pairs = measured_pairs

    prio = loading_priority(pairs, cfg.packing)
    lim = cfg.gripper.max_open_mm - cfg.gripper.open_margin_mm
    pick_in_box = lambda obj: pick_xy_in_box(obj, cfg.box_pose)   # 상자별 자리는 상자를 고를 때 다시 계산 (_items_for_box)

    items = []
    for obj, o in pairs:
        dims, grip_w, push = dims_of[obj.instance_id], o.grip_width_mm, False
        L, W, T = sorted(o.local_dims(), reverse=True)        # DB 크기: 긴 변 · 중간 변 · 가장 얇은 변
        if o.shape == "box" and not o.grip_width_mm and W > lim + 1e-6 and T <= lim + 1e-6:
            # 밀어 놓기: 눕히면 못 잡는 물건 → 가장 얇은 변을 쥐고 세워 넣은 뒤 밀어 눕힌다 (상자 안 자세 = 눕힘)
            dims, grip_w, push = (L, W, T), T, True
            warnings.append(f"{obj.instance_id}({o.product_id}): 눕히면 RG2 로 못 잡아 밀어 놓기 "
                            f"(두께 {T:.0f}mm 를 쥐고 세워 넣은 뒤 밀어서 눕힘)")
        # 무게중심 (DB com_x · com_y · com_z): 놓인 자세의 축이 DB 축과 같을 때만 쓴다 (세워 둔 물건 등은 축이 달라 중심)
        com_off = (0.0, 0.0, 0.0)
        if o.com_mm is not None:
            if not push and all(abs(a - b) <= cfg.dim_tolerance_mm for a, b in zip(dims, o.local_dims())):
                com_off = o.com_offset_local()
            else:
                warnings.append(f"{obj.instance_id}({o.product_id}): 놓인 자세가 DB 축과 달라 무게중심 대신 중심을 쥠")
        lying_now = _table_lying(obj)
        if lying_now:
            warnings.append(f"{obj.instance_id}({o.product_id}): 작업대에 누워 있음 (지금 자세 "
                            f"{dims[0]:.0f}×{dims[1]:.0f}×{dims[2]:.0f})")
        items.append(Item(obj.instance_id, o.product_id, dims, o.weight_g, o.fragility, o.temperature,
                          o.allow_tipping, priority=prio[obj.instance_id], is_valuable=o.is_valuable, shape=o.shape,
                          grip_width_mm=grip_w, push_down=push, pick_xy_mm=pick_in_box(obj), com_offset_mm=com_off,
                          table_lying=lying_now))
    objs = {obj.instance_id: obj for obj, _ in pairs}
    # RG2로 집을 수 없는 물건은 계획 전에 거른다. 지금 놓인 방향(측정 크기) 기준으로 본다:
    # 위에서 집으므로 수평 두 변 중 짧은 변(또는 온톨로지 grip_width_mm) + 벌림 여유 ≤ 최대 벌림 폭
    # 예) 몽쉘 230×110×60 눕힘: 110+20=130 > 110 → 불가 / 옆으로 세움(높이 110): 60+20=80 → 가능
    too_wide = sorted({f"{it.product_id}({(it.grip_width_mm or min(it.dims_mm[:2])):.0f}mm)" for it in items
                       if (it.grip_width_mm or min(it.dims_mm[:2])) > lim + 1e-6})
    if too_wide:
        raise PlanningError(GRIP_WIDTH_EXCEEDED,
                            f"RG2 최대 {cfg.gripper.max_open_mm:.0f}mm − 여유 {cfg.gripper.open_margin_mm:.0f}mm"
                            f" = {lim:.0f}mm 보다 넓어 위에서 집을 수 없음: {', '.join(too_wide)}")
    return items, objs, warnings


def create_plan(order: dict[str, int], objects: list[SceneObj], products: dict[str, ProductInfo],
                boxes: list[Box], cfg: PlannerConfig, pack_mode: str = "simple",
                preferred_box: str = "") -> PlanResult:
    """사용자가 고른 상자(preferred_box = box_id "1" | "2" | "2-1") 하나에만 계획한다.

    결정사항 (2026-11-27 공통): 상자는 UI 또는 음성으로 고르고, 알고리즘이 고르거나 바꾸지 않는다.
      - 안 골랐으면 BOX_NOT_SELECTED, 목록에 없으면 UNKNOWN_BOX
      - 고른 상자에 다 안 들어가면 BOX_TOO_SMALL (노드가 /alert "더 큰 상자로 바꾸세요" 후 주문 중단)

    TODO(계획 · 통합): 상자 자동 선택 · 자동 변경. 팀 결정 전까지 만들지 않는다.
      필요해지면 plan_in_boxes(boxes 전체) 결과 상자가 preferred_box 와 다를 때 /plan/confirm 으로 사용자 확인.
    """
    box_list = [to_box(b) for b in boxes]
    if not preferred_box:
        return PlanResult(False, BOX_NOT_SELECTED, "상자를 고르지 않았습니다. UI 또는 음성으로 상자를 골라 주세요.")
    chosen = [b for b in box_list if b.box_id == preferred_box]
    if not chosen:
        return PlanResult(False, UNKNOWN_BOX, f"상자 {preferred_box!r} 가 상자 목록"
                                              f"({', '.join(b.box_id for b in box_list)})에 없습니다.")
    res = plan_in_boxes(order, objects, products, chosen, cfg, pack_mode, preferred_box, allow_partial=False)
    if not res.success and res.error_code == NO_FEASIBLE_BOX:
        res.box_traces = [f"원래 결과: {res.message}"] + list(res.box_traces)
        res.error_code = BOX_TOO_SMALL
        res.message = (f"물건이 {BOX_LABELS.get(preferred_box, preferred_box + '호')} 상자에 다 들어가지 않습니다. "
                       f"더 큰 상자로 바꾸세요.")
    return res


def plan_in_boxes(order: dict[str, int], objects: list[SceneObj], products: dict[str, ProductInfo],
                  boxes: list[Box], cfg: PlannerConfig, pack_mode: str = "simple",
                  preferred_box: str = "", allow_partial: bool = True) -> PlanResult:
    """주어진 상자 목록 안에서 계획 (배치 알고리즘). create_plan 은 고른 상자 하나만 넘긴다.
    여러 상자를 넘기면 다 들어가는 가장 작은 상자를 고른다 (알고리즘 시험 · 이후 자동 선택용).
    pack_mode: simple(그냥 적재) | same_kind(같은 물체끼리).

    한 상자 적재 (allow_partial, 2026-11-27): 가장 큰 상자에도 다 안 들어가면(NO_FEASIBLE_BOX)
    가장 큰 상자 하나에 들어가는 만큼만 계획하고 남은 물건을 res.leftover 로 돌려준다 (_plan_partial)."""
    if cfg.table_check in ("warn", "error"):
        probs = table_layout_problems(objects, products, boxes, cfg)
        if probs and cfg.table_check == "error":
            return PlanResult(False, TABLE_LAYOUT_INVALID,
                              "작업대 배치 제약 위반 (물건을 판 안 · 서로 안 겹치게 · 상자 놓는 자리 밖에 두세요): "
                              + "; ".join(probs[:4]))
    else:
        probs = []
    res = _plan_in_boxes_all(order, objects, products, boxes, cfg, pack_mode, preferred_box)
    if probs:
        res.warnings = [f"작업대 배치: {p}" for p in probs] + res.warnings
    if res.success or cfg.mode == "ppo" or not allow_partial or res.error_code != NO_FEASIBLE_BOX or not boxes:
        return res
    part = _plan_partial(order, objects, products, boxes, cfg, pack_mode)
    if part is None:
        return res
    part.box_traces = [f"전부 넣기 실패: {res.message}"] + res.box_traces + part.box_traces
    return part


def _plan_partial(order: dict[str, int], objects: list[SceneObj], products: dict[str, ProductInfo],
                  boxes: list[Box], cfg: PlannerConfig, pack_mode: str) -> PlanResult | None:
    """가장 큰 상자 하나에 가장 많이(개수 → 부피 순) 들어가는 주문 일부를 찾는다.
    후보 = 상품별 개수 조합 (최대 5개라 32가지 이하). 빠른 확인(시간 상한 짧게, 3D 탐색 없이)으로 고른 뒤 정식 계획."""
    from itertools import product as cartesian
    t0 = time.perf_counter()
    big = max((to_box(b) for b in boxes), key=lambda b: b.volume)
    pids = [p for p, q in order.items() if q > 0]
    vol = {p: (products[p].length_mm * products[p].width_mm * products[p].height_mm) if p in products else 0.0
           for p in pids}
    combos = []
    for counts in cartesian(*[range(order[p], -1, -1) for p in pids]):
        n = sum(counts)
        if 0 < n < sum(order[p] for p in pids):
            combos.append((n, sum(c * vol[p] for c, p in zip(counts, pids)), counts))
    combos.sort(key=lambda c: (-c[0], -c[1]))
    quick = replace(cfg, exact_time_budget_s=min(0.5, cfg.exact_time_budget_s), fallback_search=False)
    for n, _, counts in combos:
        sub = {p: c for p, c in zip(pids, counts) if c > 0}
        r = _plan_in_boxes_all(sub, objects, products, [big], quick, pack_mode, "")
        if not r.success:
            continue
        r = _plan_in_boxes_all(sub, objects, products, [big], cfg, pack_mode, "")
        if not r.success:
            continue
        left = {p: order[p] - sub.get(p, 0) for p in pids if order[p] - sub.get(p, 0) > 0}
        r.leftover = left
        names = ", ".join(f"{products[p].product_name if p in products else p} {c}개" for p, c in left.items())
        r.message = f"[한 상자 적재] {big.box_id} 에 {n}개 적재, 남은 물건 {names} — " + r.message
        r.warnings.append(f"가장 큰 상자 {big.box_id} 에도 다 안 들어가 {n}개만 적재, 남은 물건: {names}")
        r.compute_ms = (time.perf_counter() - t0) * 1000.0
        return r
    return None


def _plan_in_boxes_all(order: dict[str, int], objects: list[SceneObj], products: dict[str, ProductInfo],
                       boxes: list[Box], cfg: PlannerConfig, pack_mode: str = "simple",
                       preferred_box: str = "") -> PlanResult:
    """주문 물건 전부를 넣는 계획 (plan_in_boxes 본체)."""
    t0 = time.perf_counter()
    boxes = [to_box(b) for b in boxes]

    def finish(res: PlanResult) -> PlanResult:
        res.compute_ms = (time.perf_counter() - t0) * 1000.0
        return res

    n_items = sum(q for q in order.values() if q > 0)
    if n_items > cfg.max_items:
        return finish(PlanResult(False, TOO_MANY_ITEMS, f"주문 물건 {n_items}개 > 최대 {cfg.max_items}개"))

    # ---------------------------------------------------------------- [준비] Phase 별 온톨로지 속성
    # Phase 1 은 크기·온도만 쓴다 → 무게·형태·귀중품·파손은 기본값으로 둔다 (흐름도 '온톨로지 항목 → Phase')
    group = pack_mode in SAME_KIND_MODES
    phase = max(2, cfg.phase) if cfg.mode == "ppo" else cfg.phase
    products = {k: _phase_mask(v, phase) for k, v in products.items()}
    if group:
        cfg = replace(cfg, packing=replace(cfg.packing, w_same_kind=3.0))
    if cfg.phase < 3:
        cfg = replace(cfg, icepack=replace(cfg.icepack, enabled=False))

    try:
        items, objs, warnings = _prepare_items(order, objects, products, cfg)
    except PlanningError as e:
        return finish(PlanResult(False, e.code, e.message))
    max_table_h = max(i.dims_mm[2] for i in items)
    # 집을 자리 도달 검사는 상자와 상관없으므로 상자를 고르기 전에 한 번만 (2026-11-29). 멀면 상자를 바꾸지 않고 알린다
    far = pick_reach_problems(items, objs, cfg)
    if far:
        return finish(PlanResult(False, UNREACHABLE, "집을 수 없는 자리: " + "; ".join(far[:3]) + " → 물건을 옮겨 주세요",
                                 warnings=warnings))

    if cfg.mode == "ppo":
        from .phase2_plan import plan_ppo
        r = plan_ppo(items, objs, boxes, cfg, warnings, max_table_h, preferred_box,
                     explore=bool(cfg.ppo_learn_dir))
        if r.success or not cfg.ppo_fallback:
            return finish(r)
        warnings = [*warnings, f"PPO 배치 실패 → 기존 알고리즘으로 계획: {'; '.join((r.box_traces or [r.message])[:3])}"]
        cfg = replace(cfg, mode="exact")

    # ---------------------------------------------------------------- [3]~[6단계] 상자 결정 + 배치
    # exact: [3] 빠른 탈락 → [4] 큰 것부터 + EMS 첫 답 → [5] 분기 한정 → [6] 처음 다 들어가는 상자
    # ems  : [4] 만 (물건이 exact_max_items 보다 많을 때 자동 전환)
    # [2단계] 측정 오차(간격·높이 여유)는 PackingConfig 로 모든 검사에 들어간다
    traces: list[str] = []
    use_exact = cfg.mode == "exact" and len(items) <= cfg.exact_max_items
    if cfg.mode == "exact" and not use_exact:
        warnings.append(f"물건 {len(items)}개 > {cfg.exact_max_items}개 → 분기 한정 대신 EMS 사용")
    if cfg.mode in ("ems", "exact"):
        tries = []
        if cfg.icepack.enabled and any(i.is_cold for i in items):
            ice_items, ice_objs = _icepack_items(objects, cfg.icepack)
            objs.update(ice_objs)
            tries.append((items + ice_items, True))
        tries.append((items, False))
        def executable(pls_, box_, pcfg_):
            """분기 한정이 답으로 받기 전 검사: 넣는 순서(아래층 → 냉동 · 냉장 · 상온 → 큰 것)대로
            손가락 자리 · 도구 밀기 길이 있고, 놓는 자리가 로봇 도달 범위 안인지."""
            return _executable(pls_, box_, pcfg_, objs, cfg, max(i.dims_mm[2] for i in items))

        def select(its_, pcfg_):
            if use_exact and not group:
                return select_box_exact(its_, boxes, cfg.gripper, pcfg_, preferred_box, cfg.exact_time_budget_s,
                                        accept=lambda pls_, box_: executable(pls_, box_, pcfg_),
                                        fits=lambda pls_, box_: _executable(pls_, box_, pcfg_, objs, cfg, 0.0,
                                                                            check_reach=False),
                                        items_for=lambda box_: _items_for_box(its_, objs, cfg, box_))
            return select_box_ems(its_, boxes, cfg.gripper, pcfg_, preferred_box, group)

        all_faces = cfg.tipping.enabled and cfg.tipping.all_faces
        for its, with_ice in tries:
            pcfg_used = cfg.packing
            if all_faces:
                # 가로 · 세로 · 높이 면을 모두 바닥 면 후보로 (6방향) 한 번에 푼다. 세우는 동작 시간은 비용에 들어간다
                its = [replace(i, allow_tipping=tip_eligible(i, cfg.packing)) for i in its]
                pcfg_used = replace(cfg.packing, allow_tipping=True)
            r, trs = select(its, pcfg_used)
            traces += trs
            if all_faces and r is not None and any(p.tipped for p in r.placements):
                n_tip = sum(1 for p in r.placements if p.tipped)
                warnings.append(f"가로 · 세로 · 높이 면을 모두 써서 물건 방향을 바꿈(밀어서 세우기 · 눕히기 {n_tip}개)")
            # ------------------------------------------------------------ 세우기 (2026-11-28 규칙, all_faces=False 기본)
            # ① 눕힌 자세(가로 0° · 세로 90°)만으로 가장 작은 상자 r
            # ② 가로 · 세로 · 높이 면 6방향(세움 포함)으로 가장 작은 상자 r2
            # → r2 가 **더 작은 상자**면 세운 계획 채택, 아니면 눕힌 계획 (같은 상자면 세우지 않음: 밀기 · 재인식 동작이 늘어서)
            #   눕혀서는 어느 상자에도 안 들어가면(r 없음) 세운 계획
            if cfg.tipping.enabled and not all_faces:
                tip_its = [replace(i, allow_tipping=tip_eligible(i, cfg.packing)) for i in its]
                r2, trs2 = select(tip_its, replace(cfg.packing, allow_tipping=True))
                r_far, r2_far = getattr(r, "unreachable", False), getattr(r2, "unreachable", False)
                if r2 is not None and (r is None or (not r2_far and r2.box.volume < r.box.volume - 1e-6)
                                       or (r_far and not r2_far and r2.box.volume <= r.box.volume + 1e-6)):
                    n_tip = sum(1 for p in r2.placements if p.tipped)
                    warnings.append(f"물건 방향을 바꿔(밀어서 세우기 · 눕히기 {n_tip}개) {r2.box.box_id} 에 적재 "
                                    f"(바꾸지 않으면 {r.box.box_id if r else '맞는 자리 없음'})")
                    traces += [f"[방향 바꾸기 허용] {t}" for t in trs2]
                    r = r2
            if r is None:
                continue
            if getattr(r, "unreachable", False):
                # 들어가는 가장 작은 상자인데 로봇이 놓을 수 없음 → 큰 상자로 바꾸지 않고 알림 (2026-11-29)
                return finish(PlanResult(False, UNREACHABLE, f"{r.box.box_id} 에 다 들어가지만 놓을 자리가 로봇 도달 범위 밖 "
                                         f"(수평 {cfg.motion.reach_max_mm:.0f} mm) → 상자 놓는 자리를 확인해 주세요",
                                         warnings=warnings, box_traces=traces))
            # ------------------------------------------------------------ [7단계] 실행 순서 + 검사
            # 아래층부터 → 같은 층에서는 냉동→냉장→상온 → 부피 큰 것부터 (크기 기준, 16:44 결정)
            # 바꾼 순서에서 제약이 깨지면 원래 순서 유지 (reorder_by_priority)
            from .bin_packing import TEMP_RANK
            size_first = lambda p: (round(p.pos_mm[2], 1), TEMP_RANK.get(p.item.temperature, 2), -p.item.volume)
            ordered = r.placements if group else reorder_by_priority(r.placements, r.box, cfg.gripper,
                                                                     cfg.packing, size_first)
            h = max(i.dims_mm[2] for i in its)
            planned = [plan_item_motion(seq, pl, objs[pl.item.instance_id], r.box, cfg.pose_for(r.box), cfg.gripper,
                                        cfg.motion, h, cfg.tipping) for seq, pl in enumerate(ordered, 1)]
            errors = validate_plan(planned, r.box, cfg.gripper, cfg.packing, cfg.motion)   # D5 유효성 검사
            errors += _apply_tool_push(planned, r.box, cfg)
            for it in planned:
                warnings.extend(it.warnings)
            if errors:
                traces.append(f"{r.box.box_id}: 자세 검사 탈락 ({'; '.join(errors[:2])})")
                continue
            if tries[0][1] and not with_ice:
                warnings.append("아이스팩을 넣을 공간이 없어 아이스팩 없이 계획함")
            if preferred_box and r.box.box_id != preferred_box:
                warnings.append(f"요청 상자 {preferred_box}에 다 들어가지 않아 {r.box.box_id} 사용")
            from .bin_packing import score_solution
            score, ice = score_solution(r.box, ordered, cfg.gripper, cfg.packing)
            free = [(sp.x1, sp.y1, sp.z1, *sp.dims) for sp in r.spaces]
            height = getattr(r, "height", None) or getattr(r, "height_used", 0.0)
            tag = "EXACT" if use_exact and not group else "EMS"
            return finish(PlanResult(True, OK, f"[{tag}] 상자 {r.box.box_id} 선택, {len(planned)}개 적재 "
                                               f"(채움률 {r.utilization:.0%}, 높이 {height:.0f}mm)",
                                     box=r.box, items=planned, utilization=r.utilization,
                                     icepack_contact_ratio=ice, score=score, warnings=warnings,
                                     box_traces=traces, method=tag.lower(), free_spaces=free))
        if not cfg.fallback_search:
            return finish(PlanResult(False, NO_FEASIBLE_BOX, "모든 상자에 다 넣지 못함", warnings=warnings,
                                     box_traces=traces, method=cfg.mode))
        warnings.append("맞는 상자가 없어 3D 탐색으로 재계획")

    # 규칙 모드 (팀 규칙 2~4). 아이스팩·온도 분리는 규칙에 없으므로 차가운 물건이 있으면 탐색 모드로
    if cfg.mode == "rule":
        if cfg.icepack.enabled and any(i.is_cold for i in items):
            warnings.append("차가운 물건이 있어 아이스팩 배치를 위해 3D 탐색 모드 사용")
        else:
            box, pls, trs = select_box(items, boxes, cfg.gripper, cfg.packing, cfg.rule, group)
            traces = [t.summary() for t in trs]
            if box is not None:
                planned = [plan_item_motion(seq, pl, objs[pl.item.instance_id], box, cfg.pose_for(box), cfg.gripper,
                                            cfg.motion, max_table_h) for seq, pl in enumerate(pls, 1)]
                errors = validate_plan(planned, box, cfg.gripper, cfg.packing, cfg.motion)
                errors += _apply_tool_push(planned, box, cfg)
                if not errors:
                    from .bin_packing import score_solution
                    score, _ = score_solution(box, pls, cfg.gripper, cfg.packing)
                    vol = sum(p.item.volume for p in pls)
                    return finish(PlanResult(True, OK, f"[규칙] 상자 {box.box_id} 선택, {len(planned)}개 적재",
                                             box=box, items=planned, utilization=vol / box.volume, score=score,
                                             warnings=warnings, box_traces=traces, method="rule"))
                traces.append(f"{box.box_id}: 자세 검사 탈락 ({'; '.join(errors[:2])})")
            if not cfg.fallback_search:
                code = NO_FEASIBLE_BOX if all("면적" in t or "높이" in t for t in traces) else INVALID_PLAN
                return finish(PlanResult(False, code, "[규칙] 맞는 상자 없음", warnings=warnings,
                                         box_traces=traces, method="rule"))
            warnings.append("규칙 배치로 맞는 상자가 없어 3D 탐색으로 재계획")

    # ICE: 차가운 물건이 있을 때만 아이스팩 포함해 먼저 시도
    attempts: list[tuple[list[Item], str]] = []
    if cfg.icepack.enabled and any(i.is_cold for i in items):
        ice_items, ice_objs = _icepack_items(objects, cfg.icepack)
        objs.update(ice_objs)
        attempts.append((items + ice_items, "with_icepack"))
    attempts.append((items, "without_icepack"))

    last_status, last_reason = NO_FEASIBLE_BOX, ""
    for its, label in attempts:
        h = max(max_table_h, max(i.dims_mm[2] for i in its))
        status, res, reason = _try_boxes(its, boxes, objs, cfg, h)  # PACK + VAL
        if res is not None:
            if label == "without_icepack" and len(attempts) == 2:
                warnings.append("아이스팩을 넣을 공간이 없어 아이스팩 없이 계획함 (2순위 기능 생략)")
            res.warnings = warnings
            res.box_traces = traces
            res.method = "search"
            return finish(res)
        last_status, last_reason = status, reason or last_reason

    if last_status == NO_FEASIBLE_BOX:
        return finish(PlanResult(False, NO_FEASIBLE_BOX,
                                 "모든 상자에서 제약(크기·손가락 여유·지지율·위 적재 금지)을 만족하는 배치 없음",
                                 warnings=warnings, box_traces=traces))
    code = INVALID_PLAN if "위반" in last_reason or "초과" in last_reason else UNREACHABLE
    return finish(PlanResult(False, code, f"배치는 가능하지만 실행 불가 ({last_reason})", warnings=warnings,
                             box_traces=traces))


# =============================================================================================
# 부분 재계획 — 적재 도중 실패하면 이미 놓인 물건은 그대로 두고 남은 물건만 다시 계획한다
#   1) 이전 계획의 앞 completed_count 개 = 상자 안 고정 물건 (제어가 실제 위치를 주면 그 위치로 바꿈)
#   2) PLACE_OFFSET 이면 실패한 물건도 상자 안에 있으므로 실제 위치로 고정 (위치 모르면 REPLAN_NEEDS_POSE)
#   3) 남은 물건은 재인식 결과에서 다시 매칭 (집기 실패로 위치가 바뀌었을 수 있음)
#   4) 같은 상자 안에서 EMS → 분기 한정. 고정 물건은 '움직이지 않는 장애물'로 탐색 시작 상태에 들어간다
#   5) 새 물건만 순서·자세를 만들고, 고정 물건을 포함해 처음부터 다시 검사한다
#   상자는 바꾸지 않는다 (이미 물건이 들어 있음). 자리가 없으면 REPLAN_NO_SPACE → 사람 확인 (⑤ /alert)
# =============================================================================================
def replan_remaining(prev: PlanResult, completed_count: int, failed_item_id: str, reason_code: str,
                     objects: list[SceneObj], products: dict[str, ProductInfo], cfg: PlannerConfig,
                     pack_mode: str = "simple",
                     placed_actual: dict[str, tuple[float, float, float]] | None = None,
                     extra_order: dict[str, int] | None = None) -> PlanResult:
    """prev: 실행 중이던 계획(재계획 결과여도 됨). completed_count: prev.items(= 보낸 goal 의 items) 중
    앞에서부터 성공한 개수.
    extra_order: {product_id: 개수} 남은 물건에 더해 같은 상자에 넣을 물건 (2026-11-29: 물건을 들고 나니 보인 숨은 물건).
    placed_actual: {instance_id: 상자 안 실제 최소 모서리 (x, y, z) mm} — 제어·인지가 잰 값 (없으면 계획 위치).
    objects: 실패 후 다시 인식한 작업대 물건."""
    t0 = time.perf_counter()
    placed_actual = placed_actual or {}

    def finish(res: PlanResult) -> PlanResult:
        res.compute_ms = (time.perf_counter() - t0) * 1000.0
        res.is_replan = True
        return res

    if prev.box is None or not 0 <= completed_count <= len(prev.items):
        return finish(PlanResult(False, REPLAN_BAD_INPUT,
                                 f"completed_count={completed_count}, 이전 계획 {len(prev.items)}개"))
    box, group = prev.box, pack_mode in SAME_KIND_MODES
    phase = max(2, cfg.phase) if cfg.mode == "ppo" else cfg.phase
    products = {k: _phase_mask(v, phase) for k, v in products.items()}
    warnings: list[str] = []

    # (1)(2) 상자 안에 있는 물건 = 고정 장애물
    def at_actual(it: PlannedItem) -> PlannedItem:
        if it.instance_id not in placed_actual:
            return it
        pos = tuple(float(v) for v in placed_actual[it.instance_id])
        moved = max(abs(a - b) for a, b in zip(pos, it.placement.pos_mm))
        if moved > cfg.packing.tolerance_mm:
            warnings.append(f"{it.instance_id} 실제 위치가 계획과 {moved:.0f}mm 다름 → 실제 위치로 고정")
        return replace(it, placement=replace(it.placement, pos_mm=pos))

    # 재계획을 또 재계획하는 경우: prev.fixed_items(이전에 이미 있던 것) + 이번에 성공한 것
    in_box = [at_actual(it) for it in list(prev.fixed_items) + prev.items[:completed_count]]
    failed = next((it for it in prev.items[completed_count:] if it.instance_id == failed_item_id), None)
    if reason_code == REASON_PLACE_OFFSET and failed is not None:
        if failed.instance_id not in placed_actual:
            return finish(PlanResult(False, REPLAN_NEEDS_POSE,
                                     f"{failed_item_id} 가 상자 안에서 틀어졌지만 실제 위치를 받지 못함",
                                     box=box, fixed_items=in_box))
        in_box.append(at_actual(failed))
    blocked = list(prev.blocked)
    if reason_code in REASONS_BLOCK_SPOT and failed is not None:
        p = failed.placement
        blocked.append(replace(p, size_mm=(p.size_mm[0], p.size_mm[1], box.inner_mm[2] - p.pos_mm[2])))
        warnings.append(f"{failed_item_id} 자리 {tuple(round(v) for v in p.pos_mm)}mm: 제어 {reason_code} "
                        f"→ 그 자리를 비우고 재계획")
    fixed = [it.placement for it in in_box]
    obstacles = fixed + blocked
    fixed_ids = {it.instance_id for it in in_box}
    remaining = [it for it in prev.items[completed_count:] if it.instance_id not in fixed_ids]
    extra = {k: int(v) for k, v in (extra_order or {}).items() if int(v) > 0}
    if not remaining and not extra:
        return finish(PlanResult(True, OK, "남은 물건 없음 (재계획 불필요)", box=box, fixed_items=in_box))

    # 고정 물건 자체가 지금도 제약을 만족하는지 (실제 위치가 많이 틀어졌으면 그 위에 쌓을 수 없음)
    chk: list = []
    for p in fixed:
        if check_placement(p.pos_mm, p.size_mm, p.grip_axis_box, box, chk, cfg.gripper, cfg.packing, p.item) is None:
            warnings.append(f"{p.item.instance_id} 실제 위치가 배치 제약을 벗어남 (그대로 장애물로 둠)")
        chk.append(p)

    # (3) 남은 물건 재매칭: 상자 안 물건은 인식 결과에서 뺀다
    order: dict[str, int] = {}
    for it in remaining:
        order[it.product_id] = order.get(it.product_id, 0) + 1
    for pid, n in extra.items():
        order[pid] = order.get(pid, 0) + n
    shelf = [o for o in objects if o.instance_id not in fixed_ids]
    try:
        items, objs, w = _prepare_items(order, shelf, products, cfg)
    except PlanningError as e:
        return finish(PlanResult(False, e.code, e.message, box=box, fixed_items=in_box, warnings=warnings))
    warnings += w
    if cfg.mode == "ppo":                                # 강화학습: 담긴 물건을 두고 남은 물건만 다시 (2026-11-30)
        from .phase2_plan import plan_ppo
        r = plan_ppo(items, objs, [box], cfg, warnings, max(i.dims_mm[2] for i in items), box.box_id,
                     fixed=obstacles, in_box=len(in_box))
        if r.success:
            r.message = f"[재계획·PPO] {box.box_id} 유지, 고정 {len(fixed)}개 + 남은 {len(r.items)}개"
            r.fixed_items, r.blocked, r.warnings = in_box, blocked, warnings
            return finish(r)
        warnings.append(f"PPO 재계획 실패 → 기존 알고리즘으로 계획: {'; '.join((r.box_traces or [r.message])[:3])}")
        if not cfg.ppo_fallback:
            r.box, r.fixed_items, r.blocked, r.warnings = box, in_box, blocked, warnings
            return finish(r)
        cfg = replace(cfg, mode="exact")
    # (4) 같은 상자 안에서 EMS → 분기 한정 (고정 물건 = 시작 상태)
    use_exact = cfg.mode == "exact" and len(items) <= cfg.exact_max_items and not group

    def pack(its, pcfg):
        ems_ = ems_pack_best(its, box, cfg.gripper, pcfg, group, obstacles)
        th = max(i.dims_mm[2] for i in its)
        acc = lambda pls_, box_: _executable(pls_, box_, pcfg, objs, cfg, th, list(obstacles))
        return exact_pack(its, box, cfg.gripper, pcfg, ems_ if ems_.complete else None,
                          cfg.exact_time_budget_s, obstacles, accept=acc) if use_exact else (ems_ if ems_.complete else None)

    items = _items_for_box(items, objs, cfg, box)        # 이 상자 놓는 자리 기준 집는 자리
    if cfg.tipping.enabled and cfg.tipping.all_faces:   # 가로 · 세로 · 높이 면 모두 (2026-11-27)
        items = [replace(i, allow_tipping=tip_eligible(i, cfg.packing)) for i in items]
        r = pack(items, replace(cfg.packing, allow_tipping=True))
    else:
        r = pack(items, cfg.packing)
    if r is None and cfg.tipping.enabled and not cfg.tipping.all_faces:
        # 보통 자세로 자리가 없으면 물건 방향(가로 · 세로 · 높이)을 바꿔 다시 (밀어서 세우기 · 눕히기, 2026-11-27)
        tip_items = [replace(i, allow_tipping=tip_eligible(i, cfg.packing)) for i in items]
        r = pack(tip_items, replace(cfg.packing, allow_tipping=True))
        if r is not None:
            n_tip = sum(1 for p in r.placements[len(obstacles):] if p.tipped)
            warnings.append(f"재계획: 물건 방향을 바꿔(밀어서 세우기 · 눕히기 {n_tip}개) 남은 자리에 적재")
    if r is None:
        return finish(PlanResult(False, REPLAN_NO_SPACE,
                                 f"{box.box_id} 안에 이미 놓인 {len(fixed)}개"
                                 + (f"와 제어가 못 놓는 자리 {len(blocked)}곳" if blocked else "")
                                 + f"을 두고는 남은 {len(items)}개를 넣을 자리 없음",
                                 box=box, fixed_items=in_box, warnings=warnings, blocked=blocked))
    new = r.placements[len(obstacles):]

    # (5) 새 물건만 순서 → 자세 → 고정 물건 포함 검사
    size_first = lambda p: (round(p.pos_mm[2], 1), TEMP_RANK.get(p.item.temperature, 2), -p.item.volume)
    ordered = new if group else reorder_by_priority(new, box, cfg.gripper, cfg.packing, size_first, obstacles)
    h = max(i.dims_mm[2] for i in items)
    planned = [plan_item_motion(len(in_box) + k, pl, objs[pl.item.instance_id], box, cfg.pose_for(box), cfg.gripper,
                                cfg.motion, h, cfg.tipping) for k, pl in enumerate(ordered, 1)]
    errors = validate_plan(planned, box, cfg.gripper, cfg.packing, cfg.motion, obstacles)
    errors += _apply_tool_push(planned, box, cfg, list(obstacles))
    for it in planned:
        warnings.extend(it.warnings)
    if errors:
        return finish(PlanResult(False, INVALID_PLAN, f"재계획 검사 실패: {'; '.join(errors[:2])}", box=box,
                                 fixed_items=in_box, warnings=warnings, blocked=blocked))
    vol = sum(p.item.volume for p in r.placements[:len(fixed)] + new)
    tag = "EXACT" if use_exact else "EMS"
    return finish(PlanResult(True, OK, f"[재계획·{tag}] {box.box_id} 유지, 고정 {len(fixed)}개 + 남은 {len(planned)}개 "
                                       f"(채움률 {vol / box.volume:.0%})",
                             box=box, items=planned, utilization=vol / box.volume, warnings=warnings,
                             method=f"replan_{tag.lower()}", fixed_items=in_box, blocked=blocked,
                             free_spaces=[(sp.x1, sp.y1, sp.z1, *sp.dims) for sp in r.spaces]))


# --------------------------------------------------------------------------- 데모
def _demo(order_json: dict | None = None, table: list[str] | None = None, phase: int = 1) -> PlanResult:
    """주문 JSON(16:44 형식) → 측정 크기 저장 문서 → EMS 계획. 값은 config/*_seed.json 가정값."""
    import os

    from .ontology import load_box_seed, load_product_seed
    from .order_json import BOX_ALIAS_DEFAULT, parse_order, resolve_order
    from .transforms import pose_to_posx, quat_from_yaw

    cdir = os.path.join(os.path.dirname(__file__), "..", "config")
    products = load_product_seed(os.path.join(cdir, "mongo_seed.json"), os.path.join(cdir, "ontology_seed.json"))
    boxes = load_box_seed(os.path.join(cdir, "mongo_seed.json"))
    order_json = order_json or {"order_id": None, "order_status": "ok", "items": [{"name": "빼빼로", "count": 2}],
                                "mode": "simple", "raw_text": "빼빼로 두 개 포장해 줘", "box": "large"}
    table = table or ["pepero_almond", "pepero_almond", "OREO_original", "jelly_red"]
    spots = [(0.20, -0.45), (0.32, -0.45), (0.44, -0.45), (0.20, -0.35), (0.32, -0.35)]
    objects = []
    for k, (pid, (x, y)) in enumerate(zip(table, spots)):
        p = products[pid]
        objects.append(SceneObj(f"INST-{k + 1}", pid, 0.9, x, y, 0.0, 0.0,
                                (p.length_mm / 1000, p.width_mm / 1000, p.height_mm / 1000), quat_from_yaw(0.2 * k),
                                perception_result_id="PR001"))
    parsed = parse_order(order_json)
    order, w = resolve_order(parsed, objects, {k: v.product_name for k, v in products.items()})
    preferred = BOX_ALIAS_DEFAULT.get(parsed.box_hint, parsed.box_hint)
    print(f"주문 {parsed.order_id}: {order}, 상자 요청 {parsed.box_hint!r} → {preferred}")
    print("DB ProductInstance 예:", product_instances(objects)[0].to_doc())
    res = create_plan(order, objects, products, boxes, PlannerConfig(phase=phase), parsed.mode, preferred)
    print(f"[{res.error_code}] {res.message} ({res.method}, {res.compute_ms:.0f} ms)")
    for t in res.box_traces:
        print("  상자 검토:", t)
    for x in parsed.warnings + w + res.warnings:
        print("  경고:", x)
    for it in res.items:
        p = it.placement
        print(f"  #{it.sequence} {products[it.product_id].product_name if it.product_id in products else it.product_id}: "
              f"상자 내 {p.pos_mm} 크기 {p.size_mm} 회전 {p.yaw_in_box_deg:.0f}° RG2 {it.grip_width_mm:.0f}mm "
              f"place posx {[round(v, 1) for v in pose_to_posx(it.poses['place'])]}")
    if res.success:
        print("DB PackingResult 예:", to_packing_result(res, parsed.order_id, f"PK-{parsed.order_id}").to_doc())
    if res.free_spaces:
        big = max(res.free_spaces, key=lambda s: s[3] * s[4] * s[5])
        print(f"  남은 빈 공간 {len(res.free_spaces)}개, 가장 큰 것 {tuple(round(v) for v in big[3:])} mm")
    return res


if __name__ == "__main__":
    _demo()

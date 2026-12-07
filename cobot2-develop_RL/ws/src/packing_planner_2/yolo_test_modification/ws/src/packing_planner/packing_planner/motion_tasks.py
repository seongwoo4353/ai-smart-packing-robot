"""동작 계획 ↔ 동작 제어 협업 모듈: /pack 을 물건별 '집기 · 놓기 작업'으로 풀고, 양쪽이 같은 규칙으로 검사 · 해석한다.

docs/계획-제어_분담_및_주고받는_데이터.md 의 약속을 코드로 옮긴 것. ROS 를 import 하지 않아서 계획과 제어가 같이 쓴다.

  계획 (planner)                               제어 (/pack 서버)
  ─────────────                               ────────────────
  tasks_from_plan(PlanResult)  ─┐             tasks_from_msg(goal.plan)  ← 같은 PickPlaceTask
  check_tasks()  보내기 전 검사 ─┤  /pack goal  check_tasks()  받았을 때 검사
                                └──────────▶  (TCP 자세 · 경로는 제어가 실측으로 정함)
  interpret_result() ◀──────────────────────  make_result()  실패 이유 · 성공 목록을 규칙대로 채움
    → DONE / REPLAN / REPLAN_FULL / STOP

각도 규칙 (선반 좌표계, rad):
  pick_grip_yaw  = 물체 yaw(pick_pose 쿼터니언) + (0 if 긴 변을 쥠 else 90°)   손가락이 닫히는 선의 방향
  place_grip_yaw = box_pose yaw + (0 if 상자 x 축으로 닫힘 else 90°)
  두 값 모두 -90°~+90° 로 정규화 (180° 돌려도 손가락은 같은 선). RG2 장착 방향 보정은 제어가 더한다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .bin_packing import GripperSpec
from .transforms import BoxPose, box_to_shelf, normalize_grip_yaw, quat_from_yaw, yaw_from_quat

AXIS_ON_OBJECT = {0: "length", 1: "width", 2: "height"}
REASONS = ("GRASP_FAILED", "PLACE_OFFSET", "IK_FAILED", "OUT_OF_REACH", "COLLISION", "TIMEOUT", "ABORTED")
STAGES = ("pre_grasp", "grasp", "lift", "pre_place", "place", "retreat")
BLOCK_SPOT_REASONS = ("IK_FAILED", "OUT_OF_REACH")
PICK_STAGES = ("pre_grasp", "grasp", "lift")      # 집는 단계 (2026-11-30): 여기서 안 닿으면 놓을 자리가 아니라 집을 자리 문제


# =========================================================================================== 작업
@dataclass(frozen=True)
class PickPlaceTask:
    """물건 1개를 집어서 놓는 작업. TCP 자세가 아니라 '무엇을 어디서 어디로, 어느 방향으로 쥐고'만 담는다."""
    sequence: int
    instance_id: str
    product_id: str
    # 집기 (선반 좌표계)
    pick_xyz_m: tuple[float, float, float]
    pick_quat: tuple[float, float, float, float]
    pick_grip_yaw_rad: float
    grip_axis_on_object: str                     # "length" | "width"
    # 놓기
    place_center_box_mm: tuple[float, float, float]     # 바닥면 중심 (상자 좌표계)
    place_center_shelf_m: tuple[float, float, float]    # 같은 점을 box_pose 로 바꾼 값 (참고. 최종 변환은 제어)
    place_grip_yaw_rad: float
    grip_axis_in_box: str                        # "x" | "y"
    placed_size_mm: tuple[float, float, float]   # z = 높이
    # 그리퍼
    open_width_mm: float                         # 집으러 내려갈 때 벌림 (기본 최대 110)
    grip_width_mm: float
    weight_g: float = 0.0
    tipped: bool = False
    place_method: str = ""                       # "" | "push_down" (가장 얇은 변을 쥐고 세워 넣은 뒤 밀어 눕힘)
                                                 #    | "tool_push" (손가락 자리가 없어 옆에 내려놓고 도구로 밀어 넣음)
    # 도구로 밀어 넣기 (place_method = "tool_push"): 먼저 release 자리에 놓고 push_axis_in_box 방향으로 push_distance_mm 민다
    release_center_box_mm: tuple[float, float, float] | None = None   # 먼저 내려놓을 자리 바닥면 중심 (상자 좌표계)
    push_axis_in_box: str = ""                   # "x" | "y"
    push_dir: int = 0                            # +1 | −1 (최종 자리 = release + push_dir × 거리)
    push_distance_mm: float = 0.0
    # 무게중심 · 그리퍼 위치 (2026-11-28, grip_point.py). None 이면 pick_xyz_m · place_center_box_mm 를 쥔다
    com_offset_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
    grip_pick_xyz_m: tuple[float, float, float] | None = None
    grip_place_box_mm: tuple[float, float, float] | None = None
    release_width_mm: float = 0.0                # 상자 안에서 놓을 때 벌림. 0 = open_width_mm (이전 메시지)

    @property
    def height_mm(self) -> float:
        return self.placed_size_mm[2]

    @property
    def floor_mm(self) -> float:
        """놓는 바닥 높이 (0 = 상자 바닥, > 0 = 다른 물건 위)."""
        return self.place_center_box_mm[2]

    @property
    def min_corner_mm(self) -> tuple[float, float, float]:
        cx, cy, z = self.place_center_box_mm
        return (cx - self.placed_size_mm[0] / 2.0, cy - self.placed_size_mm[1] / 2.0, z)


def _grip_yaw_on_object(obj_yaw: float, axis: str) -> float:
    return normalize_grip_yaw(obj_yaw + (0.0 if axis == "length" else math.pi / 2))


def _pick_axis(tipped: bool, grip_axis: str, tip_axis: str) -> str:
    """처음 집을 때 쥐는 변. 밀어서 방향을 바꾸는 물건은 미는 축(tip_axis) 쪽을 쥐고 멈춤턱으로 옮긴다.
    밀고 나서 다시 잡을 때는 grip_axis_on_object (이때 "height" = 원래 높이 축도 될 수 있음)."""
    return (tip_axis or "width") if tipped else grip_axis


def _grip_yaw_in_box(box_yaw: float, axis: str) -> float:
    return normalize_grip_yaw(box_yaw + (0.0 if axis == "x" else math.pi / 2))


def tasks_from_plan(res, box_pose: BoxPose) -> list[PickPlaceTask]:
    """계획 쪽: PlanResult(items = PlannedItem) → 작업 목록. /pack 으로 보낼 내용과 같다."""
    out = []
    for it in res.items:
        p, obj = it.placement, it.pick_obj
        if obj is None:
            raise ValueError(f"{it.instance_id}: 집을 물체 정보(pick_obj) 없음")
        quat = obj.quat or quat_from_yaw(obj.yaw_rad)
        axis_obj = "height" if p.item.push_down else AXIS_ON_OBJECT.get(p.grip_axis_local, "")
        tip_axis = AXIS_ON_OBJECT.get(p.axes[2], "") if p.tipped else ""
        axis_box = "xy"[p.grip_axis_box] if p.grip_axis_box in (0, 1) else ""
        center = (p.pos_mm[0] + p.size_mm[0] / 2.0, p.pos_mm[1] + p.size_mm[1] / 2.0, p.pos_mm[2])
        tp = getattr(it, "tool_push", None)
        grip = {}
        if getattr(it, "grip_place_box_mm", None) is not None and any(abs(v) > 1e-9 for v in it.grip_offset_mm):
            g = it.poses["grasp"].position
            grip = dict(com_offset_mm=tuple(it.com_offset_mm), grip_pick_xyz_m=(g[0], g[1], obj.z_m),
                        grip_place_box_mm=tuple(it.grip_place_box_mm))
        method = "push_down" if p.item.push_down else ("tool_push" if tp is not None else "")
        tool = {}
        if tp is not None:
            r = tp.release_pos_mm
            tool = dict(release_center_box_mm=(r[0] + p.size_mm[0] / 2.0, r[1] + p.size_mm[1] / 2.0, r[2]),
                        push_axis_in_box=tp.axis_name, push_dir=int(tp.sign), push_distance_mm=float(tp.dist_mm))
        out.append(PickPlaceTask(
            it.sequence, it.instance_id, it.product_id,
            (obj.x_m, obj.y_m, obj.z_m), tuple(quat),
            _grip_yaw_on_object(obj.yaw_rad, _pick_axis(p.tipped, axis_obj, tip_axis)), axis_obj,
            center, box_to_shelf(box_pose, center), _grip_yaw_in_box(box_pose.yaw, axis_box), axis_box,
            tuple(p.size_mm), float(it.open_width_mm), float(it.grip_width_mm),
            float(p.item.weight_g or 0.0), bool(p.tipped), method, **tool, **grip,
            release_width_mm=float(getattr(it, "release_width_mm", 0.0) or 0.0)))
    return out


def tasks_from_msg(plan) -> list[PickPlaceTask]:
    """제어 쪽: /pack goal 의 PackingPlan 메시지(또는 같은 속성을 가진 객체) → 작업 목록."""
    bp = plan.box_pose
    box_yaw = yaw_from_quat((bp.orientation.x, bp.orientation.y, bp.orientation.z, bp.orientation.w))
    box_pose = BoxPose(bp.position.x, bp.position.y, bp.position.z, box_yaw)
    out = []
    for it in plan.items:
        q = it.pick_pose.pose.orientation
        quat = (q.x, q.y, q.z, q.w)
        pos = it.pick_pose.pose.position
        c = it.place_center_mm
        center = (c.x, c.y, c.z)
        s = it.placed_size_mm
        out.append(PickPlaceTask(
            int(it.sequence), it.instance_id, it.product_id,
            (pos.x, pos.y, pos.z), quat,
            _grip_yaw_on_object(yaw_from_quat(quat), _pick_axis(bool(it.tipped), it.grip_axis_on_object,
                                                                 getattr(it, "tip_axis", ""))),
            it.grip_axis_on_object, center, box_to_shelf(box_pose, center),
            _grip_yaw_in_box(box_yaw, it.grip_axis_in_box), it.grip_axis_in_box, (s.x, s.y, s.z),
            float(it.gripper_open_width_mm), float(it.gripper_grip_width_mm), float(it.weight_g), bool(it.tipped),
            str(getattr(it, "place_method", "") or ""), **_tool_from_msg(it), **_grip_from_msg(it),
            release_width_mm=float(getattr(it, "gripper_release_width_mm", 0.0) or 0.0)))
    return out


def _grip_from_msg(it) -> dict:
    if not bool(getattr(it, "use_grip_point", False)):
        return {}
    c, g, q = it.com_offset_mm, it.grip_point_pick_m, it.grip_point_place_mm
    return dict(com_offset_mm=(c.x, c.y, c.z), grip_pick_xyz_m=(g.x, g.y, g.z), grip_place_box_mm=(q.x, q.y, q.z))


def _tool_from_msg(it) -> dict:
    if str(getattr(it, "place_method", "") or "") != "tool_push":
        return {}
    r = it.release_center_mm
    return dict(release_center_box_mm=(r.x, r.y, r.z), push_axis_in_box=str(it.push_axis_in_box),
                push_dir=int(it.push_dir), push_distance_mm=float(it.push_distance_mm))


# =========================================================================================== 검사
def _overlap_xy(a: PickPlaceTask, b_corner, b_size) -> float:
    ax, ay, _ = a.min_corner_mm
    dx = min(ax + a.placed_size_mm[0], b_corner[0] + b_size[0]) - max(ax, b_corner[0])
    dy = min(ay + a.placed_size_mm[1], b_corner[1] + b_size[1]) - max(ay, b_corner[1])
    return max(dx, 0.0) * max(dy, 0.0)


def check_tasks(tasks: list[PickPlaceTask], box_inner_mm: tuple[float, float, float],
                grip: GripperSpec = GripperSpec(), fixed: list[tuple[tuple, tuple]] | None = None,
                tol_mm: float = 1.0, enforce_negative_y: bool = False) -> list[str]:
    """/pack goal 약속 검사. 계획은 보내기 전에, 제어는 받았을 때 같은 함수로 본다. 빈 목록 = 문제 없음.

    fixed: 이미 상자에 있는 물건 [(최소 모서리, 크기)] — 재계획 goal 의 지지 검사용 (모르면 None → 지지 검사 생략)."""
    errs: list[str] = []
    ids = [t.instance_id for t in tasks]
    if len(set(ids)) != len(ids):
        errs.append(f"instance_id 중복: {ids}")
    seqs = [t.sequence for t in tasks]
    if seqs != sorted(seqs) or len(set(seqs)) != len(seqs):
        errs.append(f"sequence 가 증가하지 않음: {seqs}")
    placed = [] if fixed is None else list(fixed)
    for t in tasks:
        tag = f"#{t.sequence} {t.instance_id}"
        if t.place_method == "box_transfer":
            # 상자 운반: 벽을 쥠 (쥐는 폭 = 벽 두께), 상자 가운데를 테이프 자리 가운데에 (box_transfer.py)
            if t.grip_axis_in_box not in ("x", "y") or not grip.min_grip_mm - tol_mm <= t.grip_width_mm <= \
                    t.open_width_mm + tol_mm or t.open_width_mm > grip.max_open_mm + tol_mm:
                errs.append(f"{tag}: 상자 운반 그리퍼 값 이상 (쥐기 {t.grip_width_mm:.0f} / 벌림 {t.open_width_mm:.0f})")
            if t.grip_pick_xyz_m is None or t.grip_place_box_mm is None:
                errs.append(f"{tag}: 상자 운반에 잡을 위치(grip point) 없음")
            continue
        allowed = ("length", "width", "height") if (t.tipped or t.place_method == "push_down") else ("length", "width")
        if t.grip_axis_on_object not in allowed:
            errs.append(f"{tag}: grip_axis_on_object={t.grip_axis_on_object!r}")
        if t.grip_axis_in_box not in ("x", "y"):
            errs.append(f"{tag}: grip_axis_in_box={t.grip_axis_in_box!r}")
        if not grip.min_grip_mm - tol_mm <= t.grip_width_mm <= t.open_width_mm + tol_mm:
            errs.append(f"{tag}: 쥐는 폭 {t.grip_width_mm:.0f} / 벌림 {t.open_width_mm:.0f}mm 순서 · 최소폭 위반")
        if t.open_width_mm > grip.max_open_mm + tol_mm:
            errs.append(f"{tag}: 벌림 {t.open_width_mm:.0f}mm > RG2 최대 {grip.max_open_mm:.0f}")
        if t.release_width_mm and not t.grip_width_mm - tol_mm <= t.release_width_mm <= grip.max_open_mm + tol_mm:
            errs.append(f"{tag}: 놓을 때 벌림 {t.release_width_mm:.0f}mm 가 쥐는 폭 {t.grip_width_mm:.0f} ~ "
                        f"최대 {grip.max_open_mm:.0f} 밖")
        # 쥐는 방향 폭 = 놓였을 때 그 축 크기 (밀어 놓기는 가장 얇은 변 = 놓인 높이)
        axis_len = t.placed_size_mm[2] if t.place_method == "push_down" else \
            t.placed_size_mm[0 if t.grip_axis_in_box == "x" else 1]
        if t.grip_axis_in_box in ("x", "y") and abs(axis_len - t.grip_width_mm) > tol_mm:
            errs.append(f"{tag}: 상자 {t.grip_axis_in_box}축 크기 {axis_len:.0f} ≠ 쥐는 폭 {t.grip_width_mm:.0f}")
        lo = t.min_corner_mm
        for k, name in enumerate("xyz"):
            hi = lo[k] + t.placed_size_mm[k]
            if lo[k] < -tol_mm or hi > box_inner_mm[k] + tol_mm:
                errs.append(f"{tag}: 상자 {name} 범위 밖 ({lo[k]:.0f}~{hi:.0f} / {box_inner_mm[k]:.0f}mm)")
        if enforce_negative_y and t.pick_xyz_m[1] > 1e-6:
            errs.append(f"{tag}: 집는 위치 y={t.pick_xyz_m[1]:.3f}m (선반 Y− 규칙 위반)")
        if t.place_method == "tool_push":
            if t.push_axis_in_box not in ("x", "y") or t.push_dir not in (1, -1) or t.push_distance_mm <= 0 \
                    or t.release_center_box_mm is None:
                errs.append(f"{tag}: 도구 밀기 값 이상 (축 {t.push_axis_in_box!r}, 방향 {t.push_dir}, "
                            f"거리 {t.push_distance_mm:.0f}mm)")
            else:
                k = "xy".index(t.push_axis_in_box)
                moved = t.release_center_box_mm[k] + t.push_dir * t.push_distance_mm
                if abs(moved - t.place_center_box_mm[k]) > tol_mm:
                    errs.append(f"{tag}: 내려놓을 자리 + 미는 거리 ≠ 최종 자리 ({moved:.0f} / {t.place_center_box_mm[k]:.0f}mm)")
                half = t.placed_size_mm[k] / 2.0
                r = t.release_center_box_mm[k]
                if r - half < -tol_mm or r + half > box_inner_mm[k] + tol_mm:
                    errs.append(f"{tag}: 내려놓을 자리가 상자 밖")
        # 지지: 바닥이 아니면 앞서 놓인 물건 윗면에 걸쳐 있어야 한다 (순서상 아래 물건이 먼저)
        if fixed is not None and t.floor_mm > tol_mm:
            under = [(c, s) for c, s in placed if abs(c[2] + s[2] - t.floor_mm) <= tol_mm]
            if not any(_overlap_xy(t, c, s) > 0 for c, s in under):
                errs.append(f"{tag}: 높이 {t.floor_mm:.0f}mm 에 놓는데 아래를 받치는 물건이 아직 없음 (순서 오류)")
        placed.append((t.min_corner_mm, t.placed_size_mm))
    return errs


# =========================================================================================== 결과
def make_result(task_ids: list[str], completed_ids: list[str], failed_item_id: str = "", failed_stage: str = "",
                reason_code: str = "", holding_item: bool = False,
                placed_actual: dict[str, tuple[float, float, float]] | None = None, message: str = "") -> dict:
    """제어 쪽: /pack result 필드를 약속대로 만든다 (dict → Pack.Result 에 그대로 옮기면 됨).

    성공: make_result(ids, ids)
    실패: make_result(ids, ids[:k], ids[k], "pre_place", "IK_FAILED")"""
    placed_actual = placed_actual or {}
    if list(completed_ids) != list(task_ids[:len(completed_ids)]):
        raise ValueError(f"completed_ids {completed_ids} 는 goal 순서 앞부분이어야 함 ({task_ids})")
    success = len(completed_ids) == len(task_ids) and not failed_item_id
    if not success:
        if failed_item_id != (task_ids[len(completed_ids)] if len(completed_ids) < len(task_ids) else ""):
            raise ValueError(f"failed_item_id 는 성공한 다음 물건이어야 함: {failed_item_id}")
        if reason_code not in REASONS:
            raise ValueError(f"reason_code {reason_code!r} 는 {REASONS} 중 하나")
        if failed_stage and failed_stage not in STAGES:
            raise ValueError(f"failed_stage {failed_stage!r} 는 {STAGES} 중 하나")
        if reason_code == "PLACE_OFFSET" and failed_item_id not in placed_actual:
            raise ValueError("PLACE_OFFSET 이면 failed_item_id 의 실제 위치(placed_actual)가 있어야 함")
    return {
        "success": success,
        "message": message or ("전부 적재" if success else f"{failed_item_id} {failed_stage} {reason_code}"),
        "completed_count": len(completed_ids),
        "completed_instance_ids": list(completed_ids),
        "failed_item_id": "" if success else failed_item_id,
        "failed_stage": "" if success else failed_stage,
        "reason_code": "" if success else reason_code,
        "holding_item": bool(holding_item) and not success,
        "failed_instance_ids": [] if success else [failed_item_id],
        "placed_actual_ids": list(placed_actual),
        "placed_actual_min_corner_mm": [tuple(v) for v in placed_actual.values()],
    }


@dataclass
class Outcome:
    """계획 쪽: /pack result 를 읽고 다음에 할 일."""
    action: str                      # DONE | REPLAN (남은 물건만) | REPLAN_FULL (처음부터) | STOP
    completed_count: int
    failed_item_id: str = ""
    reason_code: str = ""
    placed_actual: dict[str, tuple[float, float, float]] = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)


def interpret_result(result, sent_ids: list[str], already_in_box: int = 0) -> Outcome:
    """result: Pack.Result 메시지 또는 같은 속성을 가진 객체(make_result dict 도 됨). sent_ids: 보낸 goal 의 순서.
    already_in_box: 이 goal 전에 이미 상자에 있던 물건 수 (재계획 goal 이면 fixed 개수)."""
    get = (lambda k, d=None: result.get(k, d)) if isinstance(result, dict) else (lambda k, d=None: getattr(result, k, d))
    w: list[str] = []
    ids = list(get("completed_instance_ids", []) or [])
    cc = int(get("completed_count", 0) or 0)
    if ids:
        if ids == sent_ids[:len(ids)]:
            cc = len(ids)
        else:
            w.append(f"completed_instance_ids {ids} 가 goal 순서 {sent_ids} 앞부분과 다름 → completed_count {cc} 사용")
    cc = max(0, min(cc, len(sent_ids)))
    if get("success", False):
        if cc != len(sent_ids):
            w.append(f"success 인데 완료 {cc}/{len(sent_ids)}")
        return Outcome("DONE", len(sent_ids), warnings=w)

    fid = get("failed_item_id", "") or ""
    reason = get("reason_code", "") or ""
    if reason not in REASONS:
        w.append(f"모르는 reason_code {reason!r} → GRASP_FAILED 로 처리")
        reason = "GRASP_FAILED"
    expected = sent_ids[cc] if cc < len(sent_ids) else ""
    if fid != expected:
        w.append(f"failed_item_id {fid!r} 가 성공 다음 물건 {expected!r} 와 다름 → {expected!r} 로 봄")
        fid = expected
    if get("holding_item", False):
        w.append(f"제어가 {fid} 를 쥔 채로 보고 → 내려놓은 뒤 재인식")
    actual = {i: (p.x, p.y, p.z) if hasattr(p, "x") else tuple(p)
              for i, p in zip(get("placed_actual_ids", []) or [], get("placed_actual_min_corner_mm", []) or [])}
    if reason == "PLACE_OFFSET" and fid not in actual:
        return Outcome("STOP", cc, fid, reason, actual, w + [f"{fid} 가 상자 안에서 틀어졌는데 실제 위치가 없음"])
    if reason in BLOCK_SPOT_REASONS and (get("failed_stage", "") or "") in PICK_STAGES:
        # 2026-11-30: 집을 자리에 로봇이 안 닿음 → 놓을 자리를 막고 재계획해도 소용없음. 물건을 옮겨 달라고 알리고 멈춤
        return Outcome("STOP", cc, fid, reason, actual,
                       w + [f"{fid} 를 집을 자리에 로봇이 닿지 않음 ({reason}) → 물건을 로봇 쪽으로 옮긴 뒤 다시 주문해 주세요"])
    in_box = already_in_box + cc + (1 if reason == "PLACE_OFFSET" else 0)
    if in_box == 0 and reason not in BLOCK_SPOT_REASONS:
        return Outcome("REPLAN_FULL", cc, fid, reason, actual, w)      # 상자가 비어 있으면 상자 선택부터 다시
    return Outcome("REPLAN", cc, fid, reason, actual, w)

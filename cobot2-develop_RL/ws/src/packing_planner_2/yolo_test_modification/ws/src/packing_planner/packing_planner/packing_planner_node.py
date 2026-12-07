"""planner 노드 — ④ 동작 계획 계층 (docs/Phase별 흐름도).

통신 (이름은 흐름도 '노드 사이 통신 방식' 표의 [제안] 그대로)
  Subscribe : /order                 std_msgs/String       ① 음성·LLM 주문 JSON
  Client    : /perception/objects    PerceptionObjects     ② 인지 (요청 → 개별 상품 인식 결과)
              /ontology/dict         OntologyDict          ③ 물성 딕셔너리 JSON (인식 결과 키 → 크기 · 온도, 결정 2026-11-27). 없으면 ↓
              /ontology/query        OntologyQuery         ③ MongoDB Product 크기 + 온톨로지 물품 속성. 없으면 config 시드
              /db/box                DbBox                 ③ MongoDB Box (상자 1 · 2 · 2-1호. box.auto_select 면 다 들어가는 가장 작은 상자 자동)
              /db/save_run           SaveRun               ③ 회차 기록 (Packing Result)
              /db/save_instances     SaveInstances         ③ 개별 상품 측정 크기 + 쿼터니언 저장 [제안, 16:44 결정]
  Publish   : /plan/preview          PackingPlan           ⑥ UI 미리 보기 (Phase 2~), 로그
              /plan/markers          MarkerArray           RViz 확인용
  Server    : /plan/confirm          PlanConfirm           ⑥ UI 확인·취소 (Phase 2~)
  Action    : /pack                  Pack                  ⑤ 제어 (goal: 계획 + 상자)

처리 순서
  /order 수신(16:44 형식: order_id·order_status·items[name,count]·mode·box)
  → /perception/objects → /db/save_instances(측정값) → /ontology/query(인식된 상품) → 이름→product_id
  → /db/box → create_plan(D1~D5, 기본 EMS: 큰 것부터 + 빈 공간 채우기)
  → /plan/preview → (Phase 1: 바로, Phase 2~: /plan/confirm 후) /pack goal
  → result 성공: /db/save_run / 실패: 재인식·재계획 (retry_max 회까지) → 그래도 실패면 중단
"""
from __future__ import annotations

import json
from dataclasses import replace
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Point, Pose as PoseMsg, PoseStamped, Vector3
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from packing_interfaces.action import Pack
from packing_interfaces.msg import PackingItem, PackingPlan
from packing_interfaces.srv import DbBox, OntologyDict, OntologyQuery, PerceptionCheck, PerceptionObjects, PlanConfirm, \
    SaveInstances, SaveRun

from .bin_packing import Box, GripperSpec, PackingConfig
from .box_selector import RuleConfig
from .db_schema import BoxSpec
from .grasp import MotionConfig, SceneObj, TippingConfig
from .load_verify import (depth_clear, FAKE_PERCEPTION_NODES, LOADED, NOT_LOADED, RELOAD_SPEECH, UNKNOWN, View, combine, empty_table,
                          judge, loaded_speech, lying_products, rejected_count, resolve_lying, spoken_name, unique_ids)
from .mongo_source import find_mongo_uri, load_catalog
from .recog_retry import retry_text, retryable
from .ontology import PlanningError, ProductInfo, load_product_seed, products_from_dict, seed_paths
from .order_json import (BOX_ALIAS_DEFAULT, VOICE_STOP, parse_order, parse_ui_box_select,
                         parse_voice_command, resolve_order)
from .motion_tasks import check_tasks, interpret_result, tasks_from_plan
from .perception_map import CLASS_TO_PRODUCT_DEFAULT, map_class, resolve_class
from .db_schema import check_references
from .order_json import order_document
from .planner import (BOX_LABELS, IcePackConfig, PlannerConfig, PlanResult, create_plan, plan_in_boxes, product_instances,
                      REPLAN_NO_SPACE, replan_remaining, to_packing_result)
from .box_frame import box_poses_from_specs, corners_from_message, fill_corners
from .transforms import BoxPose, box_to_shelf, quat_from_yaw, yaw_from_quat
from .workbench import BOARD_X_MM, BOARD_Y_MM

GONE_CODES = ("ORDER_MISMATCH", "PERCEPTION_FAILED")   # 다시 담을 물건이 작업대에서 안 보임 (2026-12-03)

# 물건 로컬 축 → 메시지 값. 로컬 x = 인지 쿼터니언의 x축 = 긴 변 (length)
LOCAL_AXIS_NAME = {0: "length", 1: "width", 2: "height"}

DEFAULTS = {
    "phase": 1,                            # 1~4 (docs/Phase별 흐름도)
    "plan_frame": "shelf",                 # [제안] 선반 기준 좌표계 frame_id
    "service_timeout_s": 3.0,
    "confirm_timeout_s": 300.0, "confirm.min_wait_s": 8.0,   # 상자 안내 뒤 이 시간 동안 [네] 를 받지 않음 (2026-12-01)            # 확인 팝업(네/아니오) 기다리는 시간
    "pack_timeout_s": 300.0,
    "ontology.seed_fallback": True,   # /ontology/query 가 없으면 config 시드(mongo_seed · ontology_seed)로 계산 (db_server 전까지)
    # 상품 · 상자 목록을 어디서 읽을지 (2026-11-27 DB 연결): mongo = MongoDB 직접(읽기 전용, 실패하면 시드)
    #   service = /ontology/query · /db/box (db_server) / seed = config 시드만
    "db.source": "mongo",
    "db.env_file": "~/cobot2/db/.env",   # MONGO_URI 환경 변수가 없을 때 읽는 파일 (커밋 금지, .gitignore)
    "db.name": "AI_Smart_Packing_Robot",
    "db.fill_missing_from_seed": False,    # 2026-11-29: DB 기준. DB 에 없는 상품은 쓰지 않음 (True 면 시드 값으로 채움)
    "retry_max": 3,                        # [미정] 재시도 횟수 N
    "min_confidence": 0.6,
    "dim_tolerance_mm": 10.0,
    "max_items": 5,
    "boxes.ids": ["B001", "B002", "B003"],
    "boxes.inner_mm": [211.0, 180.0, 90.0, 260.0, 170.0, 150.0, 340.0, 245.0, 100.0],  # 길이·너비·높이 (DB 실패 시)
    "planner.ppo_checkpoint": "", "planner.ppo_grid_mm": 5, "planner.ppo_offset": True,
    "planner.ppo_execute": False, "planner.ppo_time_budget_s": 15.0, "planner.ppo_fallback": True, "planner.ppo_learn_dir": "", "planner.ppo_greedy": False, "planner.ppo_objective": "floor_j4",
    "planner.mode": "exact", "planner.exact_max_items": 5, "planner.exact_time_budget_s": 2.0, "planner.overflow": "layer", "planner.fallback_search": True,
    "box_alias.keys": list(BOX_ALIAS_DEFAULT.keys()),      # 주문 JSON box 값 [확인 필요]
    "box_alias.values": list(BOX_ALIAS_DEFAULT.values()),  # → MongoDB Box.box_id
    "perception.class_keys": list(CLASS_TO_PRODUCT_DEFAULT.keys()),     # YOLO 클래스 이름
    "perception.class_values": list(CLASS_TO_PRODUCT_DEFAULT.values()), # → product_id
    "perception.fp_reject_mm": 40.0,                                    # 크기 차이로 오검출 제외 [제안]
    # 인식 결과를 어디서 받을지 (2026-11-28): service = /perception/objects (인지 노드 · 가짜 인지)
    #   mongo = MongoDB 의 가장 최근 PerceptionResult · ProductInstance (인지 시험 스크립트 observe_pick.py 가 저장)
    "perception.source": "service",
    "perception.max_age_s": 0.0,
    # /perception/objects 응답을 기다리는 시간 (2026-11-29 통합: 실제 인지는 관찰 자세 이동 + 여러 장 촬영이라 수십 초)
    "perception.timeout_s": 60.0,          # mongo: 이보다 오래된 인식 결과면 거절 (0 = 검사 안 함)
    # 물건이 인식 안 되면 알리고 다시 인식 (2026-11-30, recog_retry.py). auto = 가짜 인지 · mongo 면 끔 / on / off
    "perception.retry": "auto", "perception.retry_max": 3, "perception.retry_wait_s": 10.0,
    "ui_box.topic": "/ui/box_select",                       # UI 화면 상자 선택 (latched)
    "ui_box.priority": "order",   # "order": 주문 JSON box_id 우선 (음성 노드가 '말로 지정 > UI' 로 정해 넣음, 2026-11-27 통합)
    # 결정 2026-11-27 오후 (HT): 항상 다 들어가는 가장 작은 상자 자동 선택, 사용자 지정 안 씀 (UI · 음성 상자 지정 삭제됨).
    # false 면 위 규칙(고른 상자 하나에만, BOX_TOO_SMALL / BOX_NOT_SELECTED)으로 동작. TODO: 로봇이 상자 가져오기
    "box.auto_select": True,
    # 상자 안쪽 바닥 최소 꼭짓점 (2026-11-28 작업대 실측: 상자는 Y+ 쪽, z = 작업면 = 그리퍼 끝이 바닥에 닿는 TCP 높이)
    #   이전 (0.45, −0.30, 0.0) 은 z 0 이라 실제 로봇이면 상자 바닥 아래로 내려놓으려 했음 [확인 필요: 상자 놓는 자리 실측]
    # 상자별 놓는 자리 = DB Box.corners (2026-11-28). false 거나 꼭짓점이 없으면 아래 box_pose 하나를 모든 상자에 씀
    "box.use_db_corners": True,
    # 2026-11-28 흐름: 계획 뒤 시뮬레이터 · 확인 팝업(네/아니오) → 상자 운반 → 물건 하나씩 → 남으면 다음 상자
    "confirm.required": True,              # /plan/confirm (plan_confirm_popup 의 네/아니오) 를 기다린 뒤 시작
    "box_transfer.enabled": False,         # 상자는 사람이 놓음 (계획이 몇 호인지 알려 줌). true 면 CV 상자를 로봇이 테이프 자리로
    "box_transfer.required": False,        # CV 에 상자가 없을 때 true 면 중단, false 면 사람에게 놓아 달라고 알림
    "box_transfer.wall_mm": 5.0,           # 상자 벽 두께 (쥐는 폭) [확인 필요: 실측]
    "pack.per_item": True,                 # 물건을 하나씩 /pack 으로 보내고 결과를 받음 (false = 한 goal 에 전부)
    # 물건 하나를 넣을 때마다 작업대 다시 인식 → 남은 물건이 움직였거나 안 보이면 남은 물건만 재계획 (2026-11-29, recheck.py)
    #   pack.per_item 일 때만. perception.source=mongo 면 안 함 (새 장면 아님)
    #   마지막 물건 뒤(1개 주문 포함)에도 다시 인식 → 가려져 있던 주문 물건이 보이면 같은 상자에 이어서 (recheck.hidden_extra)
    "pack.recheck_each": True,
    "pack.recheck_tol_mm": 30.0,           # 계획 때 집으려던 자리에서 이만큼 넘게 움직이면 재계획 [제안]
    "pack.recheck_max": 5,                 # 한 상자에서 다시 확인 재계획 최대 횟수 (실패 재계획 retry_max 와 따로)
    # 물건마다 CV 로 '담겼는지' 판단 (2026-11-30, load_verify.py). auto = 가짜 인지 · mongo · 제어 dry_run 이면 끔 / on / off
    "pack.verify": "auto",
    "pack.verify_retry_max": 3,            # 같은 상품이 안 담겨 다시 적재하는 최대 횟수 (넘으면 멈추고 사람에게)
    "pack.skip_failed": False,             # 2026-12-02: 상자에 가기 전 실패(집기 · 옮기기)한 물건은 건너뛰고 다음 물건을 계속 (강화학습 모드에서 켬)
    "pack.verify_view_tries": 2,           # 판단할 수 없을 때 다시 보는 횟수
    "pack.verify_box_view": False,         # 상자 위에서 한 번 더 보기 (/perception/check placed). 인지에 상자 관찰 자세가 있어야 함
    "order.continue_leftover": True,       # 한 상자에 다 안 들어가면 남은 물건을 다음 상자로 이어서
    # 시작 시 작업대 배치 제약: 판 안 · 물건끼리 안 겹침 · 상자 놓는 자리 밖 (error = 어기면 계획 안 함 / warn / off)
    "table.check": "error", "table.keepout_margin_mm": 10.0,
    "box_pose.x": 0.28, "box_pose.y": 0.06, "box_pose.z": 0.0348, "box_pose.yaw_deg": 0.0,
    "gripper.max_open_mm": 110.0, "gripper.min_grip_mm": 5.0, "gripper.open_margin_mm": 20.0,
    "gripper.finger_clearance_mm": 0.0, "gripper.finger_width_mm": 30.0, "gripper.grasp_depth_mm": 20.0,
    "gripper.finger_need_mm": 10.0, "gripper.tool_gap_mm": 5.0, "gripper.approach_open_max": False,
    "packing.tolerance_mm": 0.0, "packing.height_margin_mm": 0.0, "packing.min_support_ratio": 0.7, "packing.fragile_threshold": 0.7,
    "packing.branch_limit": 6,
    "packing.w_floor": 1.0, "packing.w_motion_s": 0.001, "packing.motion_speed_mm_s": 60.0,
    "packing.handling_s": 6.0, "packing.push_down_s": 8.0, "packing.tool_push_s": 15.0, "packing.tip_s": 20.0,
    "motion.table_z_m": 0.0348,   # 작업대 홈 18개 평균 (2026-11-28 실측 34.0 ~ 36.1mm, workbench.py)
    "motion.transit_clearance_mm": 80.0, "motion.release_gap_mm": 2.0,
    "motion.finger_axis": "x",   # RG2 손가락이 닫히는 도구 축. 2026-11-28 실물 실험: "y" 면 긴 변 쪽으로 닫힘 → "x"
    "motion.robot_base_in_shelf_m": [0.0, 0.0, 0.0],
    "motion.reach_max_mm": 715.0, "motion.reach_min_mm": 200.0,
    "motion.enforce_negative_y": False,   # 2026-11-28 작업대 실측: 물건은 Y−, 상자는 Y+ 쪽 → Y− 만 쓰는 규칙 끔
    "tipping.enabled": True, "tipping.all_faces": False, "tipping.station": [0.40, -0.05, 0.0], "tipping.stopper_height_mm": 8.0,
    "tipping.push_height_ratio": 0.8, "tipping.push_margin_mm": 15.0,
    "icepack.enabled": True, "icepack.product_id": "icepack", "icepack.dims_mm": [150.0, 100.0, 20.0],
    "icepack.weight_g": 300.0, "icepack.count": 1, "icepack.pick_pose": [0.20, -0.60, 0.0, 0.0],
}


def _wait(future, timeout_s: float, what: str):
    deadline = time.monotonic() + timeout_s
    while not future.done():
        if time.monotonic() > deadline:
            raise PlanningError("TIMEOUT", f"{what} 타임아웃 ({timeout_s:.0f}s)")
        time.sleep(0.01)
    return future.result()


class PlannerNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("planner", **kwargs)
        self._cb = ReentrantCallbackGroup()
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self._frame = self._p("plan_frame")
        self._cfg = self._load_config()
        self._fallback_boxes = self._load_boxes()
        self._busy = threading.Lock()
        self._confirm_event = threading.Event()
        self._confirm_after = 0.0
        self._confirm_value = False
        self._pending_order = ""

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/order", self._on_order, 10, callback_group=self._cb)
        # 음성 정지·취소 (voice_order_node → /voice/command "stop"/"cancel"). 계획 파트 몫: 진행 중 주문 중단
        self._abort = threading.Event()
        self._goal_handle = None
        self.create_subscription(String, "/voice/command", self._on_voice_command, 10, callback_group=self._cb)
        # UI 상자 선택: latched(TRANSIENT_LOCAL) 이라 planner 가 늦게 떠도 마지막 선택을 받는다
        self._ui_box = ""
        self.create_subscription(String, self._p("ui_box.topic"), self._on_ui_box, latched, callback_group=self._cb)
        self._preview_pub = self.create_publisher(PackingPlan, "/plan/preview", latched)
        self._alert_pub = self.create_publisher(String, "/alert", 10)   # UI web_ui 가 받아 화면에 표시
        self._seed_products: dict[str, ProductInfo] | None = None
        self._catalog = None                         # MongoDB(또는 시드) 상품 · 상자 목록, 주문마다 다시 읽음
        self._marker_pub = self.create_publisher(MarkerArray, "/plan/markers", latched)
        self._perc_cli = self.create_client(PerceptionObjects, "/perception/objects", callback_group=self._cb)
        self._dict_cli = self.create_client(OntologyDict, "/ontology/dict", callback_group=self._cb)
        self._onto_cli = self.create_client(OntologyQuery, "/ontology/query", callback_group=self._cb)
        self._box_cli = self.create_client(DbBox, "/db/box", callback_group=self._cb)
        self._save_cli = self.create_client(SaveRun, "/db/save_run", callback_group=self._cb)
        self._inst_cli = self.create_client(SaveInstances, "/db/save_instances", callback_group=self._cb)
        self._box_alias = dict(zip(self._p("box_alias.keys"), self._p("box_alias.values")))
        self._class_map = dict(zip(self._p("perception.class_keys"), self._p("perception.class_values")))
        self._check_cli = self.create_client(PerceptionCheck, "/perception/check", callback_group=self._cb)
        self._param_clis: dict = {}
        self._placed_ids, self._view_no, self._verify, self._scene = set(), 0, None, ([], 0)
        self._known: dict = {}
        self._pack_cli = ActionClient(self, Pack, "/pack", callback_group=self._cb)
        self.create_service(PlanConfirm, "/plan/confirm", self._on_confirm, callback_group=self._cb)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        if self._cfg.mode == "ppo":              # 시작할 때 미리 읽는다 (주문 처리 스레드에서 torch 를 처음 읽지 않게, 2026-11-30)
            try:
                from .phase2_ppo import load_policy
                load_policy(self._cfg.ppo_checkpoint)
                self.get_logger().info(f"강화학습 모델 읽음: {self._cfg.ppo_checkpoint}")
            except Exception as e:
                self.get_logger().error(f"강화학습 모델을 못 읽음 → 기존 알고리즘으로 계획: {type(e).__name__}: {e}")
        self.get_logger().info(f"planner ready (phase={self._cfg.phase}, mode={self._cfg.mode}, frame={self._frame})")

    # ------------------------------------------------------------------ 음성 정지·취소
    def _on_voice_command(self, msg: String) -> None:
        """stop/cancel 모두: 진행 중 주문을 멈추고 /pack goal 을 취소한다.
        stop 의 로봇 안전 정지(DSR 정지)는 제어 파트 몫이라 여기서는 goal 취소까지만 한다 [제안]."""
        cmd = parse_voice_command(msg.data)
        if not cmd:
            self.get_logger().warn(f"/voice/command 알 수 없는 값: {msg.data!r}")
            return
        self._abort.set()
        self._confirm_value = False
        self._confirm_event.set()                     # Phase 2+ 확인 대기 중이면 바로 풀어서 취소
        handle = self._goal_handle
        if handle is not None:
            handle.cancel_goal_async()
        self.get_logger().warn(f"음성 {'정지' if cmd == VOICE_STOP else '취소'} 명령 → 진행 중 주문 중단"
                               f"{' (/pack goal 취소 요청)' if handle is not None else ''}")

    def _check_abort(self, order_id: str) -> None:
        if self._abort.is_set():
            raise PlanningError("ORDER_CANCELLED", f"[{order_id}] 음성 정지·취소로 중단")

    # ------------------------------------------------------------------ UI 상자 선택
    def _on_ui_box(self, msg: String) -> None:
        box_id, warn = parse_ui_box_select(msg.data, self._box_alias)
        self._ui_box = box_id
        if warn:
            self.get_logger().warn(warn)
        self.get_logger().info(f"UI 상자 선택: {box_id or '자동'}")

    def _preferred_box(self, order_hint: str, warnings: list) -> str:
        """고른 상자 (box_id). 계획은 이 상자 하나에만 배치하고 바꾸지 않는다 (결정사항 2026-11-27).
        주문 JSON 에 상자가 없을 때만 planner 가 직접 받은 UI 선택을 쓴다."""
        order_box = self._box_alias.get(order_hint, order_hint) if order_hint else ""
        if self._p("box.auto_select"):
            if order_box or self._ui_box:
                warnings.append(f"상자 자동 선택: 지정 상자(UI {self._ui_box or '-'} / 음성 {order_box or '-'})는 쓰지 않음")
            return ""
        ui_first = self._p("ui_box.priority") == "ui"
        first, second = (self._ui_box, order_box) if ui_first else (order_box, self._ui_box)
        if first and second and first != second:
            warnings.append(f"상자 선택 충돌: UI {self._ui_box} / 음성 {order_box} → {first} 우선")
        return first or second

    # ------------------------------------------------------------------ 설정
    def _p(self, name: str):
        return self.get_parameter(name).value

    def _load_boxes(self) -> list[Box]:
        ids, dims = list(self._p("boxes.ids")), list(self._p("boxes.inner_mm"))
        return [Box(i, tuple(dims[3 * k:3 * k + 3])) for k, i in enumerate(ids)]

    def _load_config(self) -> PlannerConfig:
        p = self._p
        return PlannerConfig(
            gripper=GripperSpec(p("gripper.max_open_mm"), p("gripper.min_grip_mm"), p("gripper.open_margin_mm"),
                                p("gripper.finger_clearance_mm"), p("gripper.finger_width_mm"),
                                p("gripper.grasp_depth_mm"), p("gripper.finger_need_mm"), p("gripper.tool_gap_mm"),
                                p("gripper.approach_open_max")),
            packing=PackingConfig(tolerance_mm=p("packing.tolerance_mm"), height_margin_mm=p("packing.height_margin_mm"),
                                  min_support_ratio=p("packing.min_support_ratio"),
                                  fragile_threshold=p("packing.fragile_threshold"),
                                  branch_limit=p("packing.branch_limit"),
                                  w_floor=p("packing.w_floor"), w_motion_s=p("packing.w_motion_s"),
                                  motion_speed_mm_s=p("packing.motion_speed_mm_s"), handling_s=p("packing.handling_s"),
                                  push_down_s=p("packing.push_down_s"), tool_push_s=p("packing.tool_push_s"),
                                  tip_s=p("packing.tip_s"), finger_need_mm=p("gripper.finger_need_mm")),
            motion=MotionConfig(table_z_m=p("motion.table_z_m"),
                                transit_clearance_mm=p("motion.transit_clearance_mm"),
                                release_gap_mm=p("motion.release_gap_mm"), finger_axis=p("motion.finger_axis"),
                                robot_base_in_shelf_m=tuple(p("motion.robot_base_in_shelf_m")),
                                reach_max_mm=p("motion.reach_max_mm"), reach_min_mm=p("motion.reach_min_mm"),
                                enforce_negative_y=p("motion.enforce_negative_y")),
            icepack=IcePackConfig(enabled=p("icepack.enabled"), product_id=p("icepack.product_id"),
                                  dims_mm=tuple(p("icepack.dims_mm")), weight_g=p("icepack.weight_g"),
                                  count=p("icepack.count"), pick_pose=tuple(p("icepack.pick_pose"))),
            box_pose=BoxPose(p("box_pose.x"), p("box_pose.y"), p("box_pose.z"), math.radians(p("box_pose.yaw_deg"))),
            table_check=p("table.check"), keepout_margin_mm=p("table.keepout_margin_mm"),
            board_mm=(BOARD_X_MM, BOARD_Y_MM),
            tipping=TippingConfig(enabled=p("tipping.enabled"), all_faces=p("tipping.all_faces"), station=tuple(p("tipping.station")),
                                  stopper_height_mm=p("tipping.stopper_height_mm"),
                                  push_height_ratio=p("tipping.push_height_ratio"),
                                  push_margin_mm=p("tipping.push_margin_mm")),
            fp_reject_mm=p("perception.fp_reject_mm"),
            min_confidence=p("min_confidence"), dim_tolerance_mm=p("dim_tolerance_mm"), max_items=p("max_items"),
            ppo_checkpoint=p("planner.ppo_checkpoint"), ppo_grid_mm=p("planner.ppo_grid_mm"),
            ppo_offset=p("planner.ppo_offset"), ppo_time_budget_s=p("planner.ppo_time_budget_s"),
            ppo_fallback=p("planner.ppo_fallback"), ppo_learn_dir=p("planner.ppo_learn_dir"), ppo_greedy=p("planner.ppo_greedy"),
            ppo_objective=p("planner.ppo_objective"),
            phase=p("phase"), mode=p("planner.mode"), exact_max_items=p("planner.exact_max_items"),
            exact_time_budget_s=p("planner.exact_time_budget_s"), rule=RuleConfig(overflow=p("planner.overflow")),
            fallback_search=p("planner.fallback_search"),
        )

    # ------------------------------------------------------------------ /order
    def _on_order(self, msg: String) -> None:
        if not self._busy.acquire(blocking=False):
            self.get_logger().warn("이전 주문 처리 중 — 새 주문 무시")
            try:
                new_id = json.loads(msg.data).get("order_id", "")
            except (json.JSONDecodeError, AttributeError):
                new_id = ""
            # 2026-11-29 개선 1: 조용히 버리지 않고 알림 (UI · 안내 방송이 "작업이 끝나면 다시")
            self._alert(new_id, "지금 다른 주문을 처리 중이라 새 주문을 받지 못했습니다. 작업이 끝나면 다시 말씀해 주세요.",
                        "ORDER_BUSY")
            return
        threading.Thread(target=self._run_order, args=(msg.data,), daemon=True).start()

    def _run_order(self, order_json: str) -> None:
        """주문 1건 (2026-11-28 흐름): 물건이 남지 않을 때까지 상자 단위로 반복.
          한 상자: 인식 → 계획(상자 · 자리 · 순서) → 시뮬레이터(RViz) · 확인 팝업 → 상자 운반(테이프 자리)
                  → 물건을 하나씩 /pack 으로 보내고 결과 받기 (실패면 남은 물건 재계획) → 남은 물건 있으면 다음 상자"""
        order_id = ""
        self._boxes_done = []                     # 이 주문에서 다 채운 상자 (주문 완료 알림용, 2026-11-29)
        self._round_ok = False
        self._placed_ids, self._view_no, self._verify = set(), 0, None   # 적재 확인 (2026-11-30, load_verify.py)
        self._left_behind = {}                    # order.continue_leftover=false 로 못 담고 끝난 물건
        try:
            self._abort.clear()                       # 새 주문마다 이전 정지·취소 상태를 지운다
            parsed = parse_order(order_json)
            order_id = parsed.order_id
            rnd = 1
            while parsed is not None:
                self._round_ok = False
                parsed = self._run_round(parsed, rnd)
                rnd += 1
                if parsed is not None:
                    order_id = parsed.order_id
            if self._round_ok:
                # 2026-11-29 개선 1: 주문이 끝났음을 알림 → 안내 방송 · 웹 UI · 음성 노드가 다음 주문을 받을 준비
                n = len(self._boxes_done)
                left = " 담지 못한 물건은 화면을 확인해 주세요." if self._left_behind else ""
                self._alert(order_id, f"주문 작업을 모두 마쳤습니다 (상자 {n}개).{left} 다음 주문을 말씀해 주세요.",
                            "ORDER_DONE")
        except PlanningError as e:
            if e.code == "ORDER_CANCELLED":
                self.get_logger().warn(e.message)
                # 2026-11-29: 주문이 끝났음을 다른 노드가 알 수 있게 (음성 노드 작업 중 상태 풀기). 안내 방송은 말하지 않음
                self._alert(order_id, "정지 · 취소로 주문을 중단했습니다.", "ORDER_CANCELLED")
            else:
                self._alert(order_id, e.message, e.code)
        except Exception as e:
            self._alert(order_id, f"계획 노드 오류: {e!r}", "PLANNER_EXCEPTION")
        finally:
            self._busy.release()

    def _run_round(self, parsed, rnd: int):
        """상자 하나 채우기. 반환: 다음 상자에 넣을 남은 주문 (없으면 None)."""
        order_id, mode = parsed.order_id, parsed.mode
        self._lock_box = ""                         # 이 상자 채우기에서 처음 고른 상자 (다시 계획해도 이 상자로, 2026-12-03)
        res, plan_msg = self._plan_once(parsed)
        replans = rechecks = 0
        asked_box = None                            # 확인 팝업으로 물어본 상자 (다시 계획해 상자가 바뀌면 멈춘다)
        reloads: dict[str, int] = {}                # product_id → CV 에서 안 담겨 다시 적재한 횟수
        while True:
            self._check_abort(order_id)
            if not res.success:
                # 상자 문제는 사용자가 할 일을 그대로 보여 준다 ("더 큰 상자로 바꾸세요" / "상자를 골라 주세요")
                text = res.message if res.error_code in self.ALERT_KIND else f"계획 실패: {res.message}"
                self._alert(order_id, text, res.error_code)
                return None
            if self._cfg.mode == "ppo" and not self._p("planner.ppo_execute"):
                self._alert(order_id, f"{'강화학습' if res.method == 'ppo' else '기존 알고리즘(강화학습 실패)'} 배치 미리보기가 "
                                      f"끝났습니다. 로봇은 물건을 집지 않습니다.", "PPO_PREVIEW")
                return None
            if asked_box not in (None, res.box.box_id):
                # 처음부터 다시 계획했더니 상자가 바뀜: 확인 팝업은 주문마다 한 번이라 다시 물을 수 없다 → 멈추고 사람에게
                self._alert(order_id, f"다시 계획하니 상자가 {asked_box} 에서 {res.box.box_id} 로 바뀌어 중단. "
                                      f"상자를 바꿔 놓고 다시 시작해 주세요.", "BOX_CHANGED")
                return None
            if asked_box is None:                   # 처음 한 번만 (재계획 · 다시 적재 뒤에는 묻지 않음)
                asked_box = res.box.box_id
                self._lock_box = asked_box          # 2026-12-03: 처음부터 다시 계획할 때도 이 상자만 (상자 바뀜으로 끝나던 18번)
                if not self._p("box_transfer.enabled") and self._p("box.auto_select"):
                    # 계획이 고른 상자 번호를 먼저 알림 → 사람이 빨간 테이프 자리에 놓고 확인 팝업에서 "네"
                    label = (self._catalog.box_labels.get(res.box.box_id) if self._catalog else None) \
                        or BOX_LABELS.get(res.box.box_id, res.box.box_id)
                    self._alert(order_id, f"{label} 상자를 사용합니다. 빨간 테이프 자리에 놓아 주세요.", "BOX_SELECTED")
                if res.leftover:
                    # 한 상자 적재 (2026-11-27): 가장 큰 상자에도 다 안 들어가 일부만 넣는다
                    self._alert(order_id, self._leftover_text(res.leftover, "이번 상자에 다 안 들어가 남는 물건"),
                                "ITEMS_LEFT")
                # 시뮬레이터(RViz /plan/markers)로 상자 · 자리 · 물건을 보여 주고 확인 팝업 (plan_confirm_popup)
                if (self._cfg.mode == "ppo" or self._cfg.phase >= 2 or self._p("confirm.required")) and not self._wait_confirm(order_id):
                    self._alert(order_id, "작업 취소 (확인 팝업에서 아니오 또는 시간 초과)", "USER_CANCELLED")
                    return None
                self._check_abort(order_id)
                if not self._box_step(order_id, res):
                    return None
            self._check_abort(order_id)
            # 보내기 전 약속 검사 (제어도 같은 check_tasks 로 받는다: motion_tasks.py)
            tasks = tasks_from_plan(res, self._cfg.pose_for(res.box))
            errs = check_tasks(tasks, res.box.inner_mm, self._cfg.gripper,
                               [(it.placement.pos_mm, it.placement.size_mm) for it in res.fixed_items],
                               enforce_negative_y=self._cfg.motion.enforce_negative_y)
            if errs:
                self._alert(order_id, f"보낼 계획이 /pack 약속에 맞지 않아 중단: {'; '.join(errs[:3])}", "INVALID_GOAL")
                return None
            if self._p("pack.per_item"):
                result, out = self._send_items(res, order_id, mode, replans)
            else:
                result = self._send_pack(plan_msg)
                out = interpret_result(result, [t.instance_id for t in tasks], len(res.fixed_items))
            self._check_abort(order_id)
            for w in out.warnings:
                self.get_logger().warn(f"[{order_id}] /pack result: {w}")
            if out.action == "DONE":
                self._save_run(order_id, res)
                self.get_logger().info(f"[{order_id}] 상자 {res.box.box_id} 적재 완료 (재계획 {replans}회)")
                self._boxes_done.append(res.box.box_id)
                self._round_ok = True
                if res.leftover:
                    return self._next_round(parsed, res, rnd)
                return None
            if out.action == "VERIFY_FAILED":
                self._alert(order_id, f"적재 확인을 할 수 없어 중단: {out.warnings[-1] if out.warnings else ''}. "
                                      f"상자와 작업대를 확인해 주세요.", "VERIFY_FAILED")
                return None
            if out.action == "RELOAD":
                # CV 로 보니 안 담김 (2026-11-30): 인식 → 적재 알고리즘 → /pack 을 처음부터 다시. 이미 담긴 물건은 고정
                k = out.completed_count
                pid = res.items[k].product_id
                reloads[pid] = reloads.get(pid, 0) + 1
                skip_ok = bool(self._p("pack.skip_failed"))
                lying = pid in lying_products(getattr(self, "_perc_msg", ""))
                if skip_ok and (lying or (reloads[pid] > self._p("pack.verify_retry_max"))):
                    # 2026-12-02: 잡은 줄 알았는데 안 담긴 물건(놓침)도 건너뛰고 남은 물건을 계속 담는다 (강화학습 모드)
                    # 2026-12-03: 작업대에 누워 있으면(아직 못 집음) 다시 집지 않고 바로 건너뜀. 마지막 물건이면 담은 것까지로 끝
                    res = self._skip_item(order_id, parsed, res, k, pid, "작업대에 누워 있어" if lying else "담기지 않아", mode)
                    if res is None:
                        return None
                    if res.success:
                        plan_msg = self._to_plan_msg(res, order_id, mode, replans + rechecks + sum(reloads.values()))
                        self._preview_pub.publish(plan_msg)
                        self._marker_pub.publish(self._to_markers(res))
                    self.get_logger().info(f"[{order_id}] 건너뛰고 남은 물건 재계획: {res.message}")
                    continue
                if reloads[pid] > self._p("pack.verify_retry_max"):
                    if self._p("pack.verify_retry_max") == 0:        # 실제 로봇 강화학습: 다음 에포크에서 다시
                        self._alert(order_id, f"{self._spoken(pid)} 적재에 실패했습니다.", "VERIFY_RETRY_EXCEEDED")
                        return None
                    self._alert(order_id, f"{self._spoken(pid)} 적재를 {self._p('pack.verify_retry_max')}번 다시 했지만 "
                                          f"담기지 않아 중단. 물건을 확인해 주세요.", "VERIFY_RETRY_EXCEEDED")
                    return None
                self._alert(order_id, RELOAD_SPEECH, "ITEM_RELOAD", pid)
                prev, new, new_msg = res, None, None

                def reload_plan():
                    objs, prods = self._perceive(order_id)
                    objs, _boxes = self._split_boxes(objs)
                    return (replan_remaining(prev, k, "", "", self._outside(objs, prev), prods, self._cfg, mode),)
                try:
                    if not res.fixed_items and k == 0:
                        new, new_msg = self._plan_once(parsed)      # 상자가 비어 있음 → 상자 선택부터
                    else:
                        new = self._with_retry(order_id, reload_plan)[0]
                except PlanningError as e:
                    if not skip_ok:
                        raise
                    self.get_logger().warn(f"[{order_id}] 다시 적재 인식 실패: {e.code} {e.message}")
                if skip_ok and (new is None or (not new.success and new.error_code in GONE_CODES)):
                    # 2026-12-03: 다시 담을 물건이 작업대에서 안 보임(누움 · 떨어짐 · 화면 밖) → 주문을 끝내지 않고 건너뜀
                    res = self._skip_item(order_id, parsed, res, k, pid, "작업대에서 보이지 않아", mode)
                    if res is None:
                        return None
                    if res.success:
                        plan_msg = self._to_plan_msg(res, order_id, mode, replans + rechecks + sum(reloads.values()))
                        self._preview_pub.publish(plan_msg)
                        self._marker_pub.publish(self._to_markers(res))
                    continue
                res = new
                if new_msg is not None:
                    plan_msg = new_msg
                    continue
                res.warnings = parsed.warnings + res.warnings
                if res.success:
                    plan_msg = self._to_plan_msg(res, order_id, mode, replans + rechecks + sum(reloads.values()))
                    self._preview_pub.publish(plan_msg)
                    self._marker_pub.publish(self._to_markers(res))
                self.get_logger().info(f"[{order_id}] 다시 적재 {reloads[pid]}: {res.message}")
                continue
            if out.action in ("RECHECK", "RECHECK_MORE"):
                # 물건을 넣은 뒤 다시 본 작업대가 계획과 다름 → 그 장면으로 남은 물건만 재계획 (실패 재계획 횟수와 따로)
                rechecks += 1
                if rechecks > self._p("pack.recheck_max"):
                    self._alert(order_id, f"다시 확인 재계획이 {self._p('pack.recheck_max')}회를 넘어 중단 "
                                          f"(작업대 물건이 계속 움직임)", "RECHECK_EXCEEDED")
                    return None
                objects, products, extra = self._recheck
                if extra:
                    self._alert(order_id, f"가려져 있던 물건을 찾았습니다: {self._names_text(extra, products)}. "
                                          f"같은 상자에 이어서 담습니다.", "HIDDEN_FOUND")
                prev = res
                scene = [(objects, products)]           # 처음은 방금 본 장면, 물건이 안 보이면 다시 인식

                def recheck_plan():
                    if scene:
                        objs, prods = scene.pop()
                    else:
                        objs, prods = self._perceive(order_id)
                        objs = self._outside(self._split_boxes(objs)[0], prev)
                    return (replan_remaining(prev, out.completed_count, "", "", objs, prods, self._cfg, mode,
                                             extra_order=extra),)
                res = recheck_plan()[0] if extra else self._with_retry(order_id, recheck_plan)[0]
                res.warnings = parsed.warnings + res.warnings
                if not res.success and extra:
                    # 숨은 물건을 넣을 자리가 없음 → 넣은 것까지로 주문을 끝낸다 (완료 알림에 '담지 못한 물건')
                    if res.error_code == REPLAN_NO_SPACE:
                        self._alert(order_id, f"가려져 있던 물건을 이 상자에 넣을 자리가 없습니다: {res.message}",
                                    "HIDDEN_NO_SPACE")
                    else:                           # 자리가 아니라 다른 이유 (2026-11-30: 번호 겹침을 자리 문제로 알린 적 있음)
                        self._alert(order_id, f"남은 물건을 다시 계획하지 못했습니다: {res.message}", "HIDDEN_FAILED")
                    self._save_run(order_id, prev)
                    self._boxes_done.append(prev.box.box_id)
                    self._round_ok, self._left_behind = True, dict(extra)
                    return None
                if not res.success:
                    self._alert(order_id, f"넣는 도중 작업대가 바뀌어 재계획 실패: {res.message}", res.error_code)
                    return None
                plan_msg = self._to_plan_msg(res, order_id, mode, replans + rechecks)
                self._preview_pub.publish(plan_msg)
                self._marker_pub.publish(self._to_markers(res))
                self.get_logger().info(f"[{order_id}] 다시 확인 재계획 {rechecks}: {res.message}")
                continue
            replans += 1
            cc, fid, why = out.completed_count, out.failed_item_id, out.reason_code
            self.get_logger().warn(f"[{order_id}] 적재 실패: {cc}/{len(res.items)}개 성공 후 {fid or '?'} "
                                   f"{getattr(result, 'failed_stage', '') or ''} {why or getattr(result, 'message', '')} "
                                   f"→ 재계획 {replans}/{self._p('retry_max')}")
            if out.action == "STOP":
                self._alert(order_id, f"재계획 불가: {out.warnings[-1] if out.warnings else why}", why)
                return None
            if replans > self._p("retry_max"):
                self._alert(order_id, f"재계획 {self._p('retry_max')}회 넘게 실패해서 중단 "
                                      f"(마지막 실패: {fid or '?'} {why or getattr(result, 'message', '')})", "RETRY_EXCEEDED")
                return None
            if out.action == "REPLAN_FULL":
                # 상자가 비어 있으면 처음부터 다시 (상자 선택까지 다시 함, 상자는 이미 테이프 자리에 있으면 그대로)
                res, plan_msg = self._plan_once(parsed)
                continue
            # 부분 재계획: 상자 안 물건은 고정, 남은 물건만 같은 상자에서 다시 계획 (다시 인식)
            prev = res

            def fail_plan():
                objs, prods = self._perceive(order_id)
                objs, _boxes = self._split_boxes(objs)
                if self._verify_on():
                    objs = self._outside(objs, prev)    # 상자 안에 보이는 물건을 다시 집지 않게
                return (replan_remaining(prev, cc, fid, why, objs, prods, self._cfg, mode, out.placed_actual),)
            res = self._with_retry(order_id, fail_plan)[0]
            res.warnings = parsed.warnings + res.warnings
            plan_msg = self._to_plan_msg(res, order_id, mode, replans)
            self._preview_pub.publish(plan_msg)
            if res.success:
                self._marker_pub.publish(self._to_markers(res))
            self.get_logger().info(f"[{order_id}] {res.error_code}: {res.message} ({res.compute_ms:.0f} ms)")

    def _next_round(self, parsed, res, rnd: int):
        """남은 물건을 다음 상자로 (물건이 남지 않을 때까지). order.continue_leftover=false 면 알림만."""
        self._alert(parsed.order_id, self._leftover_text(res.leftover, "상자 적재 끝. 다음 상자에 넣을 남은 물건"),
                    "ITEMS_LEFT")
        if not self._p("order.continue_leftover"):
            self._left_behind = dict(res.leftover)
            return None
        prods = getattr(self, "_last_products", None) or {}
        items = [{"name": prods[p].product_name if p in prods else p, "count": int(c)} for p, c in res.leftover.items()]
        self._alert(parsed.order_id, f"채운 상자({res.box.box_id})를 치워 주세요. 다음 상자 계획을 확인 팝업으로 묻습니다.",
                    "BOX_FULL")
        nxt = {"order_id": f"{parsed.order_id}-{rnd + 1}", "order_status": "ok", "mode": parsed.mode,
               "raw_text": f"(남은 물건 {rnd + 1}번째 상자)", "items": items, "conditions": []}
        return parse_order(json.dumps(nxt, ensure_ascii=False))

    def _send_items(self, res, order_id: str, mode: str, replans: int):
        """물건을 하나씩 /pack 으로 보내고 결과를 받는다 (제어와 계속 주고받기, 2026-11-28).
        반환: (마지막 result, 전체 기준 Outcome) — 실패하면 res.items 기준 성공 개수 · 실패 물건으로 돌려줘 재계획한다."""
        from copy import copy
        from .motion_tasks import Outcome
        result = view = None
        skipped = set()                                   # 건너뛴 물건 (pack.skip_failed)
        deps = res.support_dependencies or {}
        for k, it in enumerate(res.items):
            self._check_abort(order_id)
            if skipped & set(deps.get(it.instance_id, [])):     # 건너뛴 물건 위에 놓을 물건도 건너뜀
                skipped.add(it.instance_id)
                self._alert(order_id, f"{self._spoken(it.product_id)} 은(는) 받쳐 줄 물건이 없어 건너뜁니다.", "ITEM_NOT_TRIED", it.product_id)
                continue
            sub = copy(res)
            sub.items = [it]
            sub.fixed_items = list(res.fixed_items) + [x for x in res.items[:k] if x.instance_id not in skipped]
            sub.is_replan = bool(res.is_replan or k > 0)
            msg = self._to_plan_msg(sub, order_id, mode, replans)
            self.get_logger().info(f"[{order_id}] /pack {k + 1}/{len(res.items)}: {it.instance_id}({it.product_id})")
            result = self._send_pack(msg)
            o = interpret_result(result, [it.instance_id], len(sub.fixed_items))
            stage = str(getattr(result, "failed_stage", "") or "")
            if o.action != "DONE" and self._p("pack.skip_failed") and stage in ("pre_grasp", "grasp", "lift", "pre_place") \
                    and k + 1 < len(res.items):
                # 상자에 가기 전 실패 → 이 물건만 건너뛰고 다음 물건 (2026-12-02, 가장 큰 물건이 안 잡혀도 나머지는 담음)
                skipped.add(it.instance_id)
                self._alert(order_id, f"{self._spoken(it.product_id)} 을(를) 집지 못해 건너뛰고 다음 물건을 담습니다 "
                                      f"({o.reason_code or stage}).", "ITEM_SKIPPED", it.product_id)
                continue
            if o.action != "DONE":
                return result, Outcome(o.action, k + o.completed_count, o.failed_item_id or it.instance_id,
                                       o.reason_code, o.placed_actual, o.warnings)
            if self._verify_on():
                verdict, why, view = self._verify_item(order_id, res, it)
                if verdict != LOADED:
                    # 강화학습(skip_failed): 확인이 애매해도(넘어져 크기가 달라짐 등) 다시 인식해 바뀐 위치로 다시 집기 (2026-12-02)
                    again = verdict == NOT_LOADED or self._p("pack.skip_failed")
                    action = "RELOAD" if again else "VERIFY_FAILED"
                    return result, Outcome(action, k, it.instance_id, "NOT_LOADED", warnings=[f"{it.instance_id}: {why}"])
            if k + 1 < len(res.items) and self._recheck_scene(order_id, res, k + 1, view):
                return result, Outcome("RECHECK", k + 1, "", "RECHECK")
        if skipped:                                       # 건너뛴 물건이 있으면 다시 확인 · 재계획 없이 끝 (다음 에포크에서 다시)
            return result, Outcome("DONE", len(res.items) - len(skipped), warnings=[f"건너뜀: {sorted(skipped)}"])
        if not res.leftover and self._final_check(order_id, res, view):
            return result, Outcome("RECHECK_MORE", len(res.items), "", "RECHECK")
        return result, Outcome("DONE", len(res.items))

    def _recheck_view(self, order_id: str, res):
        """다시 확인용 인식: (상자 밖 물건, 상품) 또는 못 하면 None (경고만, 작업은 계속)."""
        if not self._p("pack.recheck_each") or self._p("perception.source") == "mongo":
            return None
        from .recheck import outside_box
        self._check_abort(order_id)
        try:
            objects, products = self._perceive(order_id)
        except PlanningError as e:
            self.get_logger().warn(f"[{order_id}] 다시 확인 인식 실패 → 계획대로 계속: {e.code} {e.message}")
            return None
        objects, _ = self._split_boxes(objects)
        return outside_box(objects, self._cfg.pose_for(res.box), res.box.inner_mm), products

    # ------------------------------------------------------------------ 적재 확인 (2026-11-30, load_verify.py)
    def _verify_on(self) -> bool:
        """주문마다 한 번 정한다. auto: 실제 인지 + 실제로 움직이는 제어일 때만 (가짜 장면은 물건이 안 사라짐)."""
        if self._verify is None:
            mode, why = str(self._p("pack.verify")), ""
            if mode == "auto":
                names = set(self.get_node_names())
                fake = names & set(FAKE_PERCEPTION_NODES)
                if not self._p("pack.recheck_each"):
                    why = "pack.recheck_each=false"
                elif self._p("perception.source") == "mongo":
                    why = "perception.source=mongo"
                elif fake:
                    why = f"가짜 인지 {sorted(fake)}"
                elif self._control_dry_run(names):
                    why = "제어 dry_run"
            self._verify = mode == "on" or (mode == "auto" and not why)
            self.get_logger().info(f"적재 확인(CV) {'켬' if self._verify else '끔'}"
                                   + (f" ({why})" if why else f" (pack.verify={mode})"))
        return self._verify

    def _control_dry_run(self, node_names: set) -> bool:
        """제어 pack_server 의 dry_run 파라미터 (못 읽으면 False = 실제로 움직인다고 봄)."""
        for name in sorted({"pack_server", "pack_sim_server"} & node_names):
            if name not in self._param_clis:
                self._param_clis[name] = self.create_client(GetParameters, f"/{name}/get_parameters",
                                                            callback_group=self._cb)
            cli = self._param_clis[name]
            try:
                if cli.wait_for_service(timeout_sec=1.0):
                    vals = _wait(cli.call_async(GetParameters.Request(names=["dry_run"])), 2.0, "dry_run").values
                    if vals and vals[0].bool_value:
                        return True
            except PlanningError as e:
                self.get_logger().warn(f"{name} dry_run 을 못 읽음 → 실제로 움직인다고 봄: {e.message}")
        return False

    def _outside(self, objects: list, res) -> list:
        from .recheck import outside_box
        return outside_box(objects, self._cfg.pose_for(res.box), res.box.inner_mm)

    def _as_view(self, objects: list, rejected: int, res) -> View:
        out = self._outside(objects, res)
        keep = {id(o) for o in out}
        return View(out, [o for o in objects if id(o) not in keep], rejected)

    def _verify_item(self, order_id: str, res, it):
        """방금 놓은 물건이 담겼는지. 반환: (판단, 이유, (상자 밖 물건, 상품)). 집기 전 장면 = 마지막 인식."""
        before = self._as_view(self._scene[0], self._scene[1], res)
        verdict, why, view = UNKNOWN, "", None
        self._placed_ids.add(it.instance_id)        # 지금부터의 인식에서 같은 번호가 나오면 바꾼다 (안 담겼으면 되돌림)
        learning, empties = bool(self._p("planner.ppo_learn_dir")), 0
        tries = 1 + max(0, int(self._p("pack.verify_view_tries")))
        for _ in range(tries):
            self._check_abort(order_id)
            try:
                objects, products = self._perceive(order_id)
                objects, _boxes = self._split_boxes(objects)
            except PlanningError as e:
                if e.code == "PERCEPTION_FAILED" and lying_products(e.message):
                    # 2026-12-03: 남은 물건이 모두 '누움' 으로 제외됨 → 인식 0개로 보고 누운 물건으로 판단
                    after = View([], [], rejected_count(e.message))
                    verdict, why = judge(before, after, it.product_id, float(self._p("min_confidence")))
                    verdict, why = resolve_lying(verdict, why, it.product_id, e.message)
                    view = ([], dict(getattr(self, "_last_products", None) or {}))
                    if verdict != UNKNOWN:
                        break
                    continue
                if e.code != "PERCEPTION_FAILED" or not empty_table(e.message):
                    why = f"인식 실패 {e.code} {e.message}"
                    self.get_logger().warn(f"[{order_id}] 적재 확인: {why}")
                    # 학습 중에는 "다시 놓아 주세요" 안내를 하지 않는다 (확인 중에 물건을 옮기면 결과가 바뀜). 계속 안 보이면 멈춤
                    if retryable(e.code, e.message) and not learning:
                        self._say_retry(order_id, e.message)
                    continue
                clear, empties = depth_clear(e.message), empties + 1
                if clear is False or (clear is None and learning):
                    why = f"인식은 0개지만 작업대가 비었다고 볼 수 없음 ({e.message[-60:]})"
                    self.get_logger().warn(f"[{order_id}] 적재 확인: {why}")
                    continue
                if clear and empties < 2 and tries > 1:       # 빈 작업대는 2번 찍어 확인
                    verdict, why = UNKNOWN, "빈 작업대를 한 번만 봄"
                    continue
                objects, products = [], dict(getattr(self, "_last_products", None) or {})   # 작업대가 비었음
                self._scene = ([], 0)
            after = self._as_view(objects, self._scene[1], res)
            verdict, why = judge(before, after, it.product_id, float(self._p("min_confidence")))
            verdict, why = resolve_lying(verdict, why, it.product_id, getattr(self, "_perc_msg", ""))
            view = (after.outside, products)
            if verdict != UNKNOWN:
                break
        if self._p("pack.verify_box_view"):
            verdict, why = combine((verdict, why), *self._box_view(order_id, it))
        self.get_logger().info(f"[{order_id}] 적재 확인 {it.instance_id}({it.product_id}): {verdict} — {why}")
        if verdict == LOADED:
            self._alert(order_id, loaded_speech(self._product_name(it.product_id)), "ITEM_LOADED", it.product_id)
        else:
            self._placed_ids.discard(it.instance_id)
        return verdict, why, view

    def _box_view(self, order_id: str, it) -> tuple[bool | None, str]:
        """상자 위에서 보기: 인지가 /plan/preview 의 놓을 자리에 물건이 있는지 본다. 못 보면 (None, 이유)."""
        try:
            if not self._check_cli.wait_for_service(timeout_sec=1.0):
                raise PlanningError("CHECK_UNAVAILABLE", "/perception/check 없음")
            req = PerceptionCheck.Request()
            req.order_id, req.check_type, req.instance_id = order_id, "placed", it.instance_id
            res = _wait(self._check_cli.call_async(req), float(self._p("perception.timeout_s")), "/perception/check")
        except PlanningError as e:
            self.get_logger().warn(f"[{order_id}] 상자 보기 못 함 → 작업대로만 판단: {e.message}")
            return None, e.message
        if not res.success:
            self.get_logger().warn(f"[{order_id}] 상자 보기 못 함 → 작업대로만 판단: {res.message}")
            return None, res.message
        return bool(res.passed), res.message

    def _rename(self, objects: list) -> list:
        return unique_ids(objects, self._placed_ids, self._view_no)

    def _product_name(self, pid: str) -> str:
        prods = getattr(self, "_last_products", None) or {}
        return prods[pid].product_name if pid in prods else pid

    def _spoken(self, pid: str) -> str:
        return spoken_name(self._product_name(pid))

    def _final_check(self, order_id: str, res, view=None) -> bool:
        """마지막 물건을 넣은 뒤 작업대를 다시 본다. 가려져 있던 주문 물건이 보이면 True (self._recheck 에 둠)."""
        from .recheck import hidden_extra
        self._recheck = None
        verified = view is not None                 # 적재 확인을 했으면 그 장면을 그대로 쓴다 (다시 보지 않음)
        view = view or self._recheck_view(order_id, res)
        if view is None:
            return False
        objects, products = view
        from .recheck import drop_picked
        done = list(res.fixed_items) + list(res.items)
        if not verified:
            objects = drop_picked(objects, done, float(self._p("pack.recheck_tol_mm")))
        placed = [it.product_id for it in done]
        extra = hidden_extra(getattr(self, "_order_counts", {}), getattr(self, "_take_all", False), placed, objects)
        if not extra:
            self.get_logger().info(f"[{order_id}] 마지막 확인: 작업대에 더 담을 주문 물건 없음 (상자 밖 {len(objects)}개)")
            return False
        self.get_logger().warn(f"[{order_id}] 마지막 확인: 가려져 있던 물건 발견 {extra} → 같은 상자에 이어서 계획")
        self._recheck = (objects, products, extra)
        return True

    def _recheck_scene(self, order_id: str, res, done: int, view=None) -> bool:
        """물건 done 개를 넣은 뒤 작업대 다시 인식. 남은 물건이 계획과 다르면 True (장면은 self._recheck 에 둠).
        다시 인식이 실패하면 경고만 하고 계획대로 간다 (확인은 덧붙인 안전장치라 작업을 멈추지 않음)."""
        from .recheck import check_remaining
        self._recheck = None
        view = view or self._recheck_view(order_id, res)
        if view is None:
            return False
        objects, products = view
        problems = check_remaining(res.items[done:], objects, float(self._p("pack.recheck_tol_mm")))
        if not problems:
            self.get_logger().info(f"[{order_id}] 다시 확인: 남은 {len(res.items) - done}개 그대로 → 다음 물건")
            return False
        for iid, kind, text in problems:
            self.get_logger().warn(f"[{order_id}] 다시 확인 ({kind}) {iid}: {text}")
        self._recheck = (objects, products, None)
        return True

    def _split_boxes(self, objects: list) -> tuple[list, dict]:
        """인식 결과에서 상자(B00x · box_1 등)를 따로 뺀다. 반환: (물건, {box_id: SceneObj})."""
        from .box_transfer import box_label_map, is_box_label
        labels = box_label_map(self._get_box_specs())
        items, boxes = [], {}
        for o in objects:
            bid = is_box_label(o.product_id, labels)
            if bid:
                boxes.setdefault(bid, o)
            else:
                items.append(o)
        return items, boxes

    def _box_step(self, order_id: str, res) -> bool:
        """상자 운반: CV 가 본 상자를 테이프 자리(DB corners)로 옮긴다. CV 에 상자가 없으면 사람에게 놓아 달라고 알림."""
        from .box_transfer import BoxTransferConfig, box_transfer_task
        label = (self._catalog.box_labels.get(res.box.box_id) if self._catalog else None) \
            or BOX_LABELS.get(res.box.box_id, res.box.box_id)
        box_obj = (getattr(self, "_box_objs", None) or {}).get(res.box.box_id)
        if not self._p("box_transfer.enabled"):
            return True                                  # 사람이 놓음 (알림은 계획 직후 보냄)
        if box_obj is None:
            if self._p("box_transfer.enabled") and self._p("box_transfer.required"):
                self._alert(order_id, f"카메라에서 {label} 상자를 찾지 못해 중단", "BOX_NOT_FOUND")
                return False
            if self._p("box.auto_select"):          # 상자를 고른 경우(자동)만 어느 상자인지 알림 (사용자가 고르면 이미 앎)
                self._alert(order_id, f"{label} 상자를 사용합니다. 작업 위치에 놓아 주세요.", "BOX_SELECTED")
            return True
        target = self._cfg.pose_for(res.box)
        task = box_transfer_task(box_obj, res.box.inner_mm, target,
                                 BoxTransferConfig(wall_mm=self._p("box_transfer.wall_mm")))
        errs = check_tasks([task], res.box.inner_mm, self._cfg.gripper)
        if errs:
            self._alert(order_id, f"상자 운반 계획 오류: {'; '.join(errs[:2])}", "INVALID_GOAL")
            return False
        self._alert(order_id, f"{label} 상자를 테이프 자리로 옮깁니다.", "BOX_SELECTED")
        msg = self._to_plan_msg(replace(res, items=[], fixed_items=[]), order_id, "box_transfer")
        msg.items = [self._task_to_item_msg(task, msg.header.stamp)]
        result = self._send_pack(msg)
        if not result.success:
            self._alert(order_id, f"상자 운반 실패: {result.reason_code} {result.message}", "BOX_TRANSFER_FAILED")
            return False
        self.get_logger().info(f"[{order_id}] 상자 {res.box.box_id} 테이프 자리에 놓음")
        return True

    def _task_to_item_msg(self, t, stamp) -> PackingItem:
        """PickPlaceTask → PackingItem (상자 운반 goal 용)."""
        pi = PackingItem()
        pi.sequence, pi.instance_id, pi.product_id = int(t.sequence), t.instance_id, t.product_id
        pi.pick_pose = PoseStamped()
        pi.pick_pose.header.frame_id, pi.pick_pose.header.stamp = self._frame, stamp
        (pi.pick_pose.pose.position.x, pi.pick_pose.pose.position.y, pi.pick_pose.pose.position.z) = t.pick_xyz_m
        (pi.pick_pose.pose.orientation.x, pi.pick_pose.pose.orientation.y,
         pi.pick_pose.pose.orientation.z, pi.pick_pose.pose.orientation.w) = t.pick_quat
        c, sz = t.place_center_box_mm, t.placed_size_mm
        pi.place_center_mm = Point(x=c[0], y=c[1], z=c[2])
        pi.placement_min_corner_mm = Point(x=c[0] - sz[0] / 2.0, y=c[1] - sz[1] / 2.0, z=c[2])
        pi.placed_size_mm = Vector3(x=sz[0], y=sz[1], z=sz[2])
        pi.grip_axis_on_object, pi.grip_axis_in_box = t.grip_axis_on_object, t.grip_axis_in_box
        pi.gripper_open_width_mm, pi.gripper_grip_width_mm = float(t.open_width_mm), float(t.grip_width_mm)
        pi.gripper_release_width_mm = float(t.release_width_mm or t.open_width_mm)
        pi.place_method = t.place_method
        if t.grip_pick_xyz_m is not None and t.grip_place_box_mm is not None:
            pi.use_grip_point = True
            pi.grip_point_pick_m = Point(x=t.grip_pick_xyz_m[0], y=t.grip_pick_xyz_m[1], z=t.grip_pick_xyz_m[2])
            g = t.grip_place_box_mm
            pi.grip_point_place_mm = Point(x=g[0], y=g[1], z=g[2])
        return pi

    # ------------------------------------------------------------------ 다시 인식 (2026-11-30, recog_retry.py)
    def _recog_retry_on(self) -> bool:
        mode = str(self._p("perception.retry"))
        if mode != "auto":
            return mode == "on"
        return self._p("perception.source") != "mongo" and not set(self.get_node_names()) & set(FAKE_PERCEPTION_NODES)

    def _say_retry(self, order_id: str, message: str) -> None:
        """'물건이 인식이 안 되었습니다 …' 를 알리고 기다린다 (정지 · 취소는 바로 받음)."""
        wait_s = float(self._p("perception.retry_wait_s"))
        self.get_logger().warn(f"[{order_id}] 물건 인식 안 됨 → {wait_s:.0f}초 뒤 다시 인식: {message}")
        self._alert(order_id, retry_text(message, wait_s), "PERCEPTION_RETRY")
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            self._check_abort(order_id)
            time.sleep(0.1)

    def _skip_item(self, order_id: str, parsed, res, k: int, pid: str, reason: str, mode):
        """강화학습(skip_failed): res.items[k] 를 건너뛰고 남은 물건을 다시 계획. 남은 물건이 없거나 안 보이면
        담은 것까지로 주문을 끝내고 None (점수는 담은 물건으로, 2026-12-03)."""
        from copy import copy
        self._alert(order_id, f"{self._spoken(pid)} 이(가) {reason} 건너뛰고 다음 물건을 담습니다.", "ITEM_SKIPPED", pid)
        prev = copy(res)
        prev.items = list(res.items[:k]) + list(res.items[k + 1:])
        if k >= len(prev.items):
            return self._finish_loaded(order_id, res, k, "남은 물건 없음")

        def skip_plan():
            objs, prods = self._perceive(order_id)
            objs, _boxes = self._split_boxes(objs)
            return (replan_remaining(prev, k, "", "", self._outside(objs, prev), prods, self._cfg, mode),)
        try:
            new = self._with_retry(order_id, skip_plan)[0]
        except PlanningError as e:
            return self._finish_loaded(order_id, res, k, f"남은 물건 인식 실패 {e.code}")
        if not new.success and new.error_code in GONE_CODES:
            return self._finish_loaded(order_id, res, k, f"남은 물건이 안 보임 {new.error_code}")
        new.warnings = parsed.warnings + new.warnings
        return new

    def _finish_loaded(self, order_id: str, res, k: int, why: str):
        """담은 것까지로 이 상자 적재를 끝낸다 (완료 처리는 DONE 과 같음, 남은 물건은 담지 못함)."""
        from copy import copy
        done = copy(res)
        done.items = list(res.items[:k])
        for it in res.items[k + 1:]:             # 시도도 안 한 물건: 정책 탓 아님 → 학습에 안 씀 (ITEM_NOT_TRIED, 2026-12-03)
            self._alert(order_id, f"{self._spoken(it.product_id)} 은(는) 작업대에서 보이지 않아 담지 못했습니다.",
                        "ITEM_NOT_TRIED", it.product_id)
        self._save_run(order_id, done)
        self.get_logger().info(f"[{order_id}] 상자 {res.box.box_id} 담은 것까지로 적재 끝 ({why})")
        self._boxes_done.append(res.box.box_id)
        self._round_ok = True
        return None

    def _with_retry(self, order_id: str, fn):
        """fn() = 인식 + 계획 → 튜플 (첫 값이 PlanResult 면 ORDER_MISMATCH 도 다시). 못 본 물건이면 다시 인식."""
        n = 0
        while True:
            try:
                out = fn()
                res = out[0]
                if not isinstance(res, PlanResult) or res.success or not retryable(res.error_code, res.message):
                    return out
                if n >= int(self._p("perception.retry_max")) or not self._recog_retry_on():
                    return out
                message = res.message
            except PlanningError as e:
                if not retryable(e.code, e.message) or n >= int(self._p("perception.retry_max")) \
                        or not self._recog_retry_on():
                    raise
                message = e.message
            n += 1
            self._say_retry(order_id, message)

    def _plan_once(self, parsed) -> tuple[PlanResult, PackingPlan]:
        return self._with_retry(parsed.order_id, lambda: self._plan_try(parsed))

    def _plan_try(self, parsed) -> tuple[PlanResult, PackingPlan]:
        order_id, mode = parsed.order_id, parsed.mode
        objects, products = self._perceive(order_id)
        objects, self._box_objs = self._split_boxes(objects)   # 상자는 따로 (상자 운반용)
        self._last_products = products
        # D1 입력: 주문 이름 → product_id, 상자 힌트 → box_id
        links: dict[str, str] = {}
        order, warn = resolve_order(parsed, objects, {k: v.product_name for k, v in products.items()},
                                    self._cfg.icepack.product_id, self._cfg.min_confidence, links)
        self._order_doc = order_document(parsed, links)          # Order.items[].product_id (FK) 채운 문서
        # 마지막 물건 뒤 다시 확인(숨은 물건)용: 주문 수량 · 물건 지정 없음("적재 진행" = 작업대 물건 전부) 여부
        self._order_counts, self._take_all = dict(order), not parsed.names
        self._known = {"product_ids": set(products), "instance_ids": {o.instance_id for o in objects}}
        preferred = self._preferred_box(parsed.box_hint, parsed.warnings)
        # D1~D5
        if self._p("box.auto_select"):
            # 상자 전부를 넘기면 plan_in_boxes 가 다 들어가는 가장 작은 상자를 고른다
            boxes = self._get_boxes()
            locked = [b for b in boxes if b.box_id == getattr(self, "_lock_box", "")]
            if locked:                              # 같은 주문 안에서 다시 계획: 사람이 놓은 상자 그대로 (2026-12-03)
                boxes = locked
            res = plan_in_boxes(order, objects, products, boxes, self._cfg, mode, "")
        else:
            res = create_plan(order, objects, products, self._get_boxes(), self._cfg, mode, preferred)
        res.warnings = parsed.warnings + warn + res.warnings
        plan_msg = self._to_plan_msg(res, order_id, mode)
        self._preview_pub.publish(plan_msg)
        if res.success:
            self._marker_pub.publish(self._to_markers(res))
        self.get_logger().info(f"[{order_id}] {res.error_code}: {res.message} ({res.compute_ms:.0f} ms)")
        for t in res.box_traces:
            self.get_logger().info(f"   상자 검토: {t}")
        for it in (res.items if res.success else []):
            if it.com_local_mm is not None:
                d = it.placement.item.dims_mm
                c = it.com_local_mm
                self.get_logger().info(
                    f"   무게중심 {it.instance_id}({it.product_id}): DB X·Y·Z {d[0]:.0f}×{d[1]:.0f}×{d[2]:.0f} → "
                    f"({c[0]:.1f}, {c[1]:.1f}, {c[2]:.1f}) mm, 그리퍼 오프셋 ({it.grip_offset_mm[0]:.1f}, "
                    f"{it.grip_offset_mm[1]:.1f}), 쥐는 폭 {it.grip_width_mm:.0f} · 벌림 {it.open_width_mm:.0f}")
        return res, plan_msg

    def _perceive(self, order_id: str) -> tuple[list[SceneObj], dict[str, ProductInfo]]:
        """② 인지 + ③ 온톨로지. 처음 계획과 부분 재계획(재인식)이 같이 쓴다."""
        timeout = self._p("service_timeout_s")
        if self._p("perception.source") == "mongo":
            return self._perceive_from_mongo(order_id)
        # ② 인지
        if not self._perc_cli.wait_for_service(timeout_sec=timeout):
            raise PlanningError("PERCEPTION_UNAVAILABLE", "/perception/objects 응답 없음")
        preq = PerceptionObjects.Request()
        preq.order_id = order_id
        pres = _wait(self._perc_cli.call_async(preq), max(timeout, self._p("perception.timeout_s")), "/perception/objects")
        self._perc_msg = pres.message                  # '누움' 등 제외 이유 (적재 확인이 씀, 2026-12-03)
        if not pres.success:
            raise PlanningError("PERCEPTION_FAILED", pres.message)
        # MongoDB 상품 목록을 먼저 읽어 YOLO 클래스 이름 → product_id · product_name 을 DB 에서 찾는다 (2026-11-27)
        products = self._load_catalog().products if self._p("db.source") != "service" else None
        objects = [self._to_scene_obj(o, pres.header.frame_id, products) for o in pres.objects]
        self._view_no += 1
        if self._placed_ids:                        # 상자에 담긴 물건과 번호가 겹치면 바꾼다 (적재 확인이 켜졌을 때만 채워짐)
            objects = self._rename(objects)
            self._known.setdefault("instance_ids", set()).update(o.instance_id for o in objects)
        self._scene = (objects, rejected_count(pres.message))   # 적재 확인의 '집기 전 장면'
        self._save_instances(order_id, objects)
        if products is not None:
            return objects, products
        # db.source=service: ③ 물성 딕셔너리 (결정 2026-11-27: 카메라는 인식만, 물성은 DB). 인식 결과(클래스 이름)를 키로 요청
        if self._dict_cli.wait_for_service(timeout_sec=timeout):
            dreq = OntologyDict.Request()
            dreq.keys = sorted({(o.class_name or o.product_id) for o in pres.objects})
            dres = _wait(self._dict_cli.call_async(dreq), timeout, "/ontology/dict")
            if dres.success:
                return objects, products_from_dict(dres.dict_json, self._class_map)
            self.get_logger().warn(f"/ontology/dict 실패: {dres.message} → /ontology/query")
        # ③ 온톨로지 (작업대에서 인식된 상품 전부 → 이름으로 주문 해석)
        if not self._onto_cli.wait_for_service(timeout_sec=timeout):
            return objects, self._ontology_fallback("/ontology/query 응답 없음")
        oreq = OntologyQuery.Request()
        oreq.product_ids = sorted({o.product_id for o in objects})
        ores = _wait(self._onto_cli.call_async(oreq), timeout, "/ontology/query")
        if not ores.success:
            return objects, self._ontology_fallback(ores.message)
        products = {o.product_id: ProductInfo(o.product_id, o.product_name, o.width, o.length, o.height,
                                              o.weight_g, o.is_valuable, o.fragility, o.temperature or "room",
                                              o.shape or "box", o.grip_width_mm) for o in ores.products}
        return objects, products

    def _perceive_from_mongo(self, order_id: str) -> tuple[list[SceneObj], dict[str, ProductInfo]]:
        """MongoDB 의 가장 최근 인식 결과(PerceptionResult · ProductInstance)를 작업대 물건으로 쓴다 (2026-11-28)."""
        import datetime as _dt
        from .mongo_source import fetch_latest_perception, scene_from_instances
        uri = find_mongo_uri(self._p("db.env_file"))
        if not uri:
            raise PlanningError("PERCEPTION_UNAVAILABLE", "perception.source=mongo 인데 MONGO_URI 없음 (db/.env)")
        try:
            pr, insts = fetch_latest_perception(uri, self._p("db.name"))
        except Exception as e:   # 접속 · 인증 · pymongo 없음
            raise PlanningError("PERCEPTION_UNAVAILABLE", f"MongoDB 인식 결과 읽기 실패 ({type(e).__name__})") from e
        if pr is None or not insts:
            raise PlanningError("PERCEPTION_FAILED", "MongoDB 에 인식 결과(PerceptionResult)가 없음 → 먼저 관찰 · 저장")
        max_age = self._p("perception.max_age_s")
        created = pr.get("created_at")
        if max_age > 0 and isinstance(created, _dt.datetime):
            age = (_dt.datetime.now() - created).total_seconds()
            if age > max_age:
                raise PlanningError("PERCEPTION_STALE", f"인식 결과가 {age:.0f}초 전 것 (> {max_age:.0f}초) → 다시 관찰")
        products = self._load_catalog().products
        objects, warns = scene_from_instances(insts, products, self._cfg.motion.table_z_m, pr.get("detections"))
        for w in warns:
            self.get_logger().warn(w)
        # 이름만 있는 물건은 YOLO 클래스 → DB 상품으로 (철자가 조금 달라도)
        fixed = []
        for o in objects:
            if o.product_id not in products:
                pid, name, note = resolve_class(o.product_id, products, self._class_map)
                if pid:
                    o = replace(o, product_id=pid)
            fixed.append(o)
        self.get_logger().info(f"[{order_id}] MongoDB 인식 결과 {pr.get('perception_result_id')}: "
                               f"{[o.product_id for o in fixed]}")
        return fixed, products

    def _ontology_fallback(self, why: str) -> dict[str, ProductInfo]:
        """db_server 가 없을 때: 패키지 config 의 시드 파일로 물건 크기 · 온톨로지를 쓴다."""
        if not self._p("ontology.seed_fallback"):
            raise PlanningError("ONTOLOGY_UNAVAILABLE", why)
        if self._seed_products is None:
            try:
                self._seed_products = load_product_seed(*seed_paths())
            except (OSError, ValueError, KeyError) as e:
                raise PlanningError("ONTOLOGY_UNAVAILABLE", f"{why}, 시드 파일도 읽지 못함: {e}") from e
        self.get_logger().warn(f"{why} → config 시드 사용 ({len(self._seed_products)}종)")
        return dict(self._seed_products)

    ALERT_KIND = {"BOX_TOO_SMALL": "box_too_small", "BOX_NOT_SELECTED": "box_not_selected",
                  "UNKNOWN_BOX": "box_not_selected", "BOX_SELECTED": "box_selected", "ITEMS_LEFT": "items_left",
                  "BOX_FULL": "box_full", "USER_CANCELLED": "cancelled", "ORDER_DONE": "order_done",
                  "ORDER_BUSY": "order_busy", "ORDER_CANCELLED": "cancelled",
                  "HIDDEN_FOUND": "items_found", "HIDDEN_NO_SPACE": "items_left",
                  # kind "manual": 안내 방송(ui announce.py)이 문장을 그대로 읽고, 음성 노드는 주문을 끝내지 않는다 (2026-11-30)
                  "ITEM_LOADED": "manual", "ITEM_RELOAD": "manual", "HIDDEN_FAILED": "manual", "ITEM_SKIPPED": "manual",
                  "ITEM_NOT_TRIED": "manual",
                  "PERCEPTION_RETRY": "manual", "PPO_PREVIEW": "manual"}

    def _names_text(self, counts: dict[str, int], products: dict) -> str:
        return ", ".join(f"{products[p].product_name if p in products else p} {n}개" for p, n in counts.items())

    def _leftover_text(self, leftover: dict[str, int], head: str) -> str:
        prods = getattr(self, "_last_products", None) or {}
        names = ", ".join(f"{prods[p].product_name if p in prods else p} {c}개" for p, c in leftover.items())
        return f"{head}: {names}"

    def _alert(self, order_id: str, text: str, code: str = "", product_id: str = "") -> None:
        """예외 알림 → UI. std_msgs/String JSON {"kind", "text", "order_id", "code"} (docs/인터페이스.md, 2026-11-27 통합).
        kind: box_too_small (더 큰 상자로 바꾸세요) / box_not_selected (상자를 고르세요) / plan_failed. UI 는 text 를 표시."""
        msg = {"kind": self.ALERT_KIND.get(code, "plan_failed"), "text": text, "order_id": order_id, "code": code}
        if product_id:                               # 물건별 알림에 상품 ID (학습 루프가 재계획 뒤에도 물건별 결과를 맞춤, 2026-12-02)
            msg["product_id"] = product_id
        # rclpy 는 같은 호출 자리에서 로그 수준을 바꾸면 ValueError → 수준별로 다른 줄에서 부른다
        if code in ("BOX_SELECTED", "ITEMS_LEFT", "BOX_FULL", "ORDER_DONE", "ORDER_BUSY", "ORDER_CANCELLED",
                    "HIDDEN_FOUND", "HIDDEN_NO_SPACE", "ITEM_LOADED", "ITEM_RELOAD", "PERCEPTION_RETRY", "PPO_PREVIEW",
                    "ITEM_SKIPPED", "ITEM_NOT_TRIED"):
            self.get_logger().info(f"/alert {msg}")
        else:
            self.get_logger().error(f"/alert {msg}")
        self._alert_pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))

    def _load_catalog(self):
        """MongoDB 에서 Product · Box 를 읽는다 (db.source=mongo). 실패하면 config 시드. 상자 별칭도 Box 로 다시 만든다."""
        uri = find_mongo_uri(self._p("db.env_file")) if self._p("db.source") == "mongo" else ""
        if self._p("db.source") == "mongo" and not uri:
            self.get_logger().warn("MONGO_URI 없음 (환경 변수 · db.env_file) → config 시드 사용")
        cat = load_catalog(*seed_paths(), uri=uri, db_name=self._p("db.name"),
                           fill_missing_from_seed=self._p("db.fill_missing_from_seed"))
        for w in cat.warnings:
            self.get_logger().warn(w)
        if self._catalog is None or self._catalog.source != cat.source:
            self.get_logger().info(f"상품 · 상자 목록: {cat.source} (상품 {len(cat.products)}종, 상자 "
                                   f"{', '.join(b.box_id for b in cat.boxes)})")
        self._catalog = cat
        self._box_alias = {**self._box_alias, **cat.box_alias}
        return cat

    def _get_boxes(self) -> list:
        boxes = self._get_box_specs()
        if self._p("box.use_db_corners"):
            # 상자 놓는 자리 = DB Box.corners (꼭짓점 4개) → 상자별 BoxPose (2026-11-28)
            poses = box_poses_from_specs(boxes)
            if poses != self._cfg.box_poses:
                self._cfg = replace(self._cfg, box_poses=poses)
                for bid, bp in poses.items():
                    self.get_logger().info(f"상자 {bid} 놓는 자리 (DB corners): 원점 ({bp.x * 1000:.1f}, {bp.y * 1000:.1f}, "
                                           f"{bp.z * 1000:.1f}) mm, yaw {math.degrees(bp.yaw):.2f}°")
            missing = [b.box_id for b in boxes if b.box_id not in poses]
            if missing:
                self.get_logger().warn(f"상자 {missing}: DB corners 없음 → box_pose 파라미터 자리 사용")
        return boxes

    def _get_box_specs(self) -> list:
        if self._p("db.source") != "service":
            return (self._catalog or self._load_catalog()).boxes
        try:
            if self._box_cli.wait_for_service(timeout_sec=self._p("service_timeout_s")):
                b = _wait(self._box_cli.call_async(DbBox.Request()), self._p("service_timeout_s"), "/db/box")
                if b.success and b.boxes:
                    specs = [BoxSpec(x.box_id, x.box_name, x.width, x.length, x.height) for x in b.boxes]
                    # /db/box (db_server, 2026-11-29) 는 corners 를 안 줌 → MongoDB · 시드 Box.corners 로 채움
                    # (2026-11-29 개선 3: 계획 파트 시험판 cobot2_robot_test_1129 에서 가져옴)
                    specs = corners_from_message(specs, b.message)      # 2026-11-30 PR 46: message 뒤 corners_json (실제 DB 값)
                    specs, filled = fill_corners(specs, (self._catalog or self._load_catalog()).boxes)
                    if filled:
                        self.get_logger().info(f"/db/box 상자 {filled}: 놓는 자리(corners)는 MongoDB · 시드 Box 값 사용")
                    return specs
        except PlanningError as e:
            self.get_logger().warn(e.message)
        self.get_logger().warn("/db/box 실패 → 파라미터 상자 규격 사용")
        return self._fallback_boxes

    def _save_instances(self, order_id: str, objects: list[SceneObj]) -> None:
        docs = [m.to_doc() for m in product_instances(objects, self._frame)]
        if not docs or not self._inst_cli.wait_for_service(timeout_sec=1.0):
            return
        req = SaveInstances.Request()
        req.order_id, req.instances_json = order_id, json.dumps(docs, ensure_ascii=False)
        self._inst_cli.call_async(req)

    # ------------------------------------------------------------------ /plan/confirm (Phase 2~)
    def _on_confirm(self, req, res):
        if not self._pending_order or req.order_id != self._pending_order:
            res.accepted, res.message = False, "확인 대기 중인 계획 없음"
            return res
        left = self._confirm_after - time.monotonic()
        if req.confirm and left > 0:                 # [아니오] 는 바로 받는다
            res.accepted, res.message = False, f"상자 안내가 끝나기 전입니다. {left:.0f}초 뒤에 다시 눌러 주세요."
            return res
        self._confirm_value = bool(req.confirm)
        self._confirm_event.set()
        res.accepted, res.message = True, "확인" if req.confirm else "취소"
        return res

    def _wait_confirm(self, order_id: str) -> bool:
        self._confirm_after = time.monotonic() + float(self._p("confirm.min_wait_s"))
        self._pending_order = order_id
        self._confirm_event.clear()
        ok = self._confirm_event.wait(self._p("confirm_timeout_s")) and self._confirm_value
        self._pending_order = ""
        return ok

    # ------------------------------------------------------------------ /pack · /db/save_run
    def _send_pack(self, plan_msg: PackingPlan):
        """/pack 결과(Pack.Result) 를 그대로 돌려준다. goal 거부도 실패 결과로 만든다."""
        if not self._pack_cli.wait_for_server(timeout_sec=self._p("service_timeout_s")):
            raise PlanningError("CONTROL_UNAVAILABLE", "/pack Action Server 없음")
        goal = Pack.Goal()
        goal.plan = plan_msg
        handle = _wait(self._pack_cli.send_goal_async(goal), self._p("service_timeout_s"), "/pack goal")
        if not handle.accepted:
            r = Pack.Result()
            r.success, r.message, r.reason_code = False, "goal 거부", "ABORTED"
            return r
        self._goal_handle = handle
        try:
            result = _wait(handle.get_result_async(), self._p("pack_timeout_s"), "/pack result").result
        except PlanningError:
            # 시간 초과: 제어가 계속 움직이지 않도록 goal 을 취소하고 실패로 처리한다 (제어 15:00 피드백)
            handle.cancel_goal_async()
            self.get_logger().error(f"/pack 결과 {self._p('pack_timeout_s'):.0f}s 초과 → goal 취소 요청")
            raise
        finally:
            self._goal_handle = None
        return result

    def _save_run(self, order_id: str, res: PlanResult, status: str = "completed") -> None:
        """MongoDB PackingResult 저장 (실제 스키마). 부분 재계획이면 이미 놓인 물건까지 placements 에 포함.
        FK(order_id, box_id, instance_id, Order.items[].product_id)는 MongoDB 가 강제하지 않으므로 여기서 검사."""
        pr = to_packing_result(res, order_id, f"PK-{order_id}", status)
        known = getattr(self, "_known", {})
        box_ids = {b.box_id for b in self._get_boxes()}
        errs = check_references(product_ids=known.get("product_ids", ()), box_ids=box_ids,
                                instance_ids=known.get("instance_ids", ()), order=getattr(self, "_order_doc", None),
                                packing=pr)
        if errs:
            self.get_logger().error(f"[{order_id}] DB 참조 오류로 저장 안 함: {'; '.join(errs[:3])}")
            return
        if not self._save_cli.wait_for_service(timeout_sec=self._p("service_timeout_s")):
            self.get_logger().warn("/db/save_run 없음 — 회차 기록 생략")
            return
        req = SaveRun.Request()
        req.order_id = order_id
        req.packing_result_json = json.dumps(pr.to_doc(), ensure_ascii=False)
        od = getattr(self, "_order_doc", None)
        req.order_json = json.dumps(od.to_doc(), ensure_ascii=False) if od is not None else ""
        self._save_cli.call_async(req)

    # ------------------------------------------------------------------ 변환
    def _to_scene_obj(self, o, header_frame: str, products: dict | None = None) -> SceneObj:
        frame = o.frame_id or header_frame or self._frame
        pose = o.pose
        if frame != self._frame:
            try:
                from tf2_geometry_msgs import do_transform_pose
                pose = do_transform_pose(o.pose, self._tf_buffer.lookup_transform(self._frame, frame, Time()))
            except TransformException as e:
                raise PlanningError("TF_FAILED", f"{frame} -> {self._frame}: {e}") from e
        q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        d = o.dimensions_m
        # 상품 찾기: product_id(P001 …)가 DB 에 있으면 그대로, 아니면 YOLO 클래스 이름으로 MongoDB Product 에서
        #   product_id · product_name 을 찾는다 (철자가 조금 달라도: peppero_almond → P001 pepero_almond)
        if products is not None:
            label = o.product_id if o.product_id in products else (o.class_name or o.product_id)
            pid, name, note = resolve_class(label, products, self._class_map)
            if note:
                self.get_logger().warn(f"{o.instance_id}: {note}")
            if not pid:
                pid = label                                  # 모르는 물건: 주문 매칭에서 UNKNOWN_PRODUCT
            else:
                self.get_logger().info(f"{o.instance_id}: 클래스 '{o.class_name or o.product_id}' → {pid} ({name})")
        else:
            pid = map_class(o.product_id or o.class_name, self._class_map)   # db.source=service: 고정 표
        return SceneObj(o.instance_id, pid, float(o.confidence), pose.position.x, pose.position.y,
                        pose.position.z, yaw_from_quat(q), (d.x, d.y, d.z), q, o.perception_result_id)

    def _pick_pose(self, obj: SceneObj | None, stamp) -> PoseStamped:
        """인지가 준 물체 중심 위치 + 쿼터니언 (선반 좌표계). 쿼터니언이 없으면 yaw 로 만든다."""
        ps = PoseStamped()
        ps.header.frame_id, ps.header.stamp = self._frame, stamp
        if obj is None:
            return ps
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = obj.x_m, obj.y_m, obj.z_m
        (ps.pose.orientation.x, ps.pose.orientation.y,
         ps.pose.orientation.z, ps.pose.orientation.w) = obj.quat or quat_from_yaw(obj.yaw_rad)
        return ps

    def _to_plan_msg(self, r: PlanResult, order_id: str, mode: str, replan_count: int = 0) -> PackingPlan:
        msg = PackingPlan()
        msg.is_replan, msg.replan_count = r.is_replan, int(replan_count)
        msg.fixed_instance_ids = [it.instance_id for it in r.fixed_items]
        stamp = self.get_clock().now().to_msg()
        msg.header.stamp, msg.header.frame_id = stamp, self._frame
        msg.order_id, msg.packing_result_id = order_id, f"PK-{order_id}"
        msg.method, msg.phase, msg.pack_mode = r.method, int(self._cfg.phase), mode
        msg.box_traces = list(r.box_traces)
        msg.space_utilization = float(r.utilization)
        msg.icepack_contact_ratio = float(r.icepack_contact_ratio)
        msg.score, msg.compute_time_ms = float(r.score), float(r.compute_ms)
        msg.warnings = list(r.warnings) + ([] if r.success else [f"{r.error_code}: {r.message}"])
        if r.box is None:
            return msg
        bp = self._cfg.pose_for(r.box)                 # 상자별 놓는 자리 (DB corners)
        msg.box_id = r.box.box_id
        msg.box_inner_mm = Vector3(x=r.box.inner_mm[0], y=r.box.inner_mm[1], z=r.box.inner_mm[2])
        msg.box_pose = PoseMsg()
        msg.box_pose.position.x, msg.box_pose.position.y, msg.box_pose.position.z = bp.x, bp.y, bp.z
        (msg.box_pose.orientation.x, msg.box_pose.orientation.y,
         msg.box_pose.orientation.z, msg.box_pose.orientation.w) = quat_from_yaw(bp.yaw)
        for it in r.items:
            pi = PackingItem()
            pi.sequence, pi.instance_id, pi.product_id = it.sequence, it.instance_id, it.product_id
            p = it.placement
            pi.is_icepack = p.item.is_icepack
            # TCP 자세 · 손목 회전은 제어가 계산한다 (2026-11-27). 계획은 집을 물체 자세 + 상자 안 배치 + 파지 방향
            pi.pick_pose = self._pick_pose(it.pick_obj, stamp)
            pi.placement_min_corner_mm = Point(x=float(p.pos_mm[0]), y=float(p.pos_mm[1]), z=float(p.pos_mm[2]))
            pi.place_center_mm = Point(x=p.pos_mm[0] + p.size_mm[0] / 2.0, y=p.pos_mm[1] + p.size_mm[1] / 2.0,
                                       z=float(p.pos_mm[2]))
            pi.placed_size_mm = Vector3(x=float(p.size_mm[0]), y=float(p.size_mm[1]), z=float(p.size_mm[2]))
            pi.yaw_in_box_deg = float(p.yaw_in_box_deg) if p.yaw_in_box_deg is not None else 0.0
            pi.grip_axis_on_object = "height" if p.item.push_down else LOCAL_AXIS_NAME.get(p.grip_axis_local, "")
            tp = getattr(it, "tool_push", None)
            pi.place_method = "push_down" if p.item.push_down else ("tool_push" if tp is not None else "")
            if tp is not None:   # 손가락 자리가 없어 옆에 내려놓고 도구로 밀어 넣기 (2026-11-27)
                r = tp.release_pos_mm
                pi.release_center_mm = Point(x=r[0] + p.size_mm[0] / 2.0, y=r[1] + p.size_mm[1] / 2.0, z=r[2])
                pi.push_axis_in_box = tp.axis_name
                pi.push_dir = int(tp.sign)
                pi.push_distance_mm = float(tp.dist_mm)
            pi.grip_axis_in_box = "xy"[p.grip_axis_box] if p.grip_axis_box in (0, 1) else ""
            pi.gripper_open_width_mm = float(it.open_width_mm)          # 집으러 내려갈 때 (기본 최대 110)
            pi.gripper_release_width_mm = float(it.release_width_mm or it.open_width_mm)   # 상자 안에서 놓을 때
            pi.gripper_grip_width_mm = float(it.grip_width_mm)
            pi.weight_g = float(p.item.weight_g or 0.0)
            pi.tipped = p.tipped
            pi.tip_axis = LOCAL_AXIS_NAME.get(p.axes[2], "") if p.tipped else ""
            if it.grip_place_box_mm is not None and not p.tipped and not p.item.push_down:
                # 무게중심 기준 그리퍼 위치 (2026-11-29: 항상 보냄). 무게중심 = DB X(길이) · Y(너비) · Z(높이) 로 계산
                #   DB com_x/y/z 가 있으면 그 값, 없으면 (X/2, Y/2, Z/2) → 그 수직선 위를 쥔다 (grip_point.py)
                g = it.poses["grasp"].position
                pi.use_grip_point = True
                pi.com_offset_mm = Vector3(x=it.com_offset_mm[0], y=it.com_offset_mm[1], z=it.com_offset_mm[2])
                cz = (it.pick_obj.z_m + it.com_offset_mm[2] / 1000.0) if it.pick_obj else 0.0   # 무게중심 높이
                pi.grip_point_pick_m = Point(x=g[0], y=g[1], z=cz)
                gp = it.grip_place_box_mm
                pi.grip_point_place_mm = Point(x=gp[0], y=gp[1], z=gp[2])
            msg.items.append(pi)
        return msg

    def _to_markers(self, r: PlanResult) -> MarkerArray:
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        bp = self._cfg.pose_for(r.box) if r.box is not None else self._cfg.box_pose
        q = quat_from_yaw(bp.yaw)

        def cube(mid, center_mm, size_mm, rgba, ns) -> Marker:
            m = Marker()
            m.header.frame_id = self._frame
            m.ns, m.id, m.type, m.action = ns, mid, Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = box_to_shelf(bp, center_mm)
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
            m.scale.x, m.scale.y, m.scale.z = (v / 1000.0 for v in size_mm)
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            return m

        W, D, H = r.box.inner_mm
        arr.markers.append(cube(0, (W / 2, D / 2, H / 2), (W, D, H), (0.9, 0.7, 0.3, 0.15), "box"))
        for it in r.items:
            p = it.placement
            rgba = (0.3, 0.6, 1.0, 0.9) if p.item.is_cold or p.item.is_icepack else (0.8, 0.8, 0.8, 0.9)
            center = tuple(p.pos_mm[i] + p.size_mm[i] / 2 for i in range(3))
            arr.markers.append(cube(it.sequence, center, p.size_mm, rgba, "items"))
        return arr


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlannerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

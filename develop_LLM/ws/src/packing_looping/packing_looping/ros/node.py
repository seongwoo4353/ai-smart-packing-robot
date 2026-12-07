"""packing_looping ROS 노드: 새 구조(감시 루프 + 이벤트 기반 지휘)를 한 프로세스에서 돌린다.

지휘 · 감시 · 작업자는 타이머 한 스레드(dt)에서만 돈다. ROS 콜백은 RosBus.post 로 넣기만 한다.
안전 경로는 버스와 따로 즉시 처리한다: 정지 · 안전 정지 입력이 오면 콜백에서 바로 SpeedlGuard.stop().

world:=sim   운동학 가상 로봇 · 물건 (KinSim). 두산 · 카메라 없이 흐름 확인
world:=real  두산 speedl · 손목 D435i · RG2 (hw/ 에서 가져온 robot_control 코드). armed:=false 면 speedl 안 보냄 [실물 확인 전]

받음 (String)
  <order_topic>      주문 JSON (기본 /looping/order. 기존 계획 노드와 동시에 돌 때 같은 주문을 두 번 처리하지 않게 따로 둠)
  /voice/command     "stop" · "cancel" · "정지" · "취소" → 즉시 speedl 0 + 주문 취소 (팀 인터페이스: stop · cancel = 주문 중단)
                     "pause" · "일시정지" · "잠깐" → 일시 정지 [제안: 팀 인터페이스에 없는 값. 음성 쪽은 아직 안 보냄]
  /looping/pause     일반 일시 정지 (1 · 5장): 즉시 speedl 0, 주문 유지, /looping/resume 승인 뒤 재관측부터 [제안]
  /looping/confirm   계획 확인: "yes" · "no" 또는 {"confirm": true/false}
  /looping/safety    "stop" → 안전 정지 (즉시 speedl 0, 래치) · "release" → 해제 (재개는 /looping/resume 로 따로)
  /looping/resume    사람 재개 승인
보냄 (String JSON)
  /looping/event     지휘 상태 전이 · 판정 변화 · 정책 판단 · 완료 · 물건별 진행 (kind 칸으로 구분)
  /looping/preview   (래치) 계획 미리 보기 + 상자 안 자리 (ui.payload.preview_payload)
  /looping/info      (래치) 시작 때 한 번: 실행 환경 · 상품 · 상자 (ui.payload.info_payload)
  /looping/mode      모드 명령 (감시 주기마다)
  /alert             기존 형식 {"kind","text","order_id","code"}

ros2 run packing_looping node --ros-args -p world:=sim
ros2 run packing_looping node --ros-args -p world:=real -p armed:=true -p model_path:=<.pt>
ros2 run packing_looping ui        # 화면 http://localhost:8100 (토픽으로만 연결)
"""
from __future__ import annotations

import json
import os
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from ..adapters import assemble
from ..conductor import ConductorConfig
from ..contracts import MODE_TOPIC, TERMINAL, Ev, Stage
from ..fakes import KinSim
from ..jobs import ThreadRunner
from ..seed.ontology import load_product_seed, seed_paths
from ..speech import shorten
from ..system import PickCheckConfig, SystemConfig
from ..ui.payload import info_payload, preview_payload
from .bus import RosBus
from .real import box_frames_from_seed, boxes_from_seed, catalog_from_seed, order_names
from .robot_io import GripSpec, PoseBuffer, RosRobot, SpeedlGuard, guard_config_from

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)   # 화면을 나중에 켜도 받게
UI_EVENTS = (Ev.STAGE, Ev.VERDICT, Ev.DECISION, Ev.FINISHED, Ev.EXEC_STEP, Ev.STEP_DONE, Ev.VERIFY_OK, Ev.VERIFY_BAD,
             Ev.PICKED, Ev.GRASP_OK, Ev.GRASP_BAD, Ev.SEARCH_LOCK, Ev.CHECK_OK, Ev.CHECK_FAIL,
             Ev.SEARCH_DONE, Ev.BOX_EVENT)
PAUSE_WORDS = ("pause", "일시정지", "일시 정지", "잠깐")
SIM_PICKUP = (-150.0, 250.0, -150.0, 300.0)
SIM_BOX_ORIGIN = (450.0, -100.0, 0.0)
SIM_SLOTS = [(-50.0, 0.0), (150.0, 0.0), (-50.0, 200.0), (150.0, 200.0)]
FINISH_ALERT = {Stage.DONE.value: ("ORDER_DONE", "order_done", "주문 완료"),
                Stage.CANCELLED.value: ("ORDER_CANCELLED", "cancelled", "주문 취소"),
                Stage.FAILED.value: ("PLAN_FAILED", "plan_failed", "주문 멈춤")}


class LoopingNode(Node):
    def __init__(self):
        super().__init__("packing_looping")
        p = lambda k, v: self.declare_parameter(k, v).value  # noqa: E731
        self.ns = p("robot_ns", "/dsr01")
        self.armed = bool(p("armed", False))
        self.world = p("world", "sim")
        dt = float(p("dt", 0.02))
        policy = bool(p("policy", False))
        recover_on = bool(p("recover", False))          # 사람 부르던 자리 → 복구 (docs/2026-12-03-LLM복구-설계.md)
        recover_llm = bool(p("recover_llm", False))     # 복구 판단에 LLM (끄면 코드 규칙 + 안전 기본값만)
        order_topic = p("order_topic", "/looping/order")
        sim_objects = [s for s in str(p("sim_objects", "")).split(",") if s.strip()]
        self.table_z = float(p("table_z", 34.5))
        box_origin = (float(p("box_x", 330.0)), float(p("box_y", 80.0)))
        pickup = tuple(float(v) for v in p("pickup", [400.0, 720.0, -330.0, 0.0]))   # 실물 물건 구역 (상자 B003 은 y ≥ 74) [확인 필요]
        self.home_after_done = bool(p("home_after_done", True))         # 주문 완료(DONE) 뒤 대기 자세(관찰 자세)로 돌아감
        # 음성 주문 연결 · 보이는 물건 주문 (docs/2026-12-02-보이는물건주문-음성-설계.md)
        self.voice = bool(p("voice", False))                  # /order(음성 노드)도 받고 그 주문은 계획 확인 없이 시작
        from ..scene_order import SceneOrderConfig
        self.scene_cfg = SceneOrderConfig(count_s=float(p("scene_count_s", 1.0)), p_min=float(p("scene_p_min", 0.8)))
        self.pickup = pickup
        self._auto_confirm: set[str] = set()                 # 음성 주문 id (미리 보기에서 바로 확인)
        self._scene_count = None                             # (트랙 시각 기준, 주문 id, 끝 시각) 보이는 물건 세는 중
        self._scene_acc: dict[str, str] = {}                 # 12-04: 여러 시점에서 센 트랙 {id: 상품} (가장자리 보러 간 뒤 합침)
        self._scene_looks = 0                                # 이번 세기에서 가장자리 보러 간 횟수
        self._scene_look = None                              # 가장자리 보러 가는 중인 주문 id (그동안 새 주문 안 받음)
        self._scene_resume = None                            # (다시 셀 시각, 주문 id, 보러 가기 성공) — _tick 에서
        self.scene_edge_looks = int(p("scene_edge_looks", 2))   # 처음 셀 때 가장자리에 걸린 물건 보러 가기 상한 [튜닝]
        self._inv_t, self._inv_last = 0.0, None
        self.look_before_order = bool(p("look_before_order", True))   # 실물: 주문 전 관찰 자세로 (camera_scan.observe_posx)
        config_path, model_path = p("config", ""), p("model_path", "")
        self.gripper_mode = str(p("gripper", "")).strip()     # 비우면 robot.yaml gripper.mode (virtual | digital | modbus)

        self.t0 = t0 = time.monotonic()
        self.clock = lambda: time.monotonic() - t0
        self.bus = RosBus(self.clock)
        self.products = load_product_seed(*seed_paths())
        self.catalog = catalog_from_seed(self.products)
        with open(seed_paths()[0], encoding="utf-8") as f:
            seed = json.load(f)
        self.boxes = boxes_from_seed(seed)
        self.io = ReentrantCallbackGroup()
        self.guard: SpeedlGuard | None = None

        if self.world == "real":
            robot = self._setup_real(config_path, model_path)
            frames = box_frames_from_seed(seed)          # 상자마다 실측 꼭짓점 (box_x · box_y 는 안 씀)
            origin = {k: v["origin"] for k, v in frames.items()} or (*box_origin, self.table_z)
            for k, v in frames.items():
                self.get_logger().info(f"상자 {k}: 원점 {tuple(round(x, 1) for x in v['origin'])}, "
                                       f"기울기 {v['yaw_deg']:.2f}° (계획은 0° 로 봄)")
        else:
            self.table_z, pickup, origin = 0.0, SIM_PICKUP, SIM_BOX_ORIGIN
            names = sim_objects or list(self.catalog)[:2]
            robot = KinSim({f"o{i}": (n, self.catalog[n].dims, SIM_SLOTS[i % len(SIM_SLOTS)])
                            for i, n in enumerate(names)})
        # 집기 전 위치 확인 (CHECK_NEXT): 실물만 기본 켬. 값은 robot.yaml pick_check (없으면 코드 기본 — 전부 튜닝 필요)
        check_next = self.world == "real" and bool(p("check_before_pick", True))
        pc = (getattr(self, "_cfg", None) or {}).get("pick_check") or {}
        known = set(PickCheckConfig.__dataclass_fields__)
        if set(pc) - known:
            self.get_logger().warn(f"robot.yaml pick_check 모르는 키 무시: {sorted(set(pc) - known)}")
        pcfg = PickCheckConfig(**{k: v for k, v in pc.items() if k in known})
        # 상자 확인 (docs/2026-12-02-상자확인-설계.md): 실물만 기본 켬. 값은 robot.yaml box_check (없으면 코드 기본 — 튜닝 값)
        from ..box_check import BoxCheckConfig
        box_on = self.world == "real" and bool(p("box_check", True))
        self.hover_on = self.world == "real" and bool(p("hover_check", True))
        bc = (getattr(self, "_cfg", None) or {}).get("box_check") or {}
        bknown = set(BoxCheckConfig.__dataclass_fields__)
        if set(bc) - bknown:
            self.get_logger().warn(f"robot.yaml box_check 모르는 키 무시: {sorted(set(bc) - bknown)}")
        bcfg = BoxCheckConfig(**{k: v for k, v in bc.items() if k in bknown})
        # 상자 찾기 (docs/2026-12-03-상자찾기-설계.md): 실물 · 상자 확인 켜짐 · 파라미터 box_locate 일 때만. 값은 robot.yaml box_locate
        from ..box_locate.locator import config_from
        lcfg = config_from((getattr(self, "_cfg", None) or {}).get("box_locate"), self.world,
                           box_on and bool(p("box_locate", True)), self.get_logger().warn)
        safety = (getattr(self, "_cfg", None) or {}).get("safety")
        from ..llm.recover import load_openai_key, recover_config_from
        rcfg = recover_config_from((getattr(self, "_cfg", None) or {}).get("recover"), recover_on, recover_llm,
                                   self.get_logger().warn)
        recover_complete = None
        if rcfg.enabled and rcfg.llm:
            key = load_openai_key()                     # 키 값은 로그에 쓰지 않음
            if not key:
                self.get_logger().warn("recover_llm: OPENAI_API_KEY 없음 (환경변수 · resource/.env) → LLM 없이 안전 기본값만")
            else:
                try:
                    os.environ.setdefault("OPENAI_API_KEY", key)
                    from ..llm.harness import openai_complete
                    recover_complete = openai_complete(rcfg.model)
                except Exception as e:                  # openai 패키지 없음 등
                    self.get_logger().warn(f"recover_llm: LLM 준비 실패 ({type(e).__name__}) → 안전 기본값만")
        cfg = SystemConfig(dt=dt, conductor=ConductorConfig(policy=policy, check_next=check_next,
                                                                      edge_search=check_next, box_check=box_on,
                                                                      box_check_last=box_on,   # 12-02: 마지막 물건도 상자 확인 (못 잡고 '완료' 방지)
                                                                      box_locate_start=lcfg.enabled and lcfg.on_order_start),
                           check=pcfg, box=bcfg, locate=lcfg, safety=safety, seed_boxes=tuple(seed.get("boxes", ())),
                           recover=rcfg)
        self.runner = ThreadRunner(self.bus.post_fn)    # 계획(3D 배치)은 제어 주기 밖 스레드에서, 결과는 지휘 스레드에서 적용
        self.sys, self.perc, self.planner, self.motion = assemble(
            robot, self.catalog, self.boxes, origin, pickup, self.table_z, cfg, clock=self.clock, bus=self.bus,
            runner=self.runner, recover_complete=recover_complete,
            recover_runner=ThreadRunner(self.bus.post_fn, name="recover") if rcfg.enabled else None)
        self.planner.wall_margin_mm = float((getattr(self, "_cfg", None) or {}).get("plan_wall_margin_mm", 0.0) or 0.0)
        if self.planner.wall_margin_mm > 0:
            self.get_logger().info(f"계획 상자 벽 여유: 사방 {self.planner.wall_margin_mm:.0f} mm")
        gcfg = (getattr(self, "_cfg", None) or {}).get("gripper")
        if gcfg:                                                    # 계획이 robot.yaml 손가락 여유 · 두께를 씀 (12-04: 기본 0 → 매번 밀기)
            from ..planning.bin_packing import GripperSpec
            self.planner.grip = GripperSpec.from_config(gcfg)
            g = self.planner.grip
            self.get_logger().info(f"계획 그리퍼: 손가락 여유 {g.finger_clearance_mm:.0f} mm (안 들어가면 0 · 밀기) · "
                                   f"두께 {g.finger_need_mm:.0f} mm · 놓기 벌림 쥐는 폭 + 틈 맞춰 최대 {g.open_margin_mm:.0f}")
        self.sys.conductor.scene_extras = self._scene_extras       # 보이는 물건 주문: 새로 보인 물건 → 주문에 더해 재계획
        self.perc_stats = {"latency_s": None, "frames": 0, "skipped_old": 0, "overwritten": 0, "feed_max_s": 0.0}
        # 관측 주기 전환 (발표 34쪽, obs_rate.py): 평소 이동은 open_hz, 위험 구간은 closed_hz. robot.yaml obs_rate (기본 끔)
        from ..obs_rate import ObsRate, obs_rate_config_from
        self.obs_rate = ObsRate(obs_rate_config_from((getattr(self, "_cfg", None) or {}).get("obs_rate")),
                                self.sys.monitor.judge.cfg.stale_s)
        if self.obs_rate.cfg.enabled:
            c = self.obs_rate.cfg
            self.get_logger().info(f"관측 주기 전환: 평소 {c.open_hz:g} Hz · 위험 구간 {c.closed_hz:g} Hz "
                                   f"(목표 {c.near_mm:g} mm 안 · 판정 이상 · 확인 단계, 유지 {c.hold_s:g} s)")
        from ..world.render_gpu import frame_render                 # 12-04: 보임 판정 렌더 (numpy 원래 해상도는 물건 수에 비례해 느림)
        self._render, render_name = frame_render()
        self.get_logger().info(f"보임 판정 렌더: {render_name}")
        self._obs_lock = threading.Lock()
        self._obs_next = None                            # 지휘 스레드가 아직 안 넣은 최신 관측 하나 (밀리면 덮음)
        self.vision_on = bool(p("vision", True))                     # 화면용 영상 · 포인트클라우드 (제어에는 안 씀)
        self.vision_image_hz, self.vision_cloud_hz = float(p("vision_image_hz", 5.0)), float(p("vision_cloud_hz", 1.0))
        self._closing = False
        self.look_settle_s = float(p("look_settle_s", 0.6))   # 관찰 자세 도착 뒤 멈춰서 볼 시간 [미정: 실측]
        self._settle_order = None
        if self.world == "real":                         # 검출(YOLO)은 따로 스레드 → 결과만 지휘 스레드로 (post_fn)
            self._last_fed = -1e9
            from ..motion.observe_move import ObserveMover, ObserveMoveConfig
            from .real import workspace_problem
            rr = self.motion.r
            self.motion.mover = ObserveMover(
                self._kin, self.guard, self.bus.post_fn, ObserveMoveConfig.from_config(self._cfg), self.table_z,
                self.poses.latest, self.armed, workspace_problem(self.guard.cfg),
                tip_z_of=lambda q: rr.tip_z_for_tcp(float(q[2])), log=self.get_logger().info,
                pose_t=self.poses.latest_t)                                # 이동 뒤 새로 읽은 자세로 도착 판정
            self.perc.v_still = self.observer.qcfg.v_still_mm_s           # 정지 프레임 기준 (집기 전 확인)
            self.motion.view_pose = self._view_pose_fn()                  # 집기 전 재확인 시점 (물건 xy 를 카메라가 봄)
            self.motion.view_pose_wrist = self._view_pose_wrist_fn()      # 상자 훑기: J6 를 돌린 시점 (12-03)
            self.motion.home_pose = self.observe_posx                     # 다시 찾기 2단: 작업대 전체 관찰 자세
            self.motion.rise_below_mm = self.motion.mover.cfg.clear_mm     # 관찰 이동 출발 높이 검사와 같은 기준
            from ..hw import gripper as _grip_mod                         # [진단 12-02] 느린 두산 호출 알림
            def _slow(m):
                self.get_logger().warn(m)
                self._slow_calls = (self._slow_calls + [m])[-5:]     # 화면 개발자 탭 (지난 보고 뒤)
            _grip_mod.slow_log = _slow
            pl = self.poses.latest_t                                      # 내려가는 중 판정: 로봇 자세 나이
            self.sys.monitor.pose_age = lambda: (None if pl() is None else time.monotonic() - pl())
            # 집기 직전 확인: 접근점에서 멈춘 뒤 찍힌 (느릴 때) 새 관측으로만 내려감
            ex, vs = self.motion.ex, self.observer.qcfg.v_still_mm_s
            import dataclasses
            # 든 채 이동 높이 (12-03 실물: 초코비가 상자 벽에 걸림): 든 물건 바닥 ≥ 가장 높은 상자 벽 + carry_margin_mm
            rc = getattr(self, "_cfg", None) or {}
            walls = [float(bx["wall_top_z_mm"]) for bx in [rc.get("box") or {}, *(rc.get("other_boxes") or {}).values()]
                     if isinstance(bx, dict) and "wall_top_z_mm" in bx]
            carry = (max(walls) - self.table_z + float(p("carry_margin_mm", 40.0))) if walls else 0.0
            self.get_logger().info(f"든 채 이동: 물건 바닥 ≥ 작업대 + {carry:.0f} mm (상자 벽 최고 {max(walls, default=0):.0f})")
            ex.cfg = dataclasses.replace(ex.cfg, precheck=bool(p("precheck", True)),   # SkillConfig 는 frozen
                                         hover_check=self.hover_on, carry_floor_h=carry)
            self.motion.box_cfg = bcfg
            self.motion.locate_cfg, self.motion.safety = lcfg, safety          # 든 채 상자 찾기 (상자 찾기 설계 D-3)
            self.motion.box_log = self.sys.box_log
            ex.fresh = lambda tid, since: self.perc.fresh(tid, since, self.table_z, vs)
            if self.vision_on:
                from sensor_msgs.msg import CompressedImage
                self._CompressedImage = CompressedImage
                self.vimg_pub = self.create_publisher(CompressedImage, "/looping/vision/image/compressed", 2)
                self.vcloud_pub = self.create_publisher(String, "/looping/vision/cloud", 2)
                self._v_next = [0.0, 0.0]
            threading.Thread(target=self._detect_loop, name="packing_looping-detect", daemon=True).start()
        else:
            robot.perception = self.perc
            self.sys.hooks.append(robot.tick)

        # 버스 → ROS
        event_pub = self.event_pub = self.create_publisher(String, "/looping/event", 50)
        self.preview_pub = self.create_publisher(String, "/looping/preview", LATCHED)
        info_pub = self.create_publisher(String, "/looping/info", LATCHED)
        mode_pub = self.create_publisher(String, "/looping/mode", 10)
        self.alert_pub = self.create_publisher(String, "/alert", 10)
        self.say_pub = self.create_publisher(String, "/looping/say", 10)          # 말하기 노드(ros/speaker.py)만 받음
        self.inv_pub = self.create_publisher(String, "/perception/inventory", LATCHED) if self.voice else None
        send = lambda pub: (lambda s: pub.publish(String(data=s)))  # noqa: E731
        for k in UI_EVENTS:
            self.bus.export(k, send(event_pub))
        self.bus.export(MODE_TOPIC, send(mode_pub))
        self.bus.subscribe(Ev.FINISHED, self._on_finished)
        self.bus.subscribe(Ev.PREVIEW, self._on_preview)
        self.bus.subscribe(Ev.PLAN_READY, lambda ev: self._publish_plan(ev.data))   # 재계획도 화면 상자 배치 최신화 (12-02)
        self._plan_sent = None
        self.bus.subscribe(Ev.STAGE, self._on_stage)

        # ROS → 버스
        self.create_subscription(String, order_topic, self.on_order, 10, callback_group=self.io)
        if self.voice and order_topic != "/order":                # 음성 노드 주문 (voice_processing voice_order → /order)
            self.create_subscription(String, "/order", lambda m: self.on_order(m, voice=True), 10, callback_group=self.io)
        self.create_subscription(String, "/voice/command", self.on_command, 10, callback_group=self.io)
        self.create_subscription(String, "/looping/confirm", self.on_confirm, 10, callback_group=self.io)
        self.create_subscription(String, "/looping/safety", self.on_safety, 10, callback_group=self.io)
        self.create_subscription(String, "/looping/resume", self.on_resume, 10, callback_group=self.io)
        self.create_subscription(String, "/looping/pause", lambda m: self.pause("화면 일시 정지"), 10,
                                 callback_group=self.io)
        # 화면 수동 조작 (ros/manual.py): 홈 · 직접교시. 실물에서만 움직임
        self._teach, self._manual_busy = False, ""
        self.manual_home_j = [float(v) for v in p("manual_home_j", [0.0, 0.0, 90.0, 0.0, 90.0, 0.0])]
        self.mode_cli = None
        if self.world == "real":
            from dsr_msgs2.srv import SetRobotMode
            self._SetRobotMode = SetRobotMode
            self.mode_cli = self.create_client(SetRobotMode, f"{self.ns}/dsr_controller2/system/set_robot_mode",
                                               callback_group=self.io)
        self.create_subscription(String, "/looping/manual", self.on_manual, 10, callback_group=self.io)

        info_origin = origin if not isinstance(origin, dict) else self.planner.box_origin
        info_pub.publish(String(data=json.dumps(info_payload(self.world, self.armed, order_topic, info_origin, self.boxes,
                                                             self.products), ensure_ascii=False)))
        self.create_timer(dt, self._tick, callback_group=MutuallyExclusiveCallbackGroup())
        self._tick_max, self._slow_calls = 0.0, []                     # [진단 → 화면] 지휘 주기 최대 · 느린 호출
        if self.world == "real" and bool(p("diag", True)):
            self.diag_pub = self.create_publisher(String, "/looping/diag", 5)   # 화면 개발자 탭 (ros/diag.py)
            self.create_timer(0.5, self._diag, callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(f"packing_looping 준비 (world={self.world}, armed={self.armed}, 주문={order_topic}, "
                               f"상품 {len(self.catalog)}종, 상자 {[b.box_id for b in self.boxes]})")

    # ================================================================ 실물
    def _setup_real(self, config_path: str, model_path: str):
        import os

        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        from ..hw.camera_scan import ScanConfig
        from ..hw.config import load_config
        from ..hw.detector import detect, load_model
        from ..hw.gripper import make_gripper
        from ..hw.reach import ArmModel
        from ..hw.robot import DoosanRobot, RobotSettings, create_dsr_node, setup_dr_init
        from ..hw.vision_refine import CameraIntrinsics, VisionConfig
        from ..hw.wrist_camera import color_to_bgr, image_to_array
        from .real import RealObserver

        from dsr_msgs2.msg import SpeedlStream
        from dsr_msgs2.srv import GetCurrentPosx
        log = self.get_logger().info
        cfg = load_config(config_path or None)
        if self.gripper_mode:
            if self.gripper_mode not in ("virtual", "digital", "modbus"):
                raise ValueError(f"gripper 는 virtual | digital | modbus: {self.gripper_mode!r}")
            cfg["gripper"]["mode"] = self.gripper_mode
        vcfg, scfg = VisionConfig.from_config(cfg), ScanConfig.from_config(cfg)
        self._vcfg, self._scfg, self._cfg = vcfg, scfg, cfg
        self.table_z = vcfg.table_z_mm

        self._SpeedlStream = SpeedlStream
        self.speedl_pub = self.create_publisher(SpeedlStream, f"{self.ns}/dsr_controller2/speedl_stream", 10)
        self.posx_cli = self.create_client(GetCurrentPosx, f"{self.ns}/dsr_controller2/aux_control/get_current_posx",
                                           callback_group=self.io)
        self._posx_req, self._pending = GetCurrentPosx.Request(), 0.0
        self._posx_diag = {"n": 0, "max_s": 0.0, "timeouts": 0}   # [진단] 자세 읽기 응답 시간 (보고마다 초기화)
        self.poses = PoseBuffer()
        # 자세 읽기는 제어 틱과 따로 (틱이 추적기 갱신 · 렌더로 늦어지면 자세 기록에 구멍 → 찍은 순간 자세 없음 'NO POSE')
        self.create_timer(0.02, self._poll_posx, callback_group=MutuallyExclusiveCallbackGroup())
        self.guard = SpeedlGuard(guard_config_from(cfg, self.table_z), self._send_speedl, armed=self.armed)
        cs = cfg["camera_scan"]
        from .real import observe_target
        self.observe_posx = observe_target(cs, vcfg.tcp_to_camera, self.table_z)   # 위치 + 방향 6개 (회전 버리지 않음)
        self._frame_t = None

        model = load_model(os.path.expanduser(model_path or cfg["camera_scan"]["model_path"]), log)
        import numpy as np
        t_w = time.monotonic()
        detect(model, np.zeros((720, 1280, 3), np.uint8), scfg.conf_min)   # 첫 검출은 1 ~ 2 s (GPU 준비) → 시작 때 미리
        log(f"검출 모델 미리 돌림 {time.monotonic() - t_w:.1f} s")
        self.observer = RealObserver(self.poses, lambda bgr: detect(model, bgr, scfg.conf_min), vcfg.tcp_to_camera,
                                     vcfg, scfg, dims_of=lambda n: self.catalog[n].dims if n in self.catalog else None,
                                     alias={k: v for k, v in (cfg.get("perception", {}).get("product_aliases") or {}).items()
                                            if v in self.catalog})   # 검출 이름 → DB 이름 (DB 에 있는 것만)
        self._ci, self._wh = None, None
        from .observe import FramePairer, stamp_sec, stamp_to_mono
        self.pairer = FramePairer(self.observer.qcfg.sync_tol_s)

        def on_info(m):
            self._ci, self._wh = CameraIntrinsics.from_k(m.k), (int(m.width), int(m.height))

        # 12-04 실물: 상자 탐색 중 노드가 프레임을 못 받은 채 회복 안 됨 (원인 단계를 못 가림) → 단계마다 감시 (_camera_watch)
        self._cam = {"color": 0, "depth": 0, "pairs": 0, "t_color": None, "t_depth": None, "t_pair": None,
                     "state": "", "t_reset": 0.0, "prev": (0, 0, 0)}
        self._det_t0 = None                              # 검출 스레드가 지금 프레임 하나를 처리하기 시작한 시각

        def on_frame_pair(pr):
            """짝이 된 (컬러, 깊이). 찍은 시각 = 깊이 header.stamp (ROS 시간) → monotonic."""
            self.perc_stats["unpaired"] = self.pairer.unpaired
            if pr is None or self._ci is None:
                return
            self._cam["pairs"] += 1
            self._cam["t_pair"] = time.monotonic()
            color, depth, ds, dcd = pr
            mono = time.monotonic()
            ros_now = self.get_clock().now().nanoseconds * 1e-9
            t_cap = stamp_to_mono(ds, ros_now, mono) if ds > 0 else mono      # stamp 가 비면 받은 시각 (진단에 남음)
            self._frame_t = mono
            self.observer.on_frame(t_cap, color_to_bgr(color), image_to_array(depth), self._ci, t_recv=mono, dt_cd_s=dcd)

        def on_color(m):
            self._cam["color"] += 1
            self._cam["t_color"] = time.monotonic()
            on_frame_pair(self.pairer.add_color(stamp_sec(m.header.stamp), m))

        def on_depth(m):
            self._cam["depth"] += 1
            self._cam["t_depth"] = time.monotonic()
            on_frame_pair(self.pairer.add_depth(stamp_sec(m.header.stamp), m))

        v = cfg["vision"]
        self.create_subscription(CameraInfo, v["info_topic"], on_info, qos_profile_sensor_data, callback_group=self.io)
        self.create_subscription(Image, cfg["camera_scan"]["color_topic"], on_color, qos_profile_sensor_data,
                                 callback_group=self.io)
        self.create_subscription(Image, v["depth_topic"], on_depth, qos_profile_sensor_data, callback_group=self.io)
        # 두산 함수: 관찰 자세 movejx · ikin · fkin (늘) + 실제 그리퍼 (virtual 아니면). DR_init 뒤에만 import
        import threading as _th
        from .real import DsrKin, locked_functions
        setup_dr_init(cfg["robot"]["id"], cfg["robot"]["model"])
        dsr_node = create_dsr_node("packing_looping_dsr", self.ns.strip("/"))
        doosan = DoosanRobot(dsr_node, RobotSettings.from_config(cfg), log)
        doosan.wait_for_services()                        # bringup 이 늦게 떠도 (DSR_ROBOT2 는 준비 확인 없이 보내 멈춤)
        self._dsr_lock = _th.Lock()                       # DSR_ROBOT2 한 노드: 그리퍼 스레드 · 관찰 이동 스레드가 번갈아
        self._kin = DsrKin(doosan, self._dsr_lock)
        dsr = None if cfg["gripper"]["mode"] == "virtual" else locked_functions(doosan.gripper_functions(), self._dsr_lock)
        gripper = make_gripper(cfg, dsr, log)
        gripper.setup()
        g = self.guard.cfg
        log(f"실물 준비: 작업대 {self.table_z} mm, armed={self.armed}, 그리퍼 {cfg['gripper']['mode']}, "
            f"작업 공간 x {g.box[0]:.0f}~{g.box[1]:.0f} y {g.box[2]:.0f}~{g.box[3]:.0f} · 도달 {g.reach}")
        return RosRobot(self.poses, self.guard, gripper, GripSpec.from_config(cfg), log, arm=ArmModel.from_config(cfg))

    def _send_speedl(self, v, acc, t):
        self.speedl_pub.publish(self._SpeedlStream(vel=[float(x) for x in v], acc=[float(a) for a in acc],
                                                   time=float(t)))

    def _view_pose_fn(self):
        """집기 전 재확인 시점: 카메라 광축이 물건 xy 를 지나는 TCP posx. k = 0 기본 손목, 1.. 대안 손목 (다른 시점).
        robot.yaml camera_scan.check_view {tcp_z, wrist_deg, alt_wrist_deg: [..]} (없으면 관찰 자세 높이 · 손목 A − C).
        도달 · 관절 한계 · 경로 높이는 ObserveMover 가 움직이기 전에 검사 (안 되면 그 시점은 '못 감')."""
        from ..motion.observe_move import tcp_for_camera_view
        cv = self._cfg["camera_scan"].get("check_view") or {}
        op = self.observe_posx
        if not cv and op is None:
            return None
        tcp_z = float(cv.get("tcp_z", op[2] if op is not None else 300.0))
        w0 = float(cv.get("wrist_deg", (op[3] - op[5]) if op is not None else 180.0))
        wrists = [w0] + [w0 + float(d) for d in cv.get("alt_wrist_deg", [90.0])]
        wrists = [(w + 180.0) % 360.0 - 180.0 for w in wrists]
        T, z = self._vcfg.tcp_to_camera, self.table_z

        def view_pose(xy, k):
            return tcp_for_camera_view(xy, tcp_z, wrists[k], T, z) if 0 <= k < len(wrists) else None
        return view_pose

    def _view_pose_wrist_fn(self):
        """상자 훑기 시점: 카메라 광축이 xy 를 지나는 TCP posx, 관찰 손목 각도에 dw (deg) 를 더한 J6.
        높이 · 기본 손목은 _view_pose_fn 과 같음 (check_view → 관찰 자세)."""
        from ..motion.observe_move import tcp_for_camera_view
        cv = self._cfg["camera_scan"].get("check_view") or {}
        op = self.observe_posx
        if not cv and op is None:
            return None
        tcp_z = float(cv.get("tcp_z", op[2] if op is not None else 300.0))
        w0 = float(cv.get("wrist_deg", (op[3] - op[5]) if op is not None else 180.0))
        T, z = self._vcfg.tcp_to_camera, self.table_z

        def view_pose_wrist(xy, dw):
            return tcp_for_camera_view(xy, tcp_z, (w0 + float(dw) + 180.0) % 360.0 - 180.0, T, z)
        return view_pose_wrist

    def _poll_posx(self):
        """자세 읽기 전용 타이머 (50 Hz). 답이 0.5 s 넘게 안 오면 묶인 요청으로 보고 다시 보낸다."""
        t0 = time.monotonic()
        if (self._pending and t0 - self._pending < 0.5) or not self.posx_cli.service_is_ready():
            return
        if self._pending:
            self._posx_diag["timeouts"] += 1               # [진단] 0.5 s 넘게 답이 없어 다시 보냄
        self._pending = t0

        def done(f, t0=t0):
            lat = time.monotonic() - t0                     # [진단] 요청 → 응답
            dg = self._posx_diag
            dg["n"] += 1
            dg["max_s"] = max(dg["max_s"], lat)
            if self._pending == t0:
                self._pending = 0.0
            try:
                r = f.result()
                if r.success:
                    self.poses.add((t0 + time.monotonic()) / 2.0, list(r.task_pos_info[0].data)[:6])
            except Exception as e:      # 서비스 오류는 다음 틱에 다시
                self.get_logger().warn(f"get_current_posx 실패: {e}", throttle_duration_sec=5.0)
        self.posx_cli.call_async(self._posx_req).add_done_callback(done)

    def _detect_loop(self) -> None:
        """검출 스레드: 가장 새 프레임 하나만 (RealObserver 는 최신 프레임 칸 하나 — 밀린 프레임은 덮여 버려짐).
        추적기 갱신은 지휘 스레드에서 (추적기는 스레드 안전하지 않음). 장면 시각 = 프레임 받은 시각 (처리 지연 포함 나이)."""
        while not self._closing:
            if self.obs_rate.cfg.enabled:                # 관측 주기 전환: 평소엔 쉬고, 위험 구간이면 바로 (주기 다시 판단하며 기다림)
                self._obs_rate_step()
                if self.obs_rate.wait_s(time.monotonic()) > 0.0:
                    time.sleep(0.01)
                    continue
            try:
                self._det_t0 = t_det = time.monotonic()
                obs = self.observer()
                if obs is not None and self.obs_rate.cfg.enabled:
                    self.obs_rate.mark(t_det)            # 새 프레임을 실제로 검출했을 때만 셈 (프레임 없음은 바로 다시)
            except Exception as e:                       # 검출 오류: 관측 없음 → 감시가 관측 공백으로 멈춤
                self.get_logger().warn(f"검출 오류: {e}", throttle_duration_sec=5.0)
                obs = None
            finally:
                self._det_t0 = None
            if obs is None or self._ci is None:
                if obs is None and self.observer.viz is not None:
                    self._publish_vision()               # 자세를 못 읽어도 영상 · 검출은 화면에
                time.sleep(0.005)
                continue
            t_cap = obs.t_cap                            # 찍은 시각 (monotonic, header.stamp 기준)
            self.perc_stats["latency_s"] = round(time.monotonic() - t_cap, 3)
            with self._obs_lock:                         # 12-02 실물: 관측마다 줄에 넣어 지휘 스레드가 못 따라가 17 s 밀림
                waiting = self._obs_next is not None     #   → 최신 하나만 남기고, 줄에는 한 번만 넣음
                self._obs_next = (obs, t_cap)
                if waiting:
                    self.perc_stats["overwritten"] += 1
            if not waiting:
                self.bus.post_fn(self._feed_latest)
            self._publish_vision()

    def _obs_rate_step(self) -> None:
        """검출 스레드에서: 지휘 단계 · 감시 판정 · 손끝 ~ 목표 거리 · 카메라 못 보는 구간을 읽어 주기를 정함.
        읽기만 함 (진단 타이머도 같은 값을 읽음). 읽다 실패하면 위험 구간으로 봄 (자주 보기 = 지금과 같은 쪽)."""
        now = time.monotonic()
        try:
            mon, cond, ex = self.sys.monitor, self.sys.conductor, self.motion.ex
            goal, tip = ex.goal, self.motion.r.tcp()
            dist = None if goal is None else float(sum((a - b) ** 2 for a, b in zip(goal[:3], tip[:3])) ** 0.5)
            blind = bool(mon.camera_blind()) if mon.camera_blind is not None else False
            self.obs_rate.decide(now, cond.stage, mon.last.mode if mon.last is not None else None, dist, blind)
        except Exception:
            from ..contracts import Mode, Stage
            self.obs_rate.decide(now, Stage.PAUSED, Mode.PAUSE_AND_OBSERVE, None, True)

    def _feed_latest(self) -> None:
        """지휘 스레드: 기다리던 최신 관측 하나를 추적기에 넣음 (걸린 시간은 [관측진단] 에)."""
        with self._obs_lock:
            item, self._obs_next = self._obs_next, None
        if item is None:
            return
        t0 = time.monotonic()
        self._feed_real(*item)
        dt_feed = time.monotonic() - t0
        self.perc_stats["feed_max_s"] = max(self.perc_stats["feed_max_s"], dt_feed)
        self.perc_stats["feed_max_ui_s"] = max(self.perc_stats.get("feed_max_ui_s", 0.0), dt_feed)   # 화면용 (따로 초기화)

    def _publish_vision(self) -> None:
        """검출 스레드에서: 검출을 그린 영상 (vision_image_hz) · BASE 포인트클라우드 (vision_cloud_hz). 실패해도 제어와 무관."""
        if not self.vision_on or self.observer.viz is None:
            return
        now = time.monotonic()
        t, bgr, depth, ci, posx, raw = self.observer.viz
        try:
            if now >= self._v_next[0]:
                self._v_next[0] = now + 1.0 / max(self.vision_image_hz, 0.1)
                from ..vision.overlay import draw, encode_jpeg
                n_tr = len(self.perc.tk.tracks) if hasattr(self.perc, "tk") else 0
                head = (f"{len(raw)} det / tracks {n_tr} / lat {self.perc_stats['latency_s']} s"
                        + ("" if posx is not None else " / NO POSE"))
                img = draw(bgr, raw, self._scfg.conf_min, self._scfg.edge_margin_px, self.observer.alias, head)
                m = self._CompressedImage(format="jpeg", data=encode_jpeg(img))
                m.header.frame_id = "wrist_camera"
                self.vimg_pub.publish(m)
            if posx is not None and depth is not None and now >= self._v_next[1]:
                self._v_next[1] = now + 1.0 / max(self.vision_cloud_hz, 0.1)
                from ..vision.cloud import pack, scene_cloud
                from ..vision.overlay import status_of
                pts, col, lab = scene_cloud(depth, bgr, ci, posx, self._vcfg, raw)
                labels = [{"name": self.observer.alias.get(d.class_name, d.class_name), "conf": round(d.confidence, 2),
                           "ok": status_of(d, bgr.shape, self._scfg.conf_min, self._scfg.edge_margin_px)[0]}
                          for d in raw]
                self.vcloud_pub.publish(String(data=json.dumps(pack(t - self.t0, pts, col, lab, labels, self.table_z,
                                                                    posx))))
        except Exception as e:                           # 화면용이라 오류는 경고만
            self.get_logger().warn(f"화면용 영상 · 클라우드 실패: {e!r}", throttle_duration_sec=10.0)

    def _feed_real(self, obs, t_cap: float) -> None:
        """지휘 스레드. 장면 시각 = 찍은 시각 (검출 끝난 시각 아님) → 검출이 오래 걸리면 장면이 그만큼 오래된 것."""
        from .observe import feed_observation, pack_intrinsics
        if t_cap <= self._last_fed:                       # 순서가 뒤바뀐 옛 결과는 넣지 않음
            self.perc_stats["skipped_old"] += 1
            return
        self._last_fed = t_cap
        r = feed_observation(self.perc, obs, pack_intrinsics(self._ci, *self._wh), self.table_z, t_cap - self.t0,
                             self._scfg.edge_margin_px, self.observer.qcfg, render=self._render)
        self.perc_stats["frames"] += 1
        self.perc_stats[r] = self.perc_stats.get(r, 0) + 1
        self.perc_stats["last"] = obs.diag()
        if r == "skipped":
            self.get_logger().info(f"프레임 안 씀: {', '.join(obs.reasons)}", throttle_duration_sec=5.0)

    # ================================================================ 주기 (지휘 스레드)
    def _camera_watch(self) -> None:
        """카메라 → 짝 → 검출 단계 감시 (12-04 실물: 받음 0 이 2분 넘게 이어졌는데 어느 단계인지 몰랐음).
        원본이 안 옴 · 원본은 오는데 짝이 없음(→ 짝 버퍼 비움, 시각 차는 짝짓기가 스스로 배움) · 검출이 안 끝남 을 가려
        바뀔 때 한 번 경고 + 화면 알림. 실물에서만."""
        c = getattr(self, "_cam", None)
        if c is None:
            return
        now = time.monotonic()
        age = lambda k: None if c[k] is None else now - c[k]          # noqa: E731
        raw = [a for a in (age("t_color"), age("t_depth")) if a is not None]
        raw_age = max(raw) if len(raw) == 2 else None
        pair_age, det = age("t_pair"), (None if self._det_t0 is None else now - self._det_t0)
        state, text = "", ""
        if raw_age is None or raw_age > 2.0:
            state = "raw"
            which = "컬러" if (age("t_color") or 99) > 2.0 else "깊이"
            text = (f"카메라 {which} 영상이 안 옴" + (f" ({raw_age:.0f} s)" if raw_age else "") +
                    " — realsense 노드 · USB 연결 확인")
        elif pair_age is None or pair_age > 1.5:
            state = "pair"
            text = (f"컬러 · 깊이 영상은 오는데 짝이 안 맞음 (마지막 시각 차 {self.pairer.last_dt or 0:.3f} s, "
                    f"보정 {self.pairer.offset:.3f} s) → 짝 버퍼 비움")
            if now - c["t_reset"] > 2.0:
                c["t_reset"] = now
                self.pairer.reset()
        elif det is not None and det > 3.0:
            state = "detect"
            text = f"검출이 {det:.0f} s 째 안 끝남 — GPU (다른 학습 · 시뮬) · 검출 모델 확인"
        if state != c["state"]:
            if state:
                self.get_logger().warn(f"[카메라 감시] {text}")
                if c["state"] == "" and self.world == "real":
                    self.alert(self.sys.conductor.order_id or "", "CAMERA_STALL", text, "camera")
            elif c["state"]:
                self.get_logger().info(f"[카메라 감시] 다시 정상 (끊겼던 단계: {c['state']})")
            c["state"] = state

    def _diag_perc(self) -> None:
        """[진단 12-02] 관측이 장면에 안 들어감 (관측 공백 · 집기 직전 새 관측 없음) 원인 가리기.
        2 s 마다 늘 한 줄 ([관측진단] 으로 grep): 그동안 받은 결과 수 · 넣은 수(good/fast) · 버린 수(skipped · 옛 순서) ·
        마지막 버린 이유 · 장면 나이 · 마지막으로 넣은 찍은 시각이 지금보다 얼마나 앞/뒤인지 · 자세 버퍼 범위."""
        now = time.monotonic()
        if now < getattr(self, "_pd_next", 0.0):
            return
        self._pd_next = now + 2.0
        st = self.perc_stats
        cur = {k: st.get(k, 0) for k in ("frames", "good", "fast", "skipped", "skipped_old", "overwritten")}
        prev = getattr(self, "_pd_prev", {k: 0 for k in cur})
        self._pd_prev = dict(cur)
        feed_max, st["feed_max_s"] = st["feed_max_s"], 0.0
        d = {k: cur[k] - prev.get(k, 0) for k in cur}
        last = st.get("last") or {}
        why = last.get("reasons") if isinstance(last, dict) else None
        sc_t = getattr(self.perc, "t", None)
        sc_age = None if sc_t is None else round(self.clock() - sc_t, 2)
        pb = self.poses
        span = (round(now - pb.t[0], 2), round(now - pb.t[-1], 3)) if getattr(pb, "t", None) else None
        cam = getattr(self, "_cam", None)
        if cam is not None:
            cur3 = (cam["color"], cam["depth"], cam["pairs"])
            d3 = tuple(a - b for a, b in zip(cur3, cam["prev"]))
            cam["prev"] = cur3
            det = None if self._det_t0 is None else round(now - self._det_t0, 1)
            cam_txt = (f" | 원본 컬러 {d3[0]} 깊이 {d3[1]} 짝 {d3[2]} (시각 차 {self.pairer.last_dt} 보정 "
                       f"{self.pairer.offset:.3f}) · 검출 중 {det} s")
        else:
            cam_txt = ""
        self.get_logger().info(
            f"[관측진단] 2s: 받음 {d['frames'] + d['skipped_old']} · good {d['good']} fast {d['fast']} "
            f"skipped {d['skipped']} 옛순서 {d['skipped_old']} 밀려서덮음 {d['overwritten']} "
            f"넣기최대 {feed_max * 1000:.0f}ms | 마지막 프레임 이유 {why} | 장면 나이 {sc_age} s | "
            f"마지막 넣은 찍은시각-지금 {round(self._last_fed - now, 3)} s | 처리지연 {st.get('latency_s')} s | "
            f"자세 버퍼 (가장 옛 · 가장 새 나이) {span} | 뺀 검출 {getattr(self.observer, 'notes', None) or []}{cam_txt}")

    def _publish_diag(self) -> None:
        """[진단 → 화면] 0.5 s 마다 `/looping/diag` (ros/diag.py). 이미 잰 값을 읽기만 한다 (다른 스레드 값은 대략값)."""
        from .diag import perc_delta, snapshot
        now = time.monotonic()
        st = self.perc_stats
        cur = {k: st.get(k, 0) for k in ("frames", "skipped_old", "overwritten")}
        feed_max, st["feed_max_ui_s"] = st.get("feed_max_ui_s", 0.0), 0.0
        prev, self._dg_prev = getattr(self, "_dg_prev", {}), dict(cur)
        sc_t = getattr(self.perc, "t", None)
        lt = self.poses.latest_t()
        mon, cond, chk = self.sys.monitor, self.sys.conductor, self.sys.check
        v = mon.last
        step = cond._current() if hasattr(cond, "_current") else None
        m, g = self.motion, self.guard
        ex, r = m.ex, m.r
        goal = ex.goal
        tip = r.tcp()
        vin, vout = (g.last_in, g.last) if g is not None else ([None] * 6, [None] * 6)
        gp = getattr(r, "diag_poll", {})
        perc = {**perc_delta(cur, prev),
                "scene_age_s": None if sc_t is None else self.clock() - sc_t,
                "latency_s": st.get("latency_s"), "feed_max_ms": feed_max * 1000.0,
                "excluded": list(getattr(self.observer, "notes", None) or []),
                "tracks": len(self.perc.tk.tracks) if hasattr(self.perc, "tk") else None,
                "obs_rate": {"mode": self.obs_rate.state.mode, "hz": self.obs_rate.state.rate_hz,
                             "why": self.obs_rate.state.reason, "n": dict(self.obs_rate.counts)}}
        judge = {"stage": cond.stage.value, "mode": v.mode.value if v is not None else None,
                 "reason": v.reason if v is not None else None,
                 "pose_age_s": None if lt is None else now - lt, "descending": mon.ctx.descending}
        plan = {"version": getattr(cond.plan, "version", None) if cond.plan is not None else None,
                "item": getattr(step, "item_id", None), "looks_order": getattr(chk, "looks_order", None),
                "looks_item": dict(getattr(chk, "looks_item", {}) or {}),
                "unconfirmed": list(getattr(cond, "unconfirmed", {}) or {})}
        motion = {"skill": ex.cur.kind if ex.cur else None, "seg": ex.seg or None,
                  "goal": None if goal is None else list(goal), "tip": list(tip),
                  "dist": None if goal is None else float(sum((a - b) ** 2 for a, b in zip(goal, tip)) ** 0.5),
                  "v_req": list(vin[:3]), "v_sent": list(vout[:3]),
                  "n_ceil": getattr(g, "n_ceil", None), "n_box": getattr(g, "n_box", None),
                  "owner": getattr(g, "owner", None), "stopped": getattr(g, "stopped", None),
                  "grip_busy": r.gripper_busy() if hasattr(r, "gripper_busy") else None,
                  "holding": getattr(r, "holding", None), "width": getattr(r, "width", None),
                  "grip_read_ms": (gp.get("last_s") or 0.0) * 1000.0,
                  "teach": bool(getattr(self, "_teach", False))}
        loop = {"tick_max_ms": self._tick_max * 1000.0, "slow_calls": list(self._slow_calls)}
        self._tick_max, self._slow_calls = 0.0, []
        snap = snapshot(time.time(), perc, judge, plan, motion, loop)
        self.diag_pub.publish(String(data=json.dumps(snap, ensure_ascii=False)))

    def _diag(self):
        """[진단 12-02] 집은 뒤 위로 넘쳐 올라가 멈춤 원인 가리기: 실행기 단계 · 목표 · 실행기가 본 손끝 높이 ·
        자세 나이 · 자세 읽기 응답 시간 · 실행기 요청 속도 vs 감시가 보낸 속도 · 높이 상한 개입 · 그리퍼 읽기 시간.
        단계 실행 중이거나 관찰 이동 중일 때만 0.5 s 마다 한 줄 ([진단] 으로 grep). 끄기: diag:=false.
        읽기만 한다 (값을 바꾸지 않음). 다른 스레드 값은 대략값."""
        import numpy as np
        m = self.motion
        ex, g = m.ex, self.guard
        active = m.step_ is not None or getattr(m, "look_", None) is not None
        self._diag_perc()
        try:
            self._publish_diag()
        except Exception as e:                                  # 화면용이라 제어를 막지 않음
            self.get_logger().warn(f"[진단] 화면 보내기 실패: {e!r}", throttle_duration_sec=10.0)
        pd = self._posx_diag
        if not active:
            pd["n"], pd["max_s"], pd["timeouts"] = 0, 0.0, 0
            return
        try:
            r = m.r
            now = time.monotonic()
            lt = self.poses.latest_t()
            age = (now - lt) if lt is not None else float("nan")
            tip = r.tcp()
            goal = ex.goal if ex.goal is not None else [float("nan")] * 3
            d = float(np.linalg.norm(np.asarray(goal, float) - tip)) if ex.goal is not None else float("nan")
            ceil_tip = r.tip_ceiling(float(goal[0]), float(goal[1])) if ex.goal is not None else float("nan")
            gp = getattr(r, "diag_poll", {})
            vin, vout = g.last_in, g.last
            self.get_logger().info(
                f"[진단] {ex.cur.kind if ex.cur else '-'}/{ex.seg or '-'} 든것={ex.held} "
                f"목표 손끝 ({goal[0]:.0f},{goal[1]:.0f},{goal[2]:.1f}) 손끝 ({tip[0]:.0f},{tip[1]:.0f},{tip[2]:.1f}) "
                f"남은 {d:.1f} 실행기한도 {ceil_tip:.1f} | TCP z {r.posx()[2]:.1f} 폭(보정) {r.width:.1f} | "
                f"자세 나이 {age * 1e3:.0f}ms 응답 최대 {pd['max_s'] * 1e3:.0f}ms {pd['n']}개 재요청 {pd['timeouts']} | "
                f"요청 vz {vin[2]:.0f} 보냄 vz {vout[2]:.0f} wz {vout[5]:.0f} 상한개입 {g.n_ceil} 상자개입 {g.n_box} "
                f"제어권 {g.owner} 정지 {g.stopped} | 그리퍼 바쁨 {r.gripper_busy()} 잡음 {r.holding} "
                f"읽기 {gp.get('last_s', 0) * 1e3:.0f}/{gp.get('max_s', 0) * 1e3:.0f}ms 비트 {gp.get('det')} 폭 {gp.get('w')}")
        except Exception as e:                                  # 진단이 제어를 막지 않게
            self.get_logger().warn(f"[진단] 기록 실패: {e!r}", throttle_duration_sec=5.0)
        pd["n"], pd["max_s"], pd["timeouts"] = 0, 0.0, 0

    def _tick(self):
        t0 = time.monotonic()
        self.bus.pump()
        t1 = time.monotonic()
        if self.guard is not None:
            self.guard.tick()
            if t0 >= getattr(self, "_cw_next", 0.0):          # 실물: 카메라 → 짝 → 검출 단계 감시 (0.5 s)
                self._cw_next = t0 + 0.5
                self._camera_watch()
            dl = getattr(self, "_look_deadline", None)
            if dl is not None and self.clock() > dl:
                self.motion.cancel_look("60 초 안에 도착 못 함")
            so = getattr(self, "_settle_order", None)
            if so is not None and self.clock() >= so[0]:
                self._settle_order = None
                if so[2]:
                    self.bus.post(Ev.ORDER, {"items": so[2]}, so[1])
                else:                                       # 보이는 물건 주문: 멈춘 자리에서 세기 시작
                    self._start_scene_count(so[1])
        sr = self._scene_resume
        if sr is not None and self.clock() >= sr[0]:
            self._scene_resume = None
            if not sr[2]:
                self._scene_looks = self.scene_edge_looks       # 못 갔으면 더 보러 가지 않고 이 자리에서 다시 셈
            self._start_scene_count(sr[1], again=True)
        self._scene_tick()
        self._publish_inventory()
        t2 = time.monotonic()
        self.sys.tick()
        t3 = time.monotonic()
        self._tick_max = max(self._tick_max, t3 - t0)
        if t3 - t0 > 0.2:                                  # [진단 12-02] 1 s 멈춤: 어느 부분이 오래 걸렸나
            self.get_logger().warn(f"[느린주기] {t3 - t0:.2f} s (버스 {t1 - t0:.2f} · 안전 {t2 - t1:.2f} · "
                                   f"작업 {t3 - t2:.2f})", throttle_duration_sec=1.0)

    # ================================================================ ROS 입력 (콜백 스레드 → post 만)
    def on_order(self, msg: String, voice: bool = False):
        try:
            oid, names = order_names(msg.data, self.products)
        except Exception as e:
            return self.alert("", "BAD_ORDER", f"주문을 읽지 못했습니다: {e}", "plan_failed")
        if self._scene_count is not None or self._scene_look is not None or self._scene_resume is not None:
            return self.alert(oid, "ORDER_BUSY", "작업대 물건을 세는 중입니다.", "order_busy")
        stage = self.sys.conductor.stage
        if self._teach or self._manual_busy:
            return self.alert(oid, "ORDER_BUSY", "직접교시 · 수동 조작 중이라 주문을 받지 않습니다.", "order_busy")
        if stage not in (Stage.READY, *TERMINAL):
            return self.alert(oid, "ORDER_BUSY", "지금 다른 주문을 처리 중입니다.", "order_busy")
        if self.world == "real":
            why = self.real_not_ready()
            if why:
                return self.alert(oid, "NOT_READY", f"실물 준비 안 됨: {why}", "plan_failed")
        held = self._leftover_held()
        if held:
            return self.alert(oid, "ORDER_BUSY", f"지난 주문의 {held} 을(를) 아직 든 채입니다 — 물건을 손으로 받친 뒤 "
                              "개발자 탭 '그리퍼 열기'를 누르고 다시 주문하세요.", "order_busy")
        if self.guard is not None:
            self.guard.resume()
        if voice:
            self._auto_confirm = {oid}                    # 음성 주문: 계획 미리 보기에서 바로 확인 (사용자 12-02 A)
        if self.world == "real" and self.look_before_order and self.observe_posx is not None:
            self.bus.post_fn(lambda: self._look_then_order(oid, names))   # 관찰 이동은 지휘 스레드에서
            return
        if not names:                                     # 물건 목록이 빔 = 작업대에 보이는 물건 전부
            return self.bus.post_fn(lambda: self._start_scene_count(oid))
        self.bus.post(Ev.ORDER, {"items": names}, oid)

    # ---------------------------------------------------------------- 보이는 물건 주문 (scene_order.py)
    def _start_scene_count(self, oid: str, again: bool = False) -> None:
        """멈춘 자리에서 count_s 동안 본 뒤 센다. 기준 시각은 추적기 시각(perc.t) — 그 뒤 실제 검출만 셈.
        again=True: 가장자리를 보러 간 뒤 다시 세기 (앞에서 센 트랙은 _scene_acc 에 남겨 합침)."""
        if not again:
            self._scene_acc, self._scene_looks = {}, 0
        self._scene_count = (self.perc.t if self.perc.t is not None else -1e9, oid,
                             self.clock() + self.scene_cfg.count_s, self.perc.n_feed, self.clock() + self.scene_cfg.max_s)
        self.get_logger().info(f"보이는 물건 세는 중 ({self.scene_cfg.count_s:.1f} s)")

    def _scene_tick(self) -> None:
        sc = self._scene_count
        if sc is None or self.clock() < sc[2]:
            return
        since, oid, _, n0, t_max = sc
        frames = self.perc.n_feed - n0
        if frames < self.scene_cfg.min_frames and self.clock() < t_max:
            return                                          # 새 프레임이 모자람 (자세 끊김 · 빠른 이동) → 더 기다림
        self._scene_count = None
        from ..scene_order import describe
        if self.perc.t is None or self.perc.t <= since or frames < self.scene_cfg.min_frames:
            self._auto_confirm.discard(oid)
            return self.alert(oid, "NOT_READY", f"작업대를 본 새 영상이 부족합니다 ({frames}장) — 카메라 · 로봇 자세 확인",
                              "plan_failed")
        from ..scene_order import counted_tracks, split_counts
        self._scene_acc.update(counted_tracks(self.perc.tk.tracks.values(), self.pickup, since, self.scene_cfg))
        if self._scene_edge_look(oid, since):                # 12-04: 화면 가장자리에 걸려 빠진 물건 → 그쪽을 보고 다시 셈
            return
        got, unknown = split_counts(self._scene_acc, self._known_products())
        self._scene_acc = {}
        if unknown:
            self.get_logger().warn(f"보이는 물건 중 상품 정보 없음 (빼고 주문): {unknown}")
        if not got:
            self._auto_confirm.discard(oid)
            return self.alert(oid, "NO_ITEMS", "작업대에서 주문할 물건을 찾지 못했습니다.", "plan_failed")
        self.say(f"보이는 물건, {describe(got)}. 포장을 시작합니다.")
        self.get_logger().info(f"보이는 물건 주문 {oid}: {got}")
        self.bus.post(Ev.ORDER, {"items": got, "scene": True}, oid)

    def _known_products(self) -> set:
        return set(self.products) | {p.product_name for p in self.products.values()}

    def _scene_edge_look(self, oid: str, since: float) -> bool:
        """처음 셀 때: 세는 동안 가장자리 · 점수 낮음으로 빠진 검출 중 이미 센 같은 상품 근처가 아닌 것이 있으면 그쪽을
        카메라 가운데로 보고 다시 센다 (scene_edge_looks 번까지). 보러 갔으면 True."""
        cands_fn = getattr(self.perc, "edge_candidates", None)
        look = getattr(self.motion, "look_at", None)
        if self.world != "real" or cands_fn is None or look is None or self._scene_looks >= self.scene_edge_looks:
            return False
        cands = cands_fn({p: 99 for p in self._known_products()}, since)
        if not cands:
            return False
        product, x, y = cands[0]
        self._scene_looks += 1
        self._scene_look = oid
        self.get_logger().info(f"보이는 물건: 가장자리에 걸린 {product} 보러 감 ({x:.0f}, {y:.0f}) "
                               f"{self._scene_looks}/{self.scene_edge_looks} — 센 것 {len(self._scene_acc)}개 유지")

        def done(ok, why):
            self._look_deadline = None
            if self._scene_look != oid:                       # 취소 · 정지
                return
            self._scene_look = None
            if not ok:
                self.get_logger().warn(f"가장자리 보러 가기 실패 ({why}) → 지금까지 센 것으로 주문")
                t_go = self.clock()
            else:
                t_go = self.clock() + self.look_settle_s
            self._scene_resume = (t_go, oid, ok)
        self._look_deadline = self.clock() + 60.0
        look((x, y), 0, done)
        return True

    def _table_counts(self, since: float):
        from ..scene_order import count_visible
        return count_visible(self.perc.tk.tracks.values(), self.pickup, since, set(self.products) |
                             {p.product_name for p in self.products.values()}, self.scene_cfg)

    def _scene_extras(self, need: dict) -> dict:
        """지휘가 재관측 때 부름 (지휘 스레드): 작업대에 주문보다 더 보이는 물건 (사용자 12-02 ③)."""
        from ..scene_order import extra_items
        if self.perc.t is None:
            return {}
        got, _ = self._table_counts(self.perc.t - self.scene_cfg.recent_s)
        extra = extra_items(got, need)
        if extra:
            self.get_logger().info(f"보이는 물건 주문: 작업대 {got} · 남은 주문 {need} → 더함 {extra}")
        return extra

    def _publish_inventory(self) -> None:
        """음성 노드 수량 확인용 /perception/inventory {한글 이름: 개수} — 쉴 때만, 1 s 마다 (바뀌었거나 5 s 지났으면)."""
        if self.inv_pub is None or self.perc.t is None:
            return
        now = self.clock()
        if now < self._inv_t + 1.0 or self.sys.conductor.stage not in (Stage.READY, *TERMINAL):
            return
        from ..scene_order import count_visible, inventory
        got, _ = count_visible(self.perc.tk.tracks.values(), self.pickup, self.perc.t - 2.0,
                               set(self.products) | {p.product_name for p in self.products.values()}, self.scene_cfg)
        inv = inventory(got)
        if inv != self._inv_last or now >= self._inv_t + 5.0:
            self.inv_pub.publish(String(data=json.dumps(inv, ensure_ascii=False)))
            self._inv_last = inv
        self._inv_t = now

    def say(self, text: str) -> None:
        self.get_logger().info(f"[말] {text}")
        self.say_pub.publish(String(data=text))

    # ---------------------------------------------------------------- 실물 준비 · 관찰 자세
    def real_not_ready(self) -> str:
        if self.poses.latest() is None or time.monotonic() - (self.poses.latest_t() or -1e9) > 1.0:
            return "로봇 자세(get_current_posx)를 1 초 넘게 못 읽음 — bringup 확인"
        if self._frame_t is None or time.monotonic() - self._frame_t > 1.0:
            return "손목 카메라 영상이 1 초 넘게 없음 — realsense 확인"
        if self.sys.motion.gate.safety_latched:
            return "안전 정지 걸림 — 해제 후 다시"
        return ""

    def _look_then_order(self, oid: str, names: dict) -> None:
        """주문 전에 관찰 자세 전체(위치 + 손목 방향)로 movejx (motion/observe_move.py). 도착 + 멈춘 뒤 프레임이
        settle 되면 ORDER. 검사(작업 공간 · ikin/fkin · 관절 한계 · 경로 높이)가 안 되면 움직이지 않고 이유를 알림.
        armed:=false 는 검사만 하고 지금 자리에서 봄."""
        tgt = self.observe_posx
        t_end = self.clock() + 60.0

        def done(ok, why):
            self._look_deadline = None
            if not ok:
                return self.alert(oid, "LOOK_FAILED", f"관찰 자세로 못 감 ({why}). 다시 주문해 주세요.", "plan_failed")
            self.get_logger().info(f"관찰 자세: {why} → {self.look_settle_s:.1f} s 멈춰서 본 뒤 주문 시작")
            t_go = self.clock() + self.look_settle_s
            self._settle_order = (t_go, oid, names)       # _tick 에서: 멈춘 뒤 프레임이 들어오면 ORDER
        self._look_deadline = t_end
        self.get_logger().info(f"주문 전 관찰 자세로 (movejx): {[round(v, 1) for v in tgt]}")
        self.motion.go_pose(tgt, done)

    def pause(self, why: str):
        self._settle_order = None
        self._abort_scene_look(why)
        if self.guard is not None:
            self.guard.stop()                           # 버스를 거치지 않고 바로 0 (재개 승인 때 resume)
            self.bus.post_fn(lambda: self.motion.cancel_look(why))
        self.bus.post(Ev.PAUSE, why)
        self.get_logger().warn(f"일시 정지 → speedl 0 ({why})")

    def _abort_scene_look(self, why: str) -> None:
        """처음 세기 중 가장자리 보러 가기 · 다시 세기 대기를 그만둠 (주문은 시작하지 않음)."""
        oid = self._scene_look or (self._scene_resume[1] if self._scene_resume else None)
        if oid is None:
            return
        self._scene_look = self._scene_resume = self._scene_count = None
        self._auto_confirm.discard(oid)
        self.alert(oid, "ORDER_CANCELLED", f"물건 세기 중단 ({why}) — 다시 주문해 주세요.", "cancelled")

    def on_command(self, msg: String):
        cmd = msg.data.strip().lower()
        if self.voice and cmd in ("home", "teach"):           # 음성 "홈으로" · "직접 교시" → 화면 수동 조작과 같은 길
            return self.on_manual(String(data="home" if cmd == "home" else "teach_on"))
        if msg.data.strip().lower() in PAUSE_WORDS:
            return self.pause("음성 일시 정지")
        if msg.data.strip().lower() in ("stop", "cancel", "정지", "취소"):
            self._settle_order = self._scene_count = self._scene_look = self._scene_resume = None
            if self.guard is not None:
                self.guard.stop()                       # 버스를 거치지 않고 바로 0
                self.bus.post_fn(lambda: self.motion.cancel_look("취소"))
            self.bus.post(Ev.CANCEL)
            self.get_logger().warn("정지 명령 → speedl 0, 주문 취소")

    def on_confirm(self, msg: String):
        s = msg.data.strip()
        try:
            ok = bool(json.loads(s).get("confirm", False)) if s.startswith("{") else s.lower() in ("yes", "y", "네", "확인", "true")
        except (json.JSONDecodeError, AttributeError):
            ok = False
        self.bus.post(Ev.CONFIRM if ok else Ev.CANCEL)

    def on_safety(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd == "stop":
            self._settle_order = None
            self._abort_scene_look("안전 정지")
            if self.guard is not None:
                self.guard.stop()
                self.bus.post_fn(lambda: self.motion.cancel_look("안전 정지"))   # movejx 중이면 move_stop
            self.bus.post(Ev.SAFETY_STOP, "안전 입력")
            self.get_logger().error("안전 정지 입력 → speedl 0 (해제 + 재개 승인 전까지)")
        elif cmd == "release":
            self.bus.post(Ev.SAFETY_RELEASE)

    def on_resume(self, msg: String):
        if self._teach:
            return self.get_logger().warn("직접교시 중 → 재개 무시 (먼저 교시 끄기)")
        if self.guard is not None and self.sys.motion.gate.safety_latched is False:
            self.guard.resume()
        if msg.data == "box_ok":                                    # 화면 '있음': 상자 안 계획대로 (인식만 못 함)
            self.get_logger().info("사람 확인: 상자 안 계획대로 있음 → 다음 동작")
            return self.bus.post(Ev.RESUME, {"box_ok": True})
        self.bus.post(Ev.RESUME)

    # ================================================================ 버스 → 알림
    def _on_stage(self, ev):
        d = ev.data
        self.get_logger().info(f"[{d['from']} → {d['to']}] {d['why']}")
        if d["to"] == Stage.PAUSED.value and getattr(self.sys.conductor, "_await_human", False):
            self.say(f"확인이 필요합니다. {shorten(str(d['why']).replace('사람 확인 필요:', '').strip())}")
        elif d["to"] == Stage.SAFETY_STOP.value:
            self.say("안전 정지했습니다.")
        if d["to"] in (Stage.EXECUTE.value, Stage.CHECK_NEXT.value) and self.guard is not None \
                and not self.sys.motion.gate.safety_latched and not self._teach:
            self.guard.resume()

    def _publish_plan(self, plan) -> None:
        """계획(첫 계획 · 재계획)을 /looping/preview 로 — 화면 상자 배치. 같은 계획을 두 번 보내지 않음."""
        key = (plan.order_id, plan.version)
        if key == self._plan_sent:
            return
        self._plan_sent = key
        self.preview_pub.publish(String(data=json.dumps(preview_payload(plan, self.planner.cur), ensure_ascii=False)))

    def _on_preview(self, ev):
        plan = ev.data
        self._publish_plan(plan)
        self.alert(ev.order_id, "BOX_SELECTED", f"{plan.box_id} 상자를 사용합니다. 작업 위치에 놓아 주세요.",
                   "box_selected")
        if ev.order_id in self._auto_confirm:              # 음성 주문: 확인 없이 시작 (사용자 12-02 A)
            self._auto_confirm.discard(ev.order_id)
            self.get_logger().info(f"음성 주문 {ev.order_id}: 계획 확인 없이 시작")
            self.bus.post(Ev.CONFIRM, None, ev.order_id)

    def _on_finished(self, ev):
        code, kind, text = FINISH_ALERT.get(ev.data["stage"], ("PLAN_FAILED", "plan_failed", "주문 멈춤"))
        if self.guard is not None:
            self.guard.command([0.0, 0.0, 0.0, 0.0], 0.1)
        self.alert(ev.order_id, code, f"{text}: {ev.data['why']}", kind)
        if ev.data["stage"] == Stage.DONE.value:
            self._go_home(ev.order_id)

    def _go_home(self, oid: str) -> None:
        """주문 완료(DONE) 뒤 대기 자세로 (주문 전 관찰 자세와 같은 자리 · 같은 검사된 movejx 경로).
        실패 · 취소 · 사람 확인으로 끝난 주문은 움직이지 않는다 (그 자리에서 사람이 봐야 함).
        들고 있으면 · 이미 다음 주문을 준비 중이면 · 안전 정지가 걸려 있으면 가지 않는다. 끄기: home_after_done:=false."""
        if not self.home_after_done or self.observe_posx is None or not hasattr(self.motion, "go_pose"):
            return
        if self._settle_order is not None or getattr(self, "_look_deadline", None) is not None:
            return
        if self.sys.motion.gate.safety_latched:
            return self.get_logger().warn("완료 뒤 대기 자세: 안전 정지 걸림 → 움직이지 않음")
        if getattr(self.motion.ex, "held", None):
            return self.get_logger().warn("완료 뒤 대기 자세: 아직 들고 있음 → 움직이지 않음")

        dl = self.clock() + 60.0

        def done(ok, why):
            if self._look_deadline == dl:                 # 새 주문의 관찰 이동이 덮었으면 그쪽 시한은 건드리지 않음
                self._look_deadline = None
            if ok:
                self.get_logger().info(f"완료 뒤 대기 자세 도착: {why}")
            elif "새 관찰 이동" in str(why):
                self.get_logger().info("완료 뒤 대기 자세 이동을 새 주문의 관찰 이동이 이어받음")
            else:
                self.alert(oid, "HOME_FAILED", f"완료 뒤 대기 자세로 못 감 ({why}). 그 자리에 멈춰 있습니다.", "plan_failed")
        self._look_deadline = dl
        self.get_logger().info(f"주문 완료 → 대기 자세로 (movejx): {[round(v, 1) for v in self.observe_posx]}")
        self.motion.go_pose(self.observe_posx, done)

    # ================================================================ 화면 수동 조작 (홈 · 직접교시)
    def _manual_event(self, cmd: str, ok: bool, why: str) -> None:
        d = {"cmd": cmd, "ok": bool(ok), "why": why, "teach": self._teach, "busy": self._manual_busy}
        self.event_pub.publish(String(data=json.dumps({"kind": "manual", "data": d}, ensure_ascii=False)))
        (self.get_logger().info if ok else self.get_logger().warn)(f"[수동 조작] {cmd}: {why}")

    def on_manual(self, msg: String):
        from .manual import manual_gate
        try:
            cmd = str(json.loads(msg.data).get("cmd", ""))
        except (TypeError, ValueError, AttributeError):
            cmd = msg.data.strip()
        stage = self.sys.conductor.stage.value
        holding = bool(getattr(self.motion.ex, "held", None))
        ok, why = manual_gate(cmd, stage, holding, self._teach, self._manual_busy)
        if not ok:
            return self._manual_event(cmd, False, why)
        if self.world != "real" or self.guard is None:
            return self._manual_event(cmd, False, "실물(world=real)에서만 됩니다")
        if cmd == "home":
            self._manual_home()
        elif cmd == "open":
            self._manual_open()
        elif cmd == "teach_on":
            self._teach_on()
        else:
            self._teach_off()

    def _leftover_held(self) -> str | None:
        """새 주문 전: 지난 주문(취소 · 실패)에서 든 것으로 남은 물건. 남아 있으면 상자 찾기 · 재확인 이동을 모두
        '물체를 든 중' 으로 거절함 (12-04 실물). 그리퍼가 안 잡았다고 하면 기록만 지우고 None, 잡았거나 모르면 그 물건."""
        ex = getattr(self.motion, "ex", None)
        held = getattr(ex, "held", None)
        if not held:
            return None
        g = getattr(getattr(self.motion, "r", None), "grip_held", lambda: None)()
        if g is False:
            self.get_logger().warn(f"지난 주문에서 든 것으로 남은 {held}: 그리퍼 잡힘 신호 없음 → 기록만 지움")
            self.bus.post_fn(lambda: self._forget_held(open_gripper=False))
            return None
        return held

    def _forget_held(self, open_gripper: bool = True) -> None:
        """(지휘 스레드) 그리퍼를 열고 든 물건 기록을 지움."""
        if getattr(self.motion.ex, "held", None):
            if open_gripper:
                return self.motion.release_held()
            held, self.motion.ex.held = self.motion.ex.held, None
            return self.motion._forget(held)
        if open_gripper:
            self.motion.r.gripper_open(self.motion.release_open_mm)

    def _manual_open(self) -> None:
        held = getattr(self.motion.ex, "held", None)
        self.bus.post_fn(self._forget_held)
        self._manual_event("open", True, f"그리퍼 열기{f' · {held} 든 기록 지움' if held else ''}")

    def _manual_home(self) -> None:
        if self.sys.motion.gate.safety_latched:
            return self._manual_event("home", False, "안전 정지 걸림 — 해제 뒤에")
        self._manual_busy = "home"
        self.guard.resume()

        def done(ok, why):
            self._manual_busy = ""
            self._manual_event("home", ok, f"홈 {[round(v) for v in self.manual_home_j]} {why}")
        self._manual_event("home", True, f"홈으로 가는 중 (movej {self.manual_home_j})")
        self.bus.post_fn(lambda: self.motion.go_joint(self.manual_home_j, done))   # 이동은 지휘 스레드에서

    def _set_mode(self, mode: int, then) -> None:
        """set_robot_mode (0 수동 · 1 자동), 비동기. then(ok, why)."""
        if self.mode_cli is None or not self.mode_cli.service_is_ready():
            return then(False, "set_robot_mode 서비스 없음 (bringup 확인)")
        req = self._SetRobotMode.Request()
        req.robot_mode = int(mode)
        fut = self.mode_cli.call_async(req)

        def fin(f):
            try:
                r = f.result()
                then(bool(getattr(r, "success", False)), "" if getattr(r, "success", False) else "로봇이 거부함")
            except Exception as e:
                then(False, f"서비스 오류 {type(e).__name__}")
        fut.add_done_callback(fin)

    def _teach_on(self) -> None:
        self._teach, self._manual_busy = True, "teach_on"     # 먼저 잠금: 이 뒤로 speedl · movejx · 주문 거부
        self.guard.stop()
        self.bus.post_fn(lambda: self.motion.cancel_look("직접교시"))
        try:
            self._kin.stop()                                  # move_stop
        except Exception as e:
            self.get_logger().warn(f"직접교시 전 move_stop 실패: {e!r}")

        def then(ok, why):
            self._manual_busy = ""
            if not ok:
                self._teach = False                           # 수동 모드로 못 바꿈 → 잠금은 풀되 멈춘 채 (재개는 사람이)
            self._manual_event("teach_on", ok, "직접교시 켜짐 (수동 모드) — 팔을 손으로 움직일 수 있음" if ok
                               else f"수동 모드로 못 바꿈: {why}")
        self._set_mode(0, then)

    def _teach_off(self) -> None:
        self._manual_busy = "teach_off"

        def then(ok, why):
            if not ok:
                self._manual_busy = ""
                return self._manual_event("teach_off", False, f"자동 모드로 못 바꿈 (교시 유지): {why}")
            t0, end = time.monotonic(), time.monotonic() + 1.0
            while time.monotonic() < end:                     # 손으로 옮긴 뒤 새 자세를 읽어야 다음 이동 검사가 맞음
                lt = self.poses.latest_t()
                if lt is not None and lt > t0:
                    break
                time.sleep(0.05)
            else:
                self._manual_busy = ""
                return self._manual_event("teach_off", False, "자동 모드는 됐으나 새 자세를 못 읽음 (교시 잠금 유지)")
            self._teach, self._manual_busy = False, ""
            self.guard.resume()
            self._manual_event("teach_off", True, "직접교시 꺼짐 (자동 모드)")
        self._set_mode(1, then)

    def alert(self, order_id: str, code: str, text: str, kind: str):
        msg = {"kind": kind, "text": text, "order_id": order_id, "code": code}
        self.get_logger().info(f"/alert {msg}")
        self.alert_pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))


def main():
    rclpy.init()
    node = LoopingNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    except Exception:                                    # 종료 신호로 컨텍스트가 먼저 닫힘 (launch Ctrl+C · kill) → 조용히
        if rclpy.ok():
            raise
    finally:
        node._closing = True
        node.runner.close()
        if hasattr(node.motion.r, "close"):
            node.motion.r.close()
        if node.guard is not None:
            node.guard.stop()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

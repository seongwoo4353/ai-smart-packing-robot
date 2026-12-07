"""/pack 액션 서버 (제어 파트 참고 구현 · 시뮬레이션). 계획 파트 2026-11-27.

  backend:=rviz  로봇 없이 RViz 에 상자 · 물건 · 그리퍼 경로를 움직여 보여 준다 (기본)
  backend:=dsr   두산 로봇에 movel 로 보낸다. 먼저 dsr_bringup2 를 띄운다 (mode:=virtual 이면 에뮬레이터)
                 RViz 표시는 같이 나온다

흐름: goal(PackingPlan) → motion_tasks.tasks_from_msg + check_tasks (약속 검사)
     → tcp_motion.plan_all (TCP 경유점, 도달 범위 밖이면 실행 전에 OUT_OF_REACH)
     → 물건마다 경유점 실행 + feedback → motion_tasks.make_result 로 결과

실제 제어 코드로 옮길 때 바꿀 곳: ControlConfig 실측값, _gripper()(RG2), _perceive_after_push()(재인식), 역기구학 확인(ikin)
"""
from __future__ import annotations

import math
import threading
import time

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from packing_interfaces.action import Pack
from packing_planner.motion_tasks import check_tasks, make_result, tasks_from_msg
from packing_planner.transforms import quat_from_yaw, yaw_from_quat

from .tcp_motion import ControlConfig, MotionPlan, plan_all

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
COLORS = {"P001": (0.85, 0.2, 0.2), "P002": (0.15, 0.15, 0.55), "P003": (0.9, 0.3, 0.6),   # MongoDB product_id
          "P004": (0.55, 0.35, 0.15)}


def _stage(name: str) -> str:
    """경유점 이름 → /pack result 의 failed_stage (motion_tasks.STAGES 중 하나)."""
    if name.startswith("tool"):                  # 도구로 밀어 넣기: 물건은 이미 release 자리에 놓음
        return "place"
    if "place" in name and not name.startswith("station"):
        return "pre_place" if name.startswith("pre") else "place"
    if name == "retreat":
        return "retreat"
    if "lift" in name or name.startswith(("station", "push")):
        return "lift"
    return "grasp" if "grasp" in name and not name.startswith(("pre", "re_pre")) else "pre_grasp"


class PackSimServer(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("pack_sim_server", **kwargs)
        d = ControlConfig()
        for name, val in {
            "backend": "rviz",                       # rviz | dsr
            "base_frame": "base_link",               # 로봇 베이스 frame (두산 RViz 와 맞춤)
            "shelf_frame": "shelf",                  # 계획 좌표계 (/plan/markers 등)
            "speed_mm_s": 250.0,                     # RViz 애니메이션 속도
            "table_z_m": 0.0348,                     # 작업대 홈 평균 (2026-11-28 실측, packing_planner/workbench.py)
            "shelf_to_base": list(d.shelf_to_base),
            "finger_axis": d.finger_axis,
            "station": list(d.station),
            "reach_max_mm": d.reach_max_mm,
            "dsr.robot_id": "dsr01", "dsr.model": "m0609",
            "dsr.vel": 60.0, "dsr.acc": 60.0,        # movel 속도 mm/s, 가속도 mm/s²
            "dsr.home_j": [0.0, 0.0, 90.0, 0.0, 90.0, 0.0],
            "dsr.item_pause_s": 0.0,                 # 물건 하나 끝날 때마다 쉬는 시간 (실제 로봇 첫 시험에서 확인용)
            # TP 에 등록된 TCP · 공구 무게 이름 (2026-11-29 실제 로봇: GripperDA_v1 · Tool Weight). "" 이면 TP 설정 그대로
            "dsr.tcp": "", "dsr.tool": "",
            "dsr.home_after_goal": True,             # goal(물건 하나)이 끝나면 (성공 · 실패) home 으로 (2026-11-29, 취소면 그대로)
            # 그리퍼 (2026-11-28): log = 기록만 (에뮬레이터 · 물건 없이 경로 시험) / onrobot = RG2 실제 동작
            #   onrobot: 팀 코드 ws/src/test/common/onrobot.py (Modbus TCP, 컴퓨트 박스 192.168.1.1:502)
            "gripper.mode": "log",
            "gripper.ip": "192.168.1.1", "gripper.port": 502,
            "gripper.force_n": 10.0,                 # 쥐는 힘 N. 2026-11-28 실물: 40N 이면 상자가 찌그러져 10N
            "gripper.squeeze_mm": 3.0,               # 쥘 때 물건 폭보다 이만큼만 더 닫음 (실물 시험 값)
            "gripper.settle_s": 0.3,                 # 명령 뒤 움직임 시작까지 기다리는 시간
            "gripper.timeout_s": 5.0,                # 움직임이 끝날 때까지 기다리는 최대 시간 (상태 레지스터 busy 비트)
            "gripper.check_grip": True,              # 쥔 뒤 '잡힘' 비트가 없으면 GRASP_FAILED 로 멈춤 (onrobot 일 때)
            "gripper.start_closed": True,            # 서버 시작 때 (home 뒤) 그리퍼를 닫아 둔다 (2026-11-28)
            "gripper.module_dir": "~/cobot2/ws/src/test",   # common/onrobot.py 가 있는 폴더
        }.items():
            self.declare_parameter(name, val)
        p = lambda n: self.get_parameter(n).value
        self.cfg = ControlConfig(shelf_to_base=tuple(p("shelf_to_base")), table_z_m=p("table_z_m"),
                                 finger_axis=p("finger_axis"), station=tuple(p("station")),
                                 reach_max_mm=p("reach_max_mm"))
        self.backend = p("backend")
        self.frame = p("base_frame")
        self._marker_pub = self.create_publisher(MarkerArray, "/pack_sim/markers", LATCHED)
        self._lock = threading.Lock()
        self.history: list = []                      # (plan, result) — 시험 확인용
        self._items: dict[str, dict] = {}           # 물건 표시 상태
        self._tcp_path: list[tuple] = []
        self._tf = StaticTransformBroadcaster(self)
        self._publish_shelf_tf()
        self._dsr = None
        if self.backend == "dsr":
            self._dsr = self._init_dsr()
        self._rg = self._init_gripper()
        if self.get_parameter("gripper.start_closed").value:
            self.get_logger().info("그리퍼를 닫고 시작")
            self._gripper(0.0)
        ActionServer(self, Pack, "/pack", execute_callback=self._execute,
                     goal_callback=lambda g: GoalResponse.ACCEPT,
                     cancel_callback=lambda g: CancelResponse.ACCEPT,
                     callback_group=ReentrantCallbackGroup())
        self.get_logger().warn(f"[시뮬레이션] /pack 서버 시작 backend={self.backend}, frame={self.frame}")

    # ------------------------------------------------------------------ 두산
    def _init_dsr(self):
        """두산 API 는 전역 노드(g_node)로 서비스를 부른다 → executor 에 넣지 않는 별도 노드를 쓴다 (API 요약 #8)."""
        try:
            import DR_init
            # setattr: 클래스 안에서 DR_init.__dsr__id 로 쓰면 파이썬 이름 바꾸기(name mangling)로
            #   DR_init._PackSimServer__dsr__id 가 되어 두산 라이브러리가 못 읽는다 (2026-11-28 가상 로봇 시험에서 발견)
            rid = self.get_parameter("dsr.robot_id").value
            setattr(DR_init, "__dsr__id", rid)
            setattr(DR_init, "__dsr__model", self.get_parameter("dsr.model").value)
            node = rclpy.create_node("pack_sim_dsr", namespace=rid)
            setattr(DR_init, "__dsr__node", node)
            from DSR_ROBOT2 import movej, movel, mwait   # noqa: F401 (DR_init 설정 뒤에 import)
        except Exception as e:   # 두산 워크스페이스를 source 하지 않았거나 컨트롤러가 없음
            self.get_logger().error(f"두산 API 를 못 불러와 rviz 로 대신 실행: {e!r} "
                                    f"(source ~/cobot2_ws/install/setup.bash, dsr_bringup2 실행 확인)")
            self.backend = "rviz"
            return None
        self._set_tcp_tool()
        self.get_logger().info("두산 API 준비 (movel). home 으로 이동")
        movej(list(self.get_parameter("dsr.home_j").value), vel=30, acc=30)
        return {"movel": movel, "movej": movej, "mwait": mwait}

    def _set_tcp_tool(self) -> None:
        """TP 에 등록된 TCP · 공구 무게를 고른다 (실제 로봇). 실패하면 경고만 하고 TP 설정 그대로 진행."""
        tcp, tool = self.get_parameter("dsr.tcp").value, self.get_parameter("dsr.tool").value
        if not (tcp or tool):
            return
        try:
            import DSR_ROBOT2 as dr
            # 두산 set_tcp · set_tool 은 서비스 연결을 기다리지 않고 보내고, 응답을 시간 제한 없이 기다린다.
            #   연결 전에 보내면 요청이 사라져 영영 멈춤 (2026-11-29 실제 로봇) → 먼저 연결을 기다리고, 안 되면 건너뜀
            for cli, what in ((dr._ros2_set_current_tcp, "set_current_tcp"), (dr._ros2_set_current_tool, "set_current_tool"),
                              (dr._ros2_get_current_tcp, "get_current_tcp"), (dr._ros2_get_current_tool, "get_current_tool")):
                if not cli.wait_for_service(timeout_sec=10.0):
                    self.get_logger().warn(f"두산 서비스 {what} 응답 없음 → TCP · 공구 무게는 TP 설정 그대로")
                    return
            if tcp:
                dr.set_tcp(tcp)
            if tool:
                dr.set_tool(tool)
            self.get_logger().info(f"TCP = {dr.get_tcp()!r}, 공구 무게 = {dr.get_tool()!r} (요청 {tcp!r} · {tool!r})")
        except Exception as e:
            self.get_logger().warn(f"TCP · 공구 무게 설정 실패 ({tcp!r} · {tool!r}): {e!r} → TP 에서 직접 선택해 주세요")

    def _robot_move(self, posx: list[float]) -> bool:
        if self._dsr is None:
            return True
        ret = self._dsr["movel"](posx, vel=self.get_parameter("dsr.vel").value,
                                 acc=self.get_parameter("dsr.acc").value)
        return ret is None or ret == 0

    def _init_gripper(self):
        """gripper.mode = onrobot 이면 팀 RG2 모듈(Modbus TCP)에 연결. 실패하면 log 로 내려가고 알린다."""
        if self.get_parameter("gripper.mode").value != "onrobot":
            return None
        import os
        import sys
        d = os.path.expanduser(self.get_parameter("gripper.module_dir").value)
        if d not in sys.path:
            sys.path.insert(0, d)
        try:
            # 2026-11-29: 팀 common/onrobot.py 는 pymodbus 3.16 에서 생성 실패(stopbits 인자) → 버전 상관없는 rg2_modbus 를 씀
            try:
                from .rg2_modbus import RG2
            except ImportError:
                from pack_control_sim.rg2_modbus import RG2
            rg = RG2(self.get_parameter("gripper.ip").value, int(self.get_parameter("gripper.port").value))
            w = rg.get_width()
            self.get_logger().info(f"RG2 연결 ({self.get_parameter('gripper.ip').value}), 지금 폭 {w} mm")
            return rg
        except Exception as e:   # pymodbus 없음 · 연결 실패
            self.get_logger().error(f"RG2 연결 실패 → 그리퍼는 기록만 함: {e!r}")
            return None

    def _wait_gripper(self) -> None:
        """RG2 상태 레지스터의 busy 비트가 꺼질 때까지 (timeout_s). 팀 observe_pick.py 의 wait_gripper 와 같은 방식."""
        end = time.monotonic() + self.get_parameter("gripper.timeout_s").value
        time.sleep(self.get_parameter("gripper.settle_s").value)
        while time.monotonic() < end:
            try:
                if not self._rg.get_status()[0]:
                    return
            except Exception as e:   # 읽기 실패는 기다리기만 하고 넘어감
                self.get_logger().warn(f"RG2 상태 읽기 실패: {e!r}")
                return
            time.sleep(0.1)
        self.get_logger().warn("RG2 움직임이 시간 안에 끝나지 않음")

    def _gripped(self) -> bool:
        """'잡힘' 비트 (내부 · 외부 grip detected). 그리퍼가 없으면(log) 항상 True."""
        if self._rg is None:
            return True
        try:
            return bool(self._rg.get_status()[1])
        except Exception as e:
            self.get_logger().warn(f"RG2 상태 읽기 실패: {e!r} → 잡힘 확인 생략")
            return True

    def _gripper(self, width_mm: float, closing: bool = False) -> None:
        """width_mm: 벌릴 폭 (0 = 끝까지 닫기). closing: 물건을 쥐는 명령이면 True (폭보다 squeeze_mm 더 닫고 힘으로 멈춤)."""
        p = lambda n: self.get_parameter(n).value
        what = "닫기" if width_mm <= 0 else (f"쥐기 {width_mm:.0f}mm" if closing else f"벌리기 {width_mm:.0f}mm")
        self.get_logger().info(f"   그리퍼 {what}")
        if self._rg is None:
            return
        force = int(round(p("gripper.force_n") * 10))                 # 0.1 N 단위
        if width_mm <= 0:
            self._rg.close_gripper(force)
        else:
            target = max(0.0, width_mm - (p("gripper.squeeze_mm") if closing else 0.0))
            self._rg.move_gripper(int(round(min(target, 110.0) * 10)), force)   # 0.1 mm 단위
        self._wait_gripper()

    def _perceive_after_push(self, item_id: str) -> None:
        """밀어서 넘어뜨린 뒤 다시 인식할 자리. 시뮬레이션은 예측 위치를 그대로 쓴다."""
        self.get_logger().info(f"   {item_id}: 넘어뜨린 뒤 재인식 (시뮬레이션: 예측 위치 사용)")

    # ------------------------------------------------------------------ /pack
    def _execute(self, goal_handle):
        plan = goal_handle.request.plan
        tasks = tasks_from_msg(plan)
        ids = [t.instance_id for t in tasks]
        bi = plan.box_inner_mm
        for e in check_tasks(tasks, (bi.x, bi.y, bi.z), fixed=None if plan.is_replan else []):
            self.get_logger().warn(f"goal 약속 위반: {e}")
        bp = plan.box_pose
        box_pose = (bp.position.x, bp.position.y, bp.position.z,
                    yaw_from_quat((bp.orientation.x, bp.orientation.y, bp.orientation.z, bp.orientation.w)))
        motions = plan_all(tasks, box_pose, (bi.x, bi.y, bi.z), self.cfg)
        self.get_logger().info(f"goal: {plan.order_id} 상자 {plan.box_id}, {len(tasks)}개"
                               f"{' (재계획)' if plan.is_replan else ''}, backend={self.backend}")
        self._init_scene(plan, tasks, box_pose)

        # 실행 전 검사: 도달 범위 밖 경유점이 있으면 움직이지 않고 그 물건에서 실패 보고 (거부하지 않음)
        for k, mp in enumerate(motions):
            if mp.unreachable_step:
                self.get_logger().warn(f"{mp.instance_id}: {mp.unreachable_step} 도달 범위 밖 → OUT_OF_REACH")
                return self._finish(goal_handle, plan, make_result(ids, ids[:k], mp.instance_id,
                                    _stage(mp.unreachable_step), "OUT_OF_REACH"), ok=False)
        done: list[str] = []
        for k, mp in enumerate(motions):
            for step in mp.steps:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    r = make_result(ids, done, mp.instance_id, _stage(step.name), "ABORTED", message="취소됨")
                    return self._to_msg(r, plan)
                fb = Pack.Feedback()
                fb.current_instance_id, fb.completed_items, fb.total_items, fb.stage = \
                    mp.instance_id, k, len(ids), step.stage
                goal_handle.publish_feedback(fb)
                if step.kind == "gripper":
                    closing = step.name == "close"
                    self._gripper(step.width_mm, closing=closing)
                    # 물체를 잡으면 닫는다: 집는 자리에서 닫은 뒤 실제로 잡혔는지 확인 (RG2 '잡힘' 비트)
                    if (closing and step.width_mm > 0 and step.stage == "grasp" and self._rg is not None
                            and self.get_parameter("gripper.check_grip").value and not self._gripped()):
                        self.get_logger().warn(f"{mp.instance_id}: 닫았지만 잡히지 않음 → GRASP_FAILED")
                        self._gripper(110.0)                 # 다시 열어 둠 (물건은 작업대에 그대로)
                        return self._finish(goal_handle, plan, make_result(
                            ids, done, mp.instance_id, "grasp", "GRASP_FAILED",
                            message=f"{mp.instance_id} 잡기 실패 (grip 감지 안 됨)"), ok=False)
                elif step.kind == "perceive":
                    self._perceive_after_push(mp.instance_id)
                elif step.kind == "move":
                    self.get_logger().info(f"   {mp.instance_id} {step.name} posx {step.posx}")
                    self._animate(mp.instance_id, step)
                    if not self._robot_move(step.posx):
                        return self._finish(goal_handle, plan, make_result(
                            ids, done, mp.instance_id, _stage(step.name), "ABORTED",
                            message=f"movel 실패 ({step.name})"), ok=False)
            self._place_item(mp)
            if self.get_parameter("dsr.item_pause_s").value > 0:
                time.sleep(self.get_parameter("dsr.item_pause_s").value)
            done.append(mp.instance_id)
        return self._finish(goal_handle, plan, make_result(ids, done), ok=True)

    def _go_home(self) -> None:
        """home 자세로 (두산 movej). 실패해도 결과 보고는 계속."""
        if self._dsr is None or not self.get_parameter("dsr.home_after_goal").value:
            return
        try:
            self.get_logger().info("   home 으로 이동")
            self._dsr["movej"](list(self.get_parameter("dsr.home_j").value), vel=30, acc=30)
        except Exception as e:
            self.get_logger().warn(f"home 이동 실패: {e!r}")

    def _finish(self, goal_handle, plan, d: dict, ok: bool):
        self._go_home()
        goal_handle.succeed() if ok else goal_handle.abort()
        r = self._to_msg(d, plan)
        self.get_logger().info(f"결과: {d['message']}")
        return r

    def _to_msg(self, d: dict, plan) -> Pack.Result:
        r = Pack.Result()
        for k, v in d.items():
            if k == "placed_actual_min_corner_mm":
                v = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in v]
            setattr(r, k, v)
        with self._lock:
            self.history.append((plan, r))
        return r

    # ------------------------------------------------------------------ RViz 표시 (로봇 베이스 frame)
    def _publish_shelf_tf(self) -> None:
        """base_link → shelf 고정 변환 (planner 의 /plan/markers 가 같은 자리에 보이게)."""
        x, y, z, yaw = self.cfg.shelf_to_base
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = self.frame, self.get_parameter("shelf_frame").value
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        q = quat_from_yaw(math.radians(yaw))
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        self._tf.sendTransform(t)

    def _to_base(self, p):
        bx, by, bz, byaw = self.cfg.shelf_to_base
        c, s = math.cos(math.radians(byaw)), math.sin(math.radians(byaw))
        return (bx + c * p[0] - s * p[1], by + s * p[0] + c * p[1], bz + p[2])

    def _init_scene(self, plan, tasks, box_pose) -> None:
        self._box = (box_pose, (plan.box_inner_mm.x, plan.box_inner_mm.y, plan.box_inner_mm.z))
        self._push_ids = {t.instance_id for t in tasks if t.place_method == "push_down"}
        self._tcp_path = []
        for t in tasks:
            if t.instance_id in self._items and self._items[t.instance_id]["placed"]:
                continue                                   # 재계획: 이미 놓인 물건은 그대로
            sx, sy, sz = t.placed_size_mm
            size = (sx, sy, sz) if not t.tipped else (sx, sy, max(1.0, (t.pick_xyz_m[2] - self.cfg.table_z_m) * 2000))
            if t.place_method == "push_down":                # 세운 자세: 바닥 긴 변 × 두께, 높이 = 넘어지는 축 크기
                size = (max(sx, sy), sz, min(sx, sy))
            self._items[t.instance_id] = {"pos": self._to_base(t.pick_xyz_m), "size": size, "final": (sx, sy, sz),
                                          "product": t.product_id, "placed": False}
        self._publish()

    def _place_item(self, mp: MotionPlan) -> None:
        it = self._items[mp.instance_id]
        it["placed"] = True
        self._publish()

    def _animate(self, item_id: str, step) -> None:
        target = self._to_base(step.shelf_xyz_m)
        start = self._tcp_path[-1] if self._tcp_path else target
        dist_mm = math.dist(start, target) * 1000.0
        n = max(1, int(dist_mm / max(self.get_parameter("speed_mm_s").value, 1.0) / 0.05))
        it = self._items.get(item_id)
        for i in range(1, n + 1):
            p = tuple(a + (b - a) * i / n for a, b in zip(start, target))
            self._tcp_path.append(p)
            if step.carrying and it is not None:
                it["pos"] = (p[0], p[1], p[2] - it["size"][2] / 2000.0)
            if step.name in ("re_pre_grasp", "pre_place", "push_end") and it is not None and \
                    (step.name != "pre_place" or not getattr(self, "_push_ids", set()).__contains__(item_id)):
                it["size"] = it["final"]                   # 밀어서 넘어뜨린 뒤 크기 (보통 물건은 같음)
            self._publish()
            if self._dsr is None:
                time.sleep(0.05)

    def _publish(self) -> None:
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        def mk(ns, mid, typ):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.frame, stamp
            m.ns, m.id, m.type, m.action = ns, mid, typ, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        if getattr(self, "_box", None):
            (bx, by, bz, byaw), (w, d, h) = self._box
            m = mk("box", 0, Marker.CUBE)
            cx, cy, cz = self._to_base((bx + (w / 2000) * math.cos(byaw) - (d / 2000) * math.sin(byaw),
                                        by + (w / 2000) * math.sin(byaw) + (d / 2000) * math.cos(byaw), bz + h / 2000))
            m.pose.position.x, m.pose.position.y, m.pose.position.z = cx, cy, cz
            q = quat_from_yaw(byaw + math.radians(self.cfg.shelf_to_base[3]))
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
            m.scale.x, m.scale.y, m.scale.z = w / 1000, d / 1000, h / 1000
            m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.7, 0.35, 0.25
            arr.markers.append(m)
        for k, (iid, it) in enumerate(sorted(self._items.items())):
            m = mk("items", k, Marker.CUBE)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = it["pos"][0], it["pos"][1], it["pos"][2] + it["size"][2] / 2000
            m.scale.x, m.scale.y, m.scale.z = (v / 1000 for v in it["size"])
            m.color.r, m.color.g, m.color.b = COLORS.get(it["product"], (0.7, 0.7, 0.7))
            m.color.a = 0.95
            arr.markers.append(m)
            t = mk("labels", k, Marker.TEXT_VIEW_FACING)
            t.pose.position.x, t.pose.position.y, t.pose.position.z = it["pos"][0], it["pos"][1], it["pos"][2] + it["size"][2] / 1000 + 0.03
            t.scale.z, t.text = 0.025, it["product"]
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            arr.markers.append(t)
        if self._tcp_path:
            line = mk("tcp_path", 0, Marker.LINE_STRIP)
            line.scale.x = 0.003
            line.color.g, line.color.a = 0.8, 0.8
            line.points = [Point(x=p[0], y=p[1], z=p[2]) for p in self._tcp_path[-400:]]
            arr.markers.append(line)
            g = mk("gripper", 0, Marker.SPHERE)
            g.pose.position.x, g.pose.position.y, g.pose.position.z = self._tcp_path[-1]
            g.scale.x = g.scale.y = g.scale.z = 0.025
            g.color.g, g.color.b, g.color.a = 0.9, 0.9, 1.0
            arr.markers.append(g)
        self._marker_pub.publish(arr)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PackSimServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

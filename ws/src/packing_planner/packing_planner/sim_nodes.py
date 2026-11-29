"""시험용 가짜 인지 · 가짜 제어 노드 (인지 · 제어 노드가 생기기 전 흐름 시험용).

  fake_perception : /perception/objects 서비스. 선반 위 수량은 /perception/inventory (UI 테스트 입력, latched)
                    또는 파라미터 default_inventory 로 받는다.
  fake_pack       : /pack 액션 서버. 물건마다 feedback 을 보내고 성공 처리. fail_at 으로 실패를 흉내 낼 수 있다.

실행: ros2 launch packing_planner planner_sim.launch.py
"""
from __future__ import annotations

import json
import threading
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from packing_interfaces.action import Pack
from packing_interfaces.msg import SceneObject
from packing_interfaces.srv import PerceptionObjects

from .ontology import load_product_seed, seed_paths
from .motion_tasks import check_tasks, make_result, tasks_from_msg
from .sim_scene import inventory_to_scene, simulate_pack

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class FakePerception(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("fake_perception", **kwargs)
        self.declare_parameter("plan_frame", "shelf")
        self.declare_parameter("default_inventory", '{"빼빼로": 1, "오레오": 1, "몽쉘": 1, "마이쮸": 1}')   # 실제 물건 1개씩
        self.declare_parameter("layout", "holes")       # holes: 작업대 Y− 쪽 홈 위 (2026-11-28 실측) / rows: 이전 줄 배치
        self.declare_parameter("origin_m", [0.15, -0.18])   # rows 일 때만
        self.declare_parameter("table_z_m", -1.0)           # < 0 이면 작업대 실측 평면 (holes) / 0.034 (rows)
        # 실제 YOLO 처럼 클래스 이름만 보내기: {"P001": "peppero_almond", ...} (JSON). 비어 있으면 product_id 를 보냄
        self.declare_parameter("class_names", "")
        self._products = load_product_seed(*seed_paths())
        # 상자 놓는 자리 (시드 = DB Box.corners) 는 피해서 물건을 둔다 (2026-11-28 제약)
        from .box_frame import box_poses_from_specs, box_region
        from .ontology import load_box_seed
        from .planner import to_box
        specs = load_box_seed(seed_paths()[0])
        poses = box_poses_from_specs(specs)
        self._keepout = [box_region(poses[b.box_id], to_box(b).inner_mm, 10.0) for b in specs if b.box_id in poses]
        self._inventory = json.loads(self.get_parameter("default_inventory").value)
        self.create_subscription(String, "/perception/inventory", self._on_inventory, LATCHED)
        self.create_service(PerceptionObjects, "/perception/objects", self._on_objects)
        self.get_logger().warn(f"[시험용] 가짜 인지 시작. 선반 위: {self._inventory}")

    def _on_inventory(self, msg: String) -> None:
        try:
            self._inventory = {str(k): int(v) for k, v in json.loads(msg.data).items()}
            self.get_logger().info(f"선반 위 수량 갱신: {self._inventory}")
        except (ValueError, AttributeError) as e:
            self.get_logger().warn(f"/perception/inventory 해석 실패: {msg.data!r} ({e})")

    def _on_objects(self, req, res):
        tz = self.get_parameter("table_z_m").value
        objs, warns = inventory_to_scene(self._inventory, self._products,
                                         tuple(self.get_parameter("origin_m").value),
                                         table_z_m=None if tz < 0 else tz,
                                         layout=self.get_parameter("layout").value, keepout=self._keepout)
        for w in warns:
            self.get_logger().warn(w)
        res.header.frame_id = self.get_parameter("plan_frame").value
        res.header.stamp = self.get_clock().now().to_msg()
        for o in objs:
            m = SceneObject()
            cls = json.loads(self.get_parameter("class_names").value or "{}")
            if cls:                                      # YOLO 흉내: product_id 없이 클래스 이름만
                m.instance_id, m.product_id, m.class_name = o.instance_id, "", cls.get(o.product_id, o.product_id)
            else:
                m.instance_id, m.product_id, m.class_name = o.instance_id, o.product_id, o.class_name
            m.perception_result_id = f"PR-SIM-{req.order_id}"
            m.confidence = 0.95
            m.frame_id = res.header.frame_id
            m.pose.position.x, m.pose.position.y, m.pose.position.z = o.x_m, o.y_m, o.z_m
            (m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w) = o.quat
            res.objects.append(m)
        res.success = bool(objs)
        res.message = f"{len(objs)}개 (시험용)" if objs else "선반 위 물건 없음 (시험용)"
        return res


class FakePack(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("fake_pack", **kwargs)
        self.declare_parameter("step_s", 0.5)            # 물건 1개 처리 시간 (흉내)
        self.declare_parameter("fail_at", -1)            # 0부터. -1 이면 실패 없음
        self.declare_parameter("fail_reason", "GRASP_FAILED")
        self.declare_parameter("fail_once", True)        # true 면 첫 goal 에서만 실패 (재계획 흐름 확인용)
        self._failed = False
        self._lock = threading.Lock()
        self.history: list = []                          # (받은 PackingPlan, 결과) — 시험 확인용
        self.violations: list[str] = []                  # 받은 goal 의 약속 위반 — 시험 확인용
        ActionServer(self, Pack, "/pack", execute_callback=self._execute,
                     goal_callback=lambda g: GoalResponse.ACCEPT,
                     cancel_callback=lambda g: CancelResponse.ACCEPT,
                     callback_group=ReentrantCallbackGroup())
        self.get_logger().warn("[시험용] 가짜 /pack 서버 시작 (로봇은 움직이지 않음)")

    def _execute(self, goal_handle):
        plan = goal_handle.request.plan
        # 실제 제어 노드도 이렇게 받으면 된다: goal → 물건별 집기 · 놓기 작업 + 약속 검사 (motion_tasks.py)
        tasks = tasks_from_msg(plan)
        ids = [t.instance_id for t in tasks]
        corners = [t.min_corner_mm for t in tasks]
        bi = plan.box_inner_mm
        for e in check_tasks(tasks, (bi.x, bi.y, bi.z), fixed=None if plan.is_replan else []):
            self.violations.append(e)
            self.get_logger().warn(f"goal 약속 위반: {e}")
        with self._lock:
            fail_at = self.get_parameter("fail_at").value
            if self.get_parameter("fail_once").value and self._failed:
                fail_at = -1
        self.get_logger().info(f"goal 받음: {plan.order_id} 상자 {plan.box_id}, {len(ids)}개 "
                               f"{'(재계획)' if plan.is_replan else ''}")
        sim = simulate_pack(ids, corners, fail_at, self.get_parameter("fail_reason").value)
        n_run = len(ids) if sim.success else len(sim.completed_ids) + 1
        for k in range(n_run):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                r = Pack.Result()
                r.success, r.message, r.reason_code = False, "취소됨 (시험용)", "ABORTED"
                r.completed_count, r.completed_instance_ids = k, ids[:k]
                return r
            for stage in ("grasp", "place"):
                fb = Pack.Feedback()
                fb.current_instance_id, fb.completed_items, fb.total_items, fb.stage = ids[k], k, len(ids), stage
                goal_handle.publish_feedback(fb)
                time.sleep(self.get_parameter("step_s").value / 2.0)
        d = make_result(ids, sim.completed_ids, sim.failed_item_id, sim.failed_stage, sim.reason_code,
                        placed_actual=sim.placed_actual, message=sim.message)
        r = result_msg(d)
        if sim.success:
            goal_handle.succeed()
        else:
            with self._lock:
                self._failed = True
            goal_handle.abort()
        self.get_logger().info(f"결과: {sim.message}")
        self.history.append((plan, r))
        return r


def result_msg(d: dict) -> Pack.Result:
    """make_result() dict → Pack.Result 메시지. 제어 노드에서도 그대로 쓸 수 있다."""
    r = Pack.Result()
    for k, v in d.items():
        if k == "placed_actual_min_corner_mm":
            v = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in v]
        setattr(r, k, v)
    return r


def _spin(node: Node) -> None:
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def perception_main(args=None) -> None:
    rclpy.init(args=args)
    _spin(FakePerception())


def pack_main(args=None) -> None:
    rclpy.init(args=args)
    _spin(FakePack())

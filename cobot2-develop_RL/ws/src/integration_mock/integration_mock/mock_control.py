"""가짜 제어 노드 (통합 테스트용). 로봇 없이 /pack Action 을 받아 단계 피드백을 보내고 결과를 돌려준다.
실제 robot_control 의 /pack Action Server 가 생기면 이 노드 대신 띄운다.

- Action /pack  packing_interfaces/action/Pack
  - goal.plan.items 를 배열 순서대로 "실행"한다 (물건마다 grasp → place 단계, step_sec 초씩 대기)
  - feedback: current_instance_id, completed_items, total_items, stage
  - 취소(계획의 cancel_goal_async · 음성 정지)를 받으면 지금 물건에서 멈춘다

실패 시험 (부분 재계획 확인용):
  fail_at:=N           N번째 물건(1부터)에서 실패. 0 이면 실패 없음 (기본)
  fail_reason:=GRASP_FAILED | PLACE_OFFSET | COLLISION | TIMEOUT
  fail_once:=true      처음 한 번만 실패 (재계획 후에는 성공, 기본 true)
"""
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from packing_interfaces.action import Pack

STAGES = ("grasp", "place")


class MockControl(Node):
    def __init__(self):
        super().__init__("mock_control")
        self.declare_parameter("step_sec", 0.5)
        self.declare_parameter("fail_at", 0)
        self.declare_parameter("fail_reason", "GRASP_FAILED")
        self.declare_parameter("fail_once", True)
        self._failed_once = False
        self._server = ActionServer(
            self, Pack, "/pack", execute_callback=self.execute,
            goal_callback=self.on_goal, cancel_callback=self.on_cancel,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info("[MOCK] 제어 준비 (/pack Action Server, 로봇 없음)")

    def on_goal(self, goal):
        plan = goal.plan
        if not plan.items:
            self.get_logger().warn("/pack goal 거부: plan.items 가 비어 있음")
            return GoalResponse.REJECT
        self.get_logger().info(f"/pack goal 받음: order_id={plan.order_id} box_id={plan.box_id} "
                               f"물건 {len(plan.items)}개 (재계획 {plan.replan_count}회째)")
        return GoalResponse.ACCEPT

    def on_cancel(self, _goal_handle):
        self.get_logger().warn("/pack 취소 요청 받음")
        return CancelResponse.ACCEPT

    def _fail_index(self):
        n = int(self.get_parameter("fail_at").value)
        if n <= 0 or (self.get_parameter("fail_once").value and self._failed_once):
            return 0
        return n

    def execute(self, goal_handle):
        plan = goal_handle.request.plan
        total, step = len(plan.items), float(self.get_parameter("step_sec").value)
        fail_at = self._fail_index()
        result = Pack.Result()
        fb = Pack.Feedback()
        fb.total_items = total
        for k, item in enumerate(plan.items, 1):
            for stage in STAGES:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.success, result.message = False, "[MOCK] 취소됨"
                    result.completed_count, result.failed_item_id, result.reason_code = k - 1, item.instance_id, "ABORTED"
                    self.get_logger().warn(f"/pack 취소: {k - 1}/{total}개 완료 후 멈춤")
                    return result
                fb.current_instance_id, fb.completed_items, fb.stage = item.instance_id, k - 1, stage
                goal_handle.publish_feedback(fb)
                self.get_logger().info(f"  [{k}/{total}] {item.product_id} ({item.instance_id}) {stage} "
                                       f"place_min_corner_mm=({item.placement_min_corner_mm.x:.0f}, "
                                       f"{item.placement_min_corner_mm.y:.0f}, {item.placement_min_corner_mm.z:.0f})")
                time.sleep(step)
                if k == fail_at and stage == ("grasp" if self._reason() == "GRASP_FAILED" else "place"):
                    self._failed_once = True
                    goal_handle.abort()
                    result.success, result.message = False, f"[MOCK] {self._reason()} (시험용 실패)"
                    result.completed_count, result.failed_item_id = k - 1, item.instance_id
                    result.reason_code, result.failed_instance_ids = self._reason(), [item.instance_id]
                    result.holding_item = False
                    if self._reason() == "PLACE_OFFSET":
                        # 상자 안에서 틀어짐: 계획이 재계획하려면 실제 위치가 필요 → 목표에서 5mm 밀린 것으로
                        p = item.placement_min_corner_mm
                        result.placed_actual_ids = [item.instance_id]
                        result.placed_actual_min_corner_mm = [Point(x=p.x + 5.0, y=p.y, z=p.z)]
                    self.get_logger().warn(f"/pack 실패: {result.message}, {k - 1}/{total}개 완료")
                    return result
        fb.completed_items, fb.stage = total, "done"
        goal_handle.publish_feedback(fb)
        goal_handle.succeed()
        result.success, result.message, result.completed_count = True, f"[MOCK] {total}개 적재 완료", total
        self.get_logger().info(f"/pack 완료: {result.message}")
        return result

    def _reason(self):
        return str(self.get_parameter("fail_reason").value)


def main():
    rclpy.init()
    node = MockControl()
    executor = MultiThreadedExecutor()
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

"""/pack 액션 서버 노드: 계획(④)이 보낸 적재 계획을 순서대로 실행한다.

  Action /pack  packing_interfaces/action/Pack
    goal     : PackingPlan (items 배열 순서 = 넣는 순서)
    feedback : current_instance_id · completed_items · total_items · stage (6단계 이름)
    result   : 계획 약속 (pack_result.make_result) — 성공 목록 · 실패 물건 · 단계 · 이유 · 쥐고 있는지

계획 부탁 (docs/계획-제어_분담_및_주고받는_데이터.md)
  1. goal 은 거부하지 않는다. 안 되면 수락한 뒤 abort 하고 result 에 이유를 채운다
  2. 쥔 채 실패하면 집은 자리에 내려놓고 보고한다 (robot.yaml pack.put_back_on_failure)
  3. 쥐는 방향(grip_axis_on_object · grip_axis_in_box)은 바꾸지 않는다
  4. 300 초 안에 result 를 보낸다 (pack.timeout_s 280 초에서 멈추고 TIMEOUT)

실행 (빌드 · source 후)
    # 1) 로봇 없이 (기본 dry_run=true): 계획을 받아 변환 · 안전 검사만 하고 결과를 돌려줌
    ros2 run robot_control pack_server
    # 2) 에뮬레이터 (sodvir 실행 후): 가상 그리퍼
    ros2 run robot_control pack_server --ros-args -p dry_run:=false
    # 3) 실제 로봇: Modbus 그리퍼 + 닿음 감지 (+ 손목 카메라 보정)
    ros2 run robot_control pack_server --ros-args -p dry_run:=false \\
        -p gripper_mode:=modbus -p place_force:=true -p vision:=on
    # 4) 계획 tool_push(손가락 자리 없음)를 '내려놓고 → 손가락 오므려 → 밀어 넣기' 로 (2026-11-29, finger_push.py)
    ros2 run robot_control pack_server --ros-args -p dry_run:=false -p gripper_mode:=modbus \\
        -p finger_push:=line          # off(기본) | line | force, -p finger_push_short_mm:=2.0
    통합 mock 과 함께 쓸 때는 mock_control 을 띄우지 않는다 (같은 /pack 이름)

노드 구조
  pack_server      : 액션 서버. MultiThreadedExecutor 로 돌려 실행 중에도 취소 요청을 받는다
  pack_server_dsr  : 두산 API 전용 노드 (DR_init 에 등록). DSR_ROBOT2 가 부를 때마다 직접 spin 하므로
                     executor 에 넣지 않는다. 손목 카메라 구독도 이 노드에 붙는다 (wrist_camera.py)
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Callable

from .dsr_safe import SafetyError
from .executor import execute_steps
from .grasp_geometry import GraspError
from .gripper import GripperError
from .motion_steps import GRIPPER_GRIP, GRIPPER_OPEN, PLACE, MotionConfig, Step, describe, \
    put_back_steps
from .pack_plan import GoalPlan
from .pack_result import STAGES, PackFailure, make_result
from .pick_test import PlannedPick, execute_pick
from .reach import ArmModel, horizontal_distance_mm, max_tcp_z_mm
from .robot import MotionError
from .run_log import RunTimer, append_run
from .vision_refine import VisionError


class Canceled(Exception):
    """계획이 goal 취소를 요청함."""


class PackTimeout(Exception):
    """pack.timeout_s 를 넘김."""


# ---------------------------------------------------------------- 단계마다 확인
class StepWatcher:
    """execute_steps 의 on_step. 단계를 실행하기 직전에 취소 · 시간을 확인하고 진행을 보고한다.

    holding: 잡기 단계를 지나 놓기에서 그리퍼를 열기 전까지 True (실패 시 holding_item)
    """

    def __init__(self, deadline: float, is_canceled: Callable[[], bool],
                 report: Callable[[str], None], now: Callable[[], float] = time.monotonic):
        self._deadline, self._is_canceled = deadline, is_canceled
        self._report, self._now = report, now
        self.stage = STAGES[0]
        self.holding = False
        self._previous: Step | None = None

    def __call__(self, step: Step) -> None:
        prev = self._previous
        if prev is not None and prev.kind == GRIPPER_GRIP:
            self.holding = True                       # 바로 앞 잡기 단계가 성공했음
        if prev is not None and prev.kind == GRIPPER_OPEN and prev.stage == PLACE:
            self.holding = False                      # 상자 안에서 그리퍼를 열었음
        if self._is_canceled():
            raise Canceled()
        if self._now() > self._deadline:
            raise PackTimeout()
        if step.stage and step.stage != self.stage:
            self.stage = step.stage
            self._report(step.stage)
        self._previous = step

    def finish(self) -> None:
        """마지막 단계까지 끝남 (마지막 단계 뒤의 상태를 반영)."""
        prev = self._previous
        if prev is not None and prev.kind == GRIPPER_OPEN and prev.stage == PLACE:
            self.holding = False


# ---------------------------------------------------------------- goal 1개 실행
@dataclass
class RunOutcome:
    result: dict
    canceled: bool


class GoalRunner:
    """GoalPlan 을 로봇으로 실행하고 result dict 를 만든다. robot 이 None 이면 dry run."""

    def __init__(self, cfg: dict, robot=None, gripper=None, camera=None,
                 log: Callable[[str], None] = print, now: Callable[[], float] = time.monotonic):
        self.cfg, self.robot, self.gripper, self.camera = cfg, robot, gripper, camera
        self.log, self.now = log, now
        self.motion_cfg = MotionConfig.from_config(cfg)
        self.sim_step_s = 0.0          # dry run 에서 단계마다 기다릴 시간 (취소 · 시간 초과 시험용)

    @property
    def dry_run(self) -> bool:
        return self.robot is None

    def run(self, goal: GoalPlan, is_canceled: Callable[[], bool],
            feedback: Callable[[str, int, str], None]) -> RunOutcome:
        """feedback(instance_id, completed_count, stage)."""
        deadline = self.now() + float(self.cfg['pack']['timeout_s'])
        completed: list[str] = []
        failure: PackFailure | None = None
        canceled = False
        for pick in goal.picks:
            watcher = StepWatcher(deadline, is_canceled,
                                  lambda stage, p=pick: feedback(p.name, len(completed), stage),
                                  self.now)
            feedback(pick.name, len(completed), STAGES[0])
            count = f'{len(completed) + 1}/{len(goal.task_ids)}'
            self.log(f'===== [{count}] {pick.name} ({pick.task.product_id})')
            try:
                try:
                    self._run_pick(pick, watcher)
                except MotionError as e:
                    if e.code != 'GRASP_FAILED' or pick.alt is None or self.dry_run:
                        raise
                    self.log(f'  쥔 폭이 안 맞음 → 손을 벌리고 위로 뺀 뒤 다른 변으로 다시 집기 ({e})')
                    self._retreat_open(pick)
                    pick = pick.alt                   # 실행 기록 · 실패 보고도 대체 집기 기준
                    self._run_pick(pick, watcher)
                completed.append(pick.name)
                self.log(f'===== {pick.name} 성공')
                continue
            except Canceled:
                failure, canceled = self._failure(pick, watcher, 'CANCELED', '취소 요청'), True
            except PackTimeout:
                failure = self._failure(pick, watcher, 'TIMEOUT',
                                        f"{self.cfg['pack']['timeout_s']:.0f} 초 넘김")
            except (MotionError, SafetyError, GripperError, VisionError, GraspError) as e:
                if is_canceled():                     # 정지 서비스로 멈춰 생긴 이동 실패
                    failure, canceled = self._failure(pick, watcher, 'CANCELED', '취소 요청'), True
                else:
                    code = getattr(e, 'code', 'ABORTED')
                    failure = self._failure(pick, watcher, code, str(e), getattr(e, 'stage', ''))
            self.log(f'===== {pick.name} 실패: {failure.reason_code} ({failure.message})')
            break
        if failure is None and goal.failure is not None:
            failure = goal.failure                    # 미리 검사에서 안 된 물건 (앞 물건은 다 놓음)
            self.log(f'===== {failure.instance_id} 미리 검사 실패: {failure.message}')
        if failure is not None and failure.holding_item and not canceled:
            failure = self._put_back(goal, failure)
        return RunOutcome(make_result(goal.task_ids, completed, failure), canceled)

    # ------------------------------------------------ 내부
    def _run_pick(self, pick: PlannedPick, watcher: StepWatcher) -> None:
        if self.dry_run:
            for step in pick.steps:
                watcher(step)
                self.log('   ' + describe(step))
                if self.sim_step_s > 0:
                    time.sleep(self.sim_step_s)
        else:
            execute_pick(pick, self.robot, self.gripper, self.camera, self.cfg, self.log, watcher)
        watcher.finish()

    def _retreat_open(self, pick: PlannedPick) -> None:
        """잡기 실패 뒤: 그리퍼를 벌리고 집는 자리 위 접근점까지 곧게 올라간다 (옆 물건을 쓸지 않게)."""
        from .motion_steps import MOVE_LINE
        steps = [Step('↑ 벌리기 (다시 집기 전)', GRIPPER_OPEN, width_mm=pick.task.open_width_mm, stage='grasp'),
                 Step('↑ 접근점으로 (다시 집기 전)', MOVE_LINE, tuple(pick.task.poses['pre_grasp']),
                      self.motion_cfg.slow_vel_mm_s, stage='grasp')]
        execute_steps(steps, self.robot, self.gripper, float(self.cfg['gripper']['grip_check_tol_mm']), self.log)

    @staticmethod
    def _failure(pick: PlannedPick, watcher: StepWatcher, code: str, message: str,
                 stage: str = '') -> PackFailure:
        return PackFailure.from_error(pick.name, stage if stage in STAGES else watcher.stage, code,
                                      message, watcher.holding)

    def _put_back(self, goal: GoalPlan, failure: PackFailure) -> PackFailure:
        """쥔 채 실패: 집은 자리에 다시 내려놓는다. 성공하면 holding_item = False."""
        if self.dry_run or not self.cfg['pack']['put_back_on_failure']:
            return failure
        pick = next(p for p in goal.picks if p.name == failure.instance_id)
        from_box = failure.stage in ('pre_place', 'place', 'retreat')
        steps = put_back_steps(pick.task, self.motion_cfg, from_box)
        self.log(f'쥔 채 실패 → {pick.name} 를 집은 자리에 내려놓기')
        try:
            execute_steps(steps, self.robot, self.gripper,
                          float(self.cfg['gripper']['grip_check_tol_mm']), self.log)
        except (MotionError, GripperError) as e:
            self.log(f'내려놓기 실패 → 물건을 쥔 채 보고 (사람이 확인): {e}')
            return failure
        return PackFailure(failure.instance_id, failure.stage, failure.reason_code,
                           failure.message + ' (집은 자리에 내려놓음)', False)


def lift_up(robot, cfg: dict, log: Callable[[str], None] = print) -> bool:
    """지금 자리에서 위로만 fail_lift_mm 든다 (팔 높이 한도까지). 이미 높으면 움직이지 않는다."""
    x, y, z, *rest = robot.current_posx()
    limit = max_tcp_z_mm(horizontal_distance_mm(x, y), ArmModel.from_config(cfg)) - 5.0
    target = min(z + float(cfg['pack'].get('fail_lift_mm', 150.0)), limit)
    if target <= z + 1.0:
        return False
    log(f'실패 → 위로 {target - z:.0f} mm 든 뒤 home')
    robot.move_line_to([x, y, target, *rest], float(cfg['pack'].get('fail_lift_mm_s', 50.0)), 'home')
    return True


# ---------------------------------------------------------------- ROS 노드
def result_to_msg(result: dict):
    from geometry_msgs.msg import Point
    from packing_interfaces.action import Pack

    msg = Pack.Result()
    for key in ('success', 'message', 'completed_count', 'completed_instance_ids', 'failed_item_id',
                'failed_stage', 'reason_code', 'holding_item', 'failed_instance_ids',
                'placed_actual_ids'):
        setattr(msg, key, result[key])
    msg.placed_actual_min_corner_mm = [Point(x=float(x), y=float(y), z=float(z))
                                       for x, y, z in result['placed_actual_min_corner_mm']]
    return msg


class PackServer:
    """/pack 액션 서버. 한 번에 goal 1개만 실행 (실행 중 새 goal 은 수락 후 바로 abort)."""

    def __init__(self, node, cfg: dict, runner: GoalRunner, robot=None):
        from rclpy.action import ActionServer, CancelResponse, GoalResponse
        from rclpy.callback_groups import ReentrantCallbackGroup
        from packing_interfaces.action import Pack

        self._node, self._cfg, self._runner, self._robot = node, cfg, runner, robot
        self._log = node.get_logger()
        self._busy = threading.Lock()
        self._cancel_ok = CancelResponse.ACCEPT
        self._server = ActionServer(
            node, Pack, cfg['pack']['action_name'], execute_callback=self.execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT, cancel_callback=self.on_cancel,
            callback_group=ReentrantCallbackGroup())
        mode = '로봇 없이 (dry_run)' if runner.dry_run else '로봇 실행'
        self._log.info(f"{cfg['pack']['action_name']} 액션 서버 준비 — {mode}, "
                       f"손목 카메라 보정 {'on' if runner.camera is not None else 'off'}")

    def on_cancel(self, _goal_handle):
        self._log.warn('/pack 취소 요청 → 지금 동작 정지')
        if self._robot is not None:
            self._robot.stop()
        return self._cancel_ok

    def execute(self, goal_handle):
        from packing_interfaces.action import Pack

        from .pack_plan import plan_goal

        plan = goal_handle.request.plan
        ids = [it.instance_id for it in plan.items]
        self._log.info(f'/pack goal: order_id={plan.order_id} 물건 {len(ids)} 개 '
                       f'(재계획 {plan.replan_count} 회째) {ids}')
        if not self._busy.acquire(blocking=False):
            failure = PackFailure(ids[0], STAGES[0], 'ABORTED', '다른 goal 실행 중') if ids else None
            goal_handle.abort()
            return result_to_msg(make_result(ids, [], failure))
        try:
            goal = plan_goal(plan, self._cfg)
            if goal.box_frame is not None:
                self._log.info(f'상자: {plan.box_id} → {goal.box_frame.describe()}')
            for text in goal.warnings:
                self._log.warn(f'[계획 확인] {text}')
            if goal.failure is not None:
                bad = goal.failure
                self._log.warn(f'미리 검사: {bad.instance_id} 안 됨 → 앞 {len(goal.picks)} 개만 실행 후 '
                               f'보고 ({bad.reason_code}: {bad.message})')

            def send_feedback(instance_id: str, done: int, stage: str) -> None:
                fb = Pack.Feedback()
                fb.current_instance_id, fb.completed_items = instance_id, done
                fb.total_items, fb.stage = len(ids), stage
                goal_handle.publish_feedback(fb)

            timer = RunTimer()
            outcome = self._runner.run(goal, lambda: goal_handle.is_cancel_requested, send_feedback)
            result = outcome.result
            self._record(plan, ids, result, outcome.canceled, timer)
            done = f"{result['completed_count']}/{len(ids)}"
            self._log.info(f"/pack 결과: {result['message']} ({done})")
            if outcome.canceled:
                goal_handle.canceled()
            elif result['success']:
                goal_handle.succeed()
            else:
                goal_handle.abort()
            self._go_home(outcome.canceled, failed=not result['success'])
            return result_to_msg(result)
        finally:
            self._busy.release()

    def _record(self, plan, ids: list[str], result: dict, canceled: bool, timer) -> None:
        """goal 1개 = 실행 기록 1줄."""
        params = {'order_id': plan.order_id, 'replan': int(plan.replan_count), 'items': len(ids),
                  'dry_run': self._runner.dry_run, 'vision': self._runner.camera is not None}
        done = f"{result['completed_count']}/{len(ids)}"
        if canceled:
            text = f'취소 {done}'
        elif result['success']:
            text = f'성공 {done}'
        else:
            text = (f"실패 {done} ({result['failed_item_id']} {result['failed_stage']} "
                    f"{result['reason_code']})")
        path = append_run(self._cfg, 'pack_server', params, text, timer.elapsed_s,
                          when=timer.started_at, warn=self._log.warn)
        if path is not None:
            self._log.info(f'실행 기록: {path}')

    def _go_home(self, canceled: bool, failed: bool = False) -> None:
        """Home 으로. 실패했으면 상자 · 물건에 걸리지 않게 먼저 똑바로 위로 든다 (못 들면 움직이지 않음).
        취소(정지)는 pack.home_after_cancel 이 true 일 때만 (시뮬 true, 실제 로봇은 제어 파트와 정할 것 — 사람이 멈춘 뒤 저절로 움직이면 위험)."""
        pack = self._cfg['pack']
        if self._robot is None or not pack['home_after_goal'] or (canceled and not pack.get('home_after_cancel', False)):
            return
        try:
            if failed or canceled:
                lift_up(self._robot, self._cfg, self._log.info)
            self._robot.move_home()
        except MotionError as e:
            self._log.error(f'home 이동 실패: {e}')


def main(args=None) -> None:
    import rclpy
    from rclpy.executors import MultiThreadedExecutor

    from .config import load_config
    from .pick_test import apply_overrides, as_switch, declare_params
    from .robot import create_dsr_node, setup_dr_init

    cfg = load_config()
    robot_id = cfg['robot']['id']
    setup_dr_init(robot_id, cfg['robot']['model'])
    rclpy.init(args=args)
    dsr_node = create_dsr_node('pack_server_dsr', robot_id)
    node = rclpy.create_node('pack_server')
    log = node.get_logger().info
    robot = None
    try:
        declare_params(node, (('dry_run', True), ('gripper_mode', ''), ('place_force', ''),
                              ('tcp', ''), ('vision', ''), ('sim_step_s', 0.0),
                              ('timeout_s', 0.0), ('finger_push', 'off'),
                              ('finger_push_short_mm', 2.0)))
        param = lambda name: node.get_parameter(name).value  # noqa: E731
        cfg = apply_overrides(cfg, param('gripper_mode'), param('place_force'), param('tcp'),
                              param('vision'))
        # 2026-11-29 개선 4: 계획 tool_push 를 손가락으로 밀어 넣기 (finger_push.py). robot.yaml 은 그대로
        cfg['finger_push'] = {'mode': str(param('finger_push') or 'off').lower(),
                              'short_mm': float(param('finger_push_short_mm') or 0.0)}
        if cfg['finger_push']['mode'] != 'off':
            log(f"손가락 밀기 켬: finger_push={cfg['finger_push']['mode']} "
                f"(덜 밀기 {cfg['finger_push']['short_mm']:.0f} mm) → tool_push 물건은 "
                '내려놓을 자리에 놓고 손가락을 오므려 밀어 넣음. 비상정지 옆에서 시험')
        if float(param('timeout_s') or 0) > 0:          # 시험용: pack.timeout_s 바꾸기
            cfg['pack']['timeout_s'] = float(param('timeout_s'))
        if as_switch(param('dry_run')) is not False:
            log('dry_run=true → 로봇을 움직이지 않고 계획 확인 결과만 돌려줍니다. '
                '움직이려면 -p dry_run:=false')
            runner = GoalRunner(cfg, log=log)
            runner.sim_step_s = float(param('sim_step_s') or 0)   # 시험용: 단계마다 기다림
        else:
            robot, runner = _ready_robot(cfg, dsr_node, log)
        PackServer(node, cfg, runner, robot)
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (MotionError, GripperError) as e:
        node.get_logger().error(f'준비 실패: {e}')
    except KeyboardInterrupt:
        if robot is not None:
            robot.stop()
    finally:
        node.destroy_node()
        dsr_node.destroy_node()
        rclpy.try_shutdown()


def _ready_robot(cfg: dict, dsr_node, log):
    """두산 서비스 준비 → TCP → 그리퍼 → home. (robot, GoalRunner)."""
    from .gripper import make_gripper
    from .pick_test import make_camera
    from .robot import DoosanRobot, RobotSettings

    robot = DoosanRobot(dsr_node, RobotSettings.from_config(cfg), log)
    gripper = make_gripper(cfg, robot.gripper_functions(), log)
    camera = make_camera(cfg, dsr_node) if cfg['vision']['enabled'] else None
    robot.prepare()
    gripper.setup()
    robot.move_home()
    return robot, GoalRunner(cfg, robot, gripper, camera, log)


if __name__ == '__main__':
    main()

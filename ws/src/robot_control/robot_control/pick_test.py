"""집기 · 넣기 시험: 작업대 위 과자를 하나씩 집어서
    target=table : 들어 올렸다가 같은 자리에 다시 내려놓는다 (집기 시험)
    target=box   : 상자 안 정해진 자리에 넣는다 (robot.yaml box_layout, 큰 것 먼저. 몽쉘은 사람이 먼저 넣어 둠)

실행 (빌드 · source 후)
    # 1) 로봇 없이 계획만 출력 (기본값: dry_run=true → 로봇을 움직이지 않음)
    ros2 run robot_control pick_test
    ros2 run robot_control pick_test --ros-args -p item:=oreo
    # 2) 에뮬레이터 (sodvir 실행 후): 가상 그리퍼, 힘 제어 끔
    ros2 run robot_control pick_test --ros-args -p item:=oreo -p dry_run:=false
    # 3) 실제 로봇 (sodreal 실행 후): Modbus 그리퍼, 놓을 때 힘 제어
    ros2 run robot_control pick_test --ros-args -p item:=oreo -p dry_run:=false \
        -p gripper_mode:=modbus -p place_force:=true
    # 4) 상자에 넣기 (몽쉘을 먼저 상자 안 로봇 쪽 벽에 붙여 눕혀 넣어 둔 뒤, 최소 모서리 (0, 6))
    ros2 run robot_control pick_test --ros-args -p target:=box -p dry_run:=false \
        -p gripper_mode:=modbus -p place_force:=true

파라미터
    target       : table | box (기본 table)
    item         : oreo | pepero | mychew | all (기본 all = 집을 수 있는 3종, box 면 넣는 순서대로)
    dry_run      : true 면 계획 · 안전 검사 결과만 출력 (기본 true)
    gripper_mode : '' 이면 robot.yaml 값 (virtual | digital | modbus)
    place_force  : '' 이면 robot.yaml 값, 'true' / 'false'
    tcp          : '' 이면 robot.yaml 값, 'none' 이면 set_tcp 건너뜀 (에뮬레이터에 TCP 가 없을 때만)
"""
from __future__ import annotations

import copy
from dataclasses import dataclass

from .box_layout import BoxSpec, place_target_in_box, placements_from_config
from .config import load_config
from .dsr_safe import SafetyError, SafetyLimits, check_task
from .executor import execute_steps
from .grasp_geometry import (GraspConfig, GraspError, build_pick_place_task,
                             local_obstacle_top_mm, put_back_target)
from .gripper import GripperError
from .motion_steps import MotionConfig, Step, describe, pick_place_steps
from .robot import MotionError
from .task import PickPlaceTask, items_from_config

PICKABLE_DEFAULT = ('oreo', 'pepero', 'mychew')


@dataclass
class PlannedPick:
    name: str
    task: PickPlaceTask
    steps: list[Step]


# ---------------------------------------------------------------- 계획 (로봇 없이)
TARGET_TABLE = 'table'
TARGET_BOX = 'box'


def plan_pick_tests(cfg: dict, names: list[str],
                    target: str = TARGET_TABLE) -> tuple[list[PlannedPick], list[str]]:
    """물건마다 놓을 자리 → 자세 6개 → 안전 검사 → 단계 목록. (통과 목록, 거절 사유 목록)."""
    items = items_from_config(cfg)
    grasp_cfg = GraspConfig.from_config(cfg)
    limits = SafetyLimits.from_config(cfg)
    motion_cfg = MotionConfig.from_config(cfg)
    place_for = place_finder(cfg, target, grasp_cfg)
    neighbor_gap = float(cfg['approach']['neighbor_gap_mm'])
    box_wall_top = BoxSpec.from_config(cfg).wall_top_z_mm if target == TARGET_BOX else None
    place_hub = 'box_hub' if target == TARGET_BOX else 'table_hub'

    planned, rejected = [], []
    for name in names:
        item = items[name]
        # 집는 쪽: 바로 옆 물건만 넘으면 됨 / 놓는 쪽: 상자면 상자 벽, 제자리면 집는 쪽과 같음
        pick_obstacle = local_obstacle_top_mm(item, list(items.values()), grasp_cfg, neighbor_gap)
        place_obstacle = box_wall_top if box_wall_top is not None else pick_obstacle
        try:
            task = build_pick_place_task(item, place_for(item), pick_obstacle, place_obstacle,
                                         grasp_cfg, pick_hub='table_hub', place_hub=place_hub)
            check_task(task, limits)
            steps = pick_place_steps(task, motion_cfg)
        except (GraspError, SafetyError, ValueError) as e:
            rejected.append(f'{name}: {e}')
            continue
        planned.append(PlannedPick(name, task, steps))
    return planned, rejected


def place_finder(cfg: dict, target: str, grasp_cfg: GraspConfig):
    """물건 → 놓을 자리 함수. table: 제자리, box: 상자 안 정해진 자리."""
    if target == TARGET_TABLE:
        return lambda item: put_back_target(item, grasp_cfg)
    if target != TARGET_BOX:
        raise ValueError(f'target 은 table 또는 box: {target!r}')
    box = BoxSpec.from_config(cfg)
    layout = {p.name: p for p in placements_from_config(cfg)}

    def in_box(item):
        if item.name not in layout:
            raise ValueError(f'box_layout 에 {item.name} 자리가 없음')
        return place_target_in_box(item, layout[item.name], box)
    return in_box


def selected_names(cfg: dict, item_param: str, target: str = TARGET_TABLE) -> list[str]:
    """시험할 물건 목록. box 의 all 은 box_layout 에 적힌 넣는 순서 (큰 것 먼저)."""
    if item_param == 'all':
        if target == TARGET_BOX:
            return [p.name for p in placements_from_config(cfg)]
        return list(PICKABLE_DEFAULT)
    if item_param not in cfg['items']:
        raise ValueError(f'item 은 {list(cfg["items"])} 또는 all: {item_param!r}')
    return [item_param]


def apply_overrides(cfg: dict, gripper_mode: str, place_force: str, tcp: str = '') -> dict:
    """ROS 파라미터로 받은 값을 설정에 덮어쓴다 (원본은 그대로).

    tcp: '' 이면 robot.yaml 값, 'none' 이면 set_tcp 를 건너뜀 (에뮬레이터용)
    """
    cfg = copy.deepcopy(cfg)
    if gripper_mode:
        cfg['gripper']['mode'] = gripper_mode
    if place_force:
        cfg['place_force']['enabled'] = place_force.lower() == 'true'
    if tcp:
        cfg['robot']['tcp'] = '' if tcp.lower() == 'none' else tcp
    return cfg


def print_plan(planned: list[PlannedPick], rejected: list[str], cfg: dict, log) -> None:
    log(f"그리퍼 모드: {cfg['gripper']['mode']} / 놓을 때 힘 제어: {cfg['place_force']['enabled']}")
    for reason in rejected:
        log(f'[거절] {reason}')
    for pick in planned:
        log(f'== {pick.name} ({pick.task.product_id}) 벌림 {pick.task.open_width_mm:.0f} · '
            f'파지 {pick.task.grip_width_mm:.0f} mm · 힘 {pick.task.grip_force_n:.0f} N')
        for step in pick.steps:
            log('   ' + describe(step))


# ---------------------------------------------------------------- 실행 (로봇)
def run_on_robot(planned: list[PlannedPick], cfg: dict, node, log) -> None:
    from .gripper import make_gripper
    from .robot import DoosanRobot, RobotSettings

    robot = DoosanRobot(node, RobotSettings.from_config(cfg), log)
    gripper = make_gripper(cfg, robot.gripper_functions(), log)
    grip_tol = float(cfg['gripper']['grip_check_tol_mm'])
    try:
        robot.prepare()          # 두산 서비스 준비 대기 → set_tcp (그리퍼 Modbus 도 두산 서비스를 쓰므로 먼저)
        gripper.setup()
        robot.move_home()
        for pick in planned:
            run_one(pick, robot, gripper, grip_tol, log)
        robot.move_home()
    except KeyboardInterrupt:
        log('중단 요청 → 로봇 정지')
        robot.stop()
        raise


def run_one(pick: PlannedPick, robot, gripper, grip_tol: float, log) -> None:
    """물건 1개. 실패하면 그리퍼를 열고 물건 위로 빠진 뒤 다음 물건으로 넘어간다."""
    log(f'===== {pick.name} 시작')
    try:
        robot.check_reachable(pick.task)
        execute_steps(pick.steps, robot, gripper, grip_tol, log)
        log(f'===== {pick.name} 성공')
    except (MotionError, SafetyError, GripperError) as e:
        log(f'===== {pick.name} 실패: {e}')
        recover_above(pick, robot, gripper, log)


def recover_above(pick: PlannedPick, robot, gripper, log) -> None:
    """실패 후 안전하게: 그리퍼 열기 → 잡는 자리 위(pre_grasp)로 수직 상승."""
    try:
        gripper.open(pick.task.open_width_mm)
        robot.move_line_to(pick.task.poses['pre_grasp'], 20.0, '실패 후 상승')
    except Exception as e:  # 복구도 실패하면 사람이 봐야 함
        log(f'복구 실패 → 사람이 확인하세요: {e}')


# ---------------------------------------------------------------- 진입점
def main(args=None) -> None:
    import rclpy

    from .robot import create_dsr_node, setup_dr_init

    cfg = load_config()
    robot_id = cfg['robot']['id']
    setup_dr_init(robot_id, cfg['robot']['model'])
    # rclpy 기본 Ctrl+C 처리를 그대로 쓴다. DSR_ROBOT2 는 응답을 시간 제한 없이 기다리므로,
    # 기본 처리기가 없으면 Ctrl+C 로 기다림을 깨울 수 없다. 정지 서비스는 robot.stop() 이 새 연결로 부른다.
    rclpy.init(args=args)
    node = create_dsr_node('pick_test', robot_id)
    log = node.get_logger().info
    try:
        for name, default in (('target', TARGET_TABLE), ('item', 'all'), ('dry_run', True),
                              ('gripper_mode', ''), ('place_force', ''), ('tcp', '')):
            node.declare_parameter(name, default)
        param = lambda name: node.get_parameter(name).value  # noqa: E731
        cfg = apply_overrides(cfg, param('gripper_mode'), param('place_force'), param('tcp'))
        target = param('target')
        names = selected_names(cfg, param('item'), target)
        planned, rejected = plan_pick_tests(cfg, names, target)
        log(f'target: {target}' + (' (몽쉘을 상자 안 로봇 쪽 벽에 붙여 (0, 6)에 먼저 넣어 두세요)'
                                   if target == TARGET_BOX else ''))
        print_plan(planned, rejected, cfg, log)
        if param('dry_run'):
            log('dry_run=true → 로봇을 움직이지 않습니다. 움직이려면 -p dry_run:=false')
            return
        run_on_robot(planned, cfg, node, log)
    except (MotionError, GripperError) as e:     # 준비 · home 단계 실패 (물건별 실패는 run_one 이 처리)
        node.get_logger().error(f'중단: {e}')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

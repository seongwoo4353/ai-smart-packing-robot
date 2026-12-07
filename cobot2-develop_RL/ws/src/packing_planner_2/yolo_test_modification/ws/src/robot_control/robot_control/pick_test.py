"""집기 · 넣기 시험: 작업대 위 과자를 하나씩 집어서
    target=table : 들어 올렸다가 같은 자리에 다시 내려놓는다 (집기 시험)
    target=box   : 상자 안 정해진 자리에 넣는다 (robot.yaml box_layout, 큰 것 먼저)

물건 위치를 어디서 받나 (source)
    config      : robot.yaml items 고정값 (사진 배치)
    perception  : 인지 서비스 /perception/objects 의 SceneObject
                  (실제 인지 노드 또는 ros2 run integration_mock mock_perception)

손목 카메라 보정 (vision, source 와 상관없이 쓸 수 있음)
    off : 받은 위치 그대로 집는다
    on  : 물건 위 촬영 자세에서 깊이 영상 1장 → 실제 중심 · 회전으로 자세를 다시 계산한 뒤 집는다

실행 (빌드 · source 후)
    # 1) 로봇 없이 계획만 출력 (기본값: dry_run=true → 로봇을 움직이지 않음)
    ros2 run robot_control pick_test
    ros2 run robot_control pick_test --ros-args -p item:=oreo
    # 2) 에뮬레이터 (sodvir 실행 후): 가상 그리퍼, 힘 제어 끔
    ros2 run robot_control pick_test --ros-args -p item:=oreo -p dry_run:=false
    # 3) 실제 로봇 (sodreal 실행 후): Modbus 그리퍼, 놓을 때 힘 제어
    ros2 run robot_control pick_test --ros-args -p item:=oreo -p dry_run:=false \
        -p gripper_mode:=modbus -p place_force:=true
    # 4) 상자에 넣기 (빈 상자, robot.yaml box_layout 자리)
    ros2 run robot_control pick_test --ros-args -p target:=box -p dry_run:=false \
        -p gripper_mode:=modbus -p place_force:=true
    # 5) 인지 결과로 집기 (먼저 인지 노드 또는 ros2 run integration_mock mock_perception)
    ros2 run robot_control pick_test --ros-args -p source:=perception
    # 6) 인지 + 손목 카메라 보정 (실제 로봇 + RealSense)
    ros2 run robot_control pick_test --ros-args -p source:=perception -p vision:=on \
        -p dry_run:=false -p gripper_mode:=modbus -p place_force:=true

파라미터
    source       : config | perception (기본 config)
    vision       : '' 이면 robot.yaml vision.enabled, 'on' / 'off'
    target       : table | box (기본 table)
    item         : oreo | pepero | mychew | all (기본 all). perception 이면 그 종류만 고름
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
from .dsr_safe import SafetyError, SafetyLimits, check_task, pose_problems
from .executor import execute_steps
from .grasp_geometry import (GraspConfig, GraspError, build_pick_place_task,
                             local_obstacle_top_mm, put_back_target)
from .grip_probe import GripForceProbe
from .gripper import GripperError
from .motion_steps import (MotionConfig, Step, after_look_steps, describe, look_steps,
                           pick_place_steps)
from .robot import MotionError
from .task import ItemSpec, PickPlaceTask, PlaceTarget, items_from_config
from .vision_refine import (VisionConfig, VisionError, depth_to_base_points, depth_to_mm,
                            look_posx, look_wrist_candidates, refine_item, refined_item)

PICKABLE_DEFAULT = ('oreo', 'pepero', 'mychew')
SOURCE_CONFIG = 'config'
SOURCE_PERCEPTION = 'perception'
SOURCE_CAMERA = 'camera'
TARGET_TABLE = 'table'
TARGET_BOX = 'box'


@dataclass
class PlannedPick:
    """물건 1개 실행 계획. 카메라 보정 뒤 다시 계산할 수 있게 입력값도 같이 둔다."""
    name: str
    task: PickPlaceTask
    steps: list[Step]
    item: ItemSpec | None = None
    place: PlaceTarget | None = None
    pick_obstacle_mm: float = 0.0
    place_obstacle_mm: float = 0.0
    look: list[float] | None = None      # 카메라 보정 촬영 자세 (vision on 일 때만)
    alt: 'PlannedPick | None' = None     # 2026-12-02: 쥔 폭이 안 맞으면 다른 변을 쥐는 대체 집기 (pack_plan.alt_pick)


# ---------------------------------------------------------------- 계획 (로봇 없이)
def plan_pick_tests(cfg: dict, names: list[str], target: str = TARGET_TABLE,
                    vision: bool | None = None) -> tuple[list[PlannedPick], list[str]]:
    """robot.yaml items 고정값으로 계획. (통과 목록, 거절 사유 목록)."""
    items = items_from_config(cfg)
    return plan_picks(cfg, [items[name] for name in names], list(items.values()), target, vision)


def plan_picks(cfg: dict, picks: list[ItemSpec], table_items: list[ItemSpec],
               target: str = TARGET_TABLE,
               vision: bool | None = None) -> tuple[list[PlannedPick], list[str]]:
    """물건마다 놓을 자리 → 자세 6개 → 안전 검사 → 단계 목록.

    picks       : 집을 물건 (이 순서대로)
    table_items : 작업대 위 모든 물건 (집는 자리 옆 장애물 높이 계산용)
    vision      : 촬영 자세를 넣을지. None 이면 robot.yaml vision.enabled
    """
    if vision is None:
        vision = bool(cfg['vision']['enabled'])
    grasp_cfg = GraspConfig.from_config(cfg)
    limits = SafetyLimits.from_config(cfg)
    motion_cfg = MotionConfig.from_config(cfg)
    vision_cfg = VisionConfig.from_config(cfg) if vision else None
    place_for = place_finder(cfg, target, grasp_cfg)
    neighbor_gap = float(cfg['approach']['neighbor_gap_mm'])
    box_wall_top = BoxSpec.from_config(cfg).wall_top_z_mm if target == TARGET_BOX else None
    place_hub = 'box_hub' if target == TARGET_BOX else 'table_hub'

    planned, rejected = [], []
    for item in picks:
        # 집는 쪽: 바로 옆 물건만 넘으면 됨 / 놓는 쪽: 상자면 상자 벽, 제자리면 집는 쪽과 같음
        pick_obstacle = local_obstacle_top_mm(item, table_items, grasp_cfg, neighbor_gap)
        place_obstacle = box_wall_top if box_wall_top is not None else pick_obstacle
        try:
            place = place_for(item)
            task = build_pick_place_task(item, place, pick_obstacle, place_obstacle,
                                         grasp_cfg, pick_hub='table_hub', place_hub=place_hub)
            check_task(task, limits)
            pick = PlannedPick(item.name, task, pick_place_steps(task, motion_cfg), item, place,
                               pick_obstacle, place_obstacle)
            if vision_cfg is not None:
                add_look_pose(pick, limits, vision_cfg, motion_cfg)
        except (GraspError, SafetyError, VisionError, ValueError) as e:
            rejected.append(f'{item.name}: {e}')
            continue
        planned.append(pick)
    return planned, rejected


def add_look_pose(pick: PlannedPick, limits: SafetyLimits, vision_cfg: VisionConfig,
                  motion_cfg: MotionConfig) -> None:
    """카메라 보정용 촬영 자세를 넣고, 단계를 '촬영 → (보정) → 잡기' 로 바꾼다.

    시도 순서: 손목 yaw (카메라 가운데) → 손목 yaw + 180° (카메라 가운데) → 손끝을 물건 바로 위.
    모두 안 되면 마지막 이유로 실패.
    """
    first, flipped = look_wrist_candidates(pick.item)
    tries = [(first, True), (flipped, True), (first, False)]
    error = None
    for wrist, centered in tries:
        try:
            look = look_posx(pick.item, wrist, pick.task.poses['pre_grasp'][2], vision_cfg,
                             limits.arm, centered)
        except VisionError as e:
            error = e
            continue
        problems = pose_problems(look, limits)
        if not problems:
            break
        code, why = problems[0]
        error = SafetyError(code, 'pre_grasp', f'{pick.name} 촬영 자세: {why}')
    else:
        raise error
    pick.look = look
    # dry run 출력용 (실행할 때는 보정한 자세로 after_look_steps 를 다시 만든다)
    pick.steps = look_steps(pick.task, look, motion_cfg) + after_look_steps(pick.task, motion_cfg)


def replan_with_item(pick: PlannedPick, item: ItemSpec, cfg: dict) -> PlannedPick:
    """카메라로 보정한 물건 위치로 자세 6개를 다시 계산하고 안전 검사를 다시 한다."""
    grasp_cfg = GraspConfig.from_config(cfg)
    task = build_pick_place_task(item, pick.place, pick.pick_obstacle_mm, pick.place_obstacle_mm,
                                 grasp_cfg, pick_hub=pick.task.pick_hub,
                                 place_hub=pick.task.place_hub,
                                 approach_open_mm=pick.task.open_width_mm,
                                 release_open_mm=pick.task.release_width_mm)
    check_task(task, SafetyLimits.from_config(cfg))
    steps = after_look_steps(task, MotionConfig.from_config(cfg))
    return PlannedPick(pick.name, task, steps, item, pick.place, pick.pick_obstacle_mm,
                       pick.place_obstacle_mm, pick.look)


def place_finder(cfg: dict, target: str, grasp_cfg: GraspConfig):
    """물건 → 놓을 자리 함수. table: 제자리, box: 상자 안 정해진 자리 (종류마다 1개)."""
    if target == TARGET_TABLE:
        return lambda item: put_back_target(item, grasp_cfg)
    if target != TARGET_BOX:
        raise ValueError(f'target 은 table 또는 box: {target!r}')
    box = BoxSpec.from_config(cfg)
    layout = {p.name: p for p in placements_from_config(cfg)}
    used = set()

    def in_box(item):
        kind = item.kind or item.name
        if kind not in layout:
            raise ValueError(f'box_layout 에 {kind} 자리가 없음')
        if kind in used:
            raise ValueError(f'상자 안 {kind} 자리는 이미 씀 (지금은 종류마다 1개)')
        used.add(kind)
        return place_target_in_box(item, layout[kind], box)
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


def select_scene_items(cfg: dict, scene_items: list[ItemSpec], item_param: str,
                       target: str = TARGET_TABLE) -> list[ItemSpec]:
    """인지 결과에서 집을 물건 고르기. 종류 순서는 selected_names 와 같다 (box 면 큰 것 먼저)."""
    order = selected_names(cfg, item_param, target)
    chosen = [it for it in scene_items if it.kind in order]
    return sorted(chosen, key=lambda it: order.index(it.kind))


def as_switch(value) -> bool | None:
    """ROS 파라미터 켜기 / 끄기 값. ''(안 줌) → None, true · on · 1 → True, 그 밖 → False.

    `-p place_force:=true` 는 ROS 가 문자열이 아니라 BOOL 로 넘기므로 둘 다 받는다.
    """
    if value is None or value == '':
        return None
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('true', 'on', '1', 'yes')


def apply_overrides(cfg: dict, gripper_mode: str, place_force='', tcp: str = '',
                    vision='') -> dict:
    """ROS 파라미터로 받은 값을 설정에 덮어쓴다 (원본은 그대로).

    place_force · vision: '' 이면 robot.yaml 값, true / false (on / off 도 됨)
    tcp   : '' 이면 robot.yaml 값, 'none' 이면 set_tcp 를 건너뜀 (에뮬레이터용)
    """
    cfg = copy.deepcopy(cfg)
    if gripper_mode:
        cfg['gripper']['mode'] = str(gripper_mode)
    if as_switch(place_force) is not None:
        cfg['place_force']['enabled'] = as_switch(place_force)
    if tcp:
        cfg['robot']['tcp'] = '' if str(tcp).lower() == 'none' else str(tcp)
    if as_switch(vision) is not None:
        cfg['vision']['enabled'] = as_switch(vision)
    return cfg


def declare_params(node, defaults) -> None:
    """파라미터를 형식 제한 없이 선언 (true · 'on' · 숫자 무엇이 와도 받음)."""
    from rcl_interfaces.msg import ParameterDescriptor
    for name, default in defaults:
        node.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True))


def print_plan(planned: list[PlannedPick], rejected: list[str], cfg: dict, log) -> None:
    log(f"그리퍼 모드: {cfg['gripper']['mode']} / 놓을 때 힘 제어: {cfg['place_force']['enabled']}"
        f" / 손목 카메라 보정: {cfg['vision']['enabled']}")
    for reason in rejected:
        log(f'[거절] {reason}')
    for pick in planned:
        item = pick.item
        where = (f' 위치 ({item.center_mm[0]:.1f}, {item.center_mm[1]:.1f}) yaw {item.yaw_deg:.1f}°'
                 if item else '')
        log(f'== {pick.name} ({pick.task.product_id}){where} 벌림 {pick.task.open_width_mm:.0f} · '
            f'파지 {pick.task.grip_width_mm:.0f} mm · 힘 {pick.task.grip_force_n:.0f} N')
        for step in pick.steps:
            log('   ' + describe(step))


# ---------------------------------------------------------------- 실행 (로봇)
def make_robot(cfg: dict, node, log):
    """두산 로봇 연결 + 서비스 준비 대기 + set_tcp."""
    from .robot import DoosanRobot, RobotSettings
    robot = DoosanRobot(node, RobotSettings.from_config(cfg), log)
    robot.prepare()          # 두산 서비스 준비 대기 → set_tcp (그리퍼 Modbus 도 두산 서비스를 쓰므로 먼저)
    return robot


def pause_before_grip(log):
    """on_step: 그리퍼를 닫기 직전(잡는 높이 도착 뒤)에 멈추고 Enter 를 기다린다 (손끝 높이 재기용)."""
    from .motion_steps import GRIPPER_GRIP

    def hook(step):
        if step.kind == GRIPPER_GRIP:
            log('  ⏸ 잡는 높이에서 멈춤: 손끝 ~ 작업대 높이, 손가락과 물건 위치를 확인하세요')
            input('    Enter = 그리퍼 닫고 계속, Ctrl+C = 중단 ')
    return hook


def combine_hooks(*hooks):
    """on_step 훅 여러 개를 차례로 부르는 훅 하나로 (없으면 None)."""
    active = [h for h in hooks if h is not None]
    if not active:
        return None

    def run_all(step):
        for hook in active:
            hook(step)
    return run_all


def run_on_robot(planned: list[PlannedPick], cfg: dict, node, log, robot=None,
                 pause_at_grasp: bool = False, grip_debug: bool = False) -> list[str]:
    """물건마다 실행. 성공한 물건 이름 목록을 돌려준다 (실행 기록용).

    robot: 이미 준비한 로봇 (카메라 스캔에서 씀). 없으면 여기서 연결 · 준비.
    """
    from .gripper import make_gripper

    robot = robot or make_robot(cfg, node, log)
    gripper = make_gripper(cfg, robot.gripper_functions(), log)
    camera = make_camera(cfg, node) if cfg['vision']['enabled'] else None
    grip_tol = float(cfg['gripper']['grip_check_tol_mm'])
    on_step = combine_hooks(pause_before_grip(log) if pause_at_grasp else None,
                            GripForceProbe(robot, gripper, log) if grip_debug else None)
    done = []
    try:
        gripper.setup()
        robot.move_home()
        for pick in planned:
            if camera is not None and pick.look is not None:
                ok = run_one_with_vision(pick, robot, gripper, camera, cfg, log, on_step)
            else:
                ok = run_one(pick, robot, gripper, grip_tol, log, on_step)
            if ok:
                done.append(pick.name)
        robot.move_home()
        return done
    except KeyboardInterrupt:
        log('중단 요청 → 로봇 정지')
        robot.stop()
        raise


def make_camera(cfg: dict, node):
    from .wrist_camera import WristCamera
    v = cfg['vision']
    return WristCamera(node, v['depth_topic'], v['info_topic'])


def run_one(pick: PlannedPick, robot, gripper, grip_tol: float, log, on_step=None) -> bool:
    """물건 1개. 실패하면 그리퍼를 열고 물건 위로 빠진 뒤 다음 물건으로 넘어간다. 성공하면 True."""
    log(f'===== {pick.name} 시작')
    try:
        robot.check_reachable(pick.task)
        execute_steps(pick.steps, robot, gripper, grip_tol, log, on_step)
        log(f'===== {pick.name} 성공')
        return True
    except (MotionError, SafetyError, GripperError) as e:
        log(f'===== {pick.name} 실패: {e}')
        recover_above(pick, robot, gripper, log)
        return False


def run_one_with_vision(pick: PlannedPick, robot, gripper, camera, cfg: dict, log,
                        on_step=None) -> bool:
    """물건 1개 (카메라 보정): 촬영 자세 → 깊이 1장 → 위치 보정 → 자세 다시 계산 → 잡기 · 놓기."""
    log(f'===== {pick.name} 시작 (손목 카메라 보정)')
    try:
        execute_pick(pick, robot, gripper, camera, cfg, log, on_step)
        log(f'===== {pick.name} 성공')
        return True
    except (MotionError, SafetyError, GripperError, VisionError, GraspError) as e:
        log(f'===== {pick.name} 실패: {e}')
        recover_above(pick, robot, gripper, log)
        return False


def execute_pick(pick: PlannedPick, robot, gripper, camera, cfg: dict, log,
                 on_step=None) -> PlannedPick:
    """물건 1개를 실행하고 실제로 쓴 계획을 돌려준다. 실패하면 예외를 그대로 올린다 (/pack 서버용).

    camera 가 있고 촬영 자세가 있으면: 촬영 → 보정 → 다시 계산한 자세로 잡기 · 놓기.
    """
    grip_tol = float(cfg['gripper']['grip_check_tol_mm'])
    robot.check_reachable(pick.task)
    if camera is None or pick.look is None:
        execute_steps(pick.steps, robot, gripper, grip_tol, log, on_step)
        return pick
    if not robot.ik_ok_for_solution(pick.look, robot.current_solution_space()):
        raise SafetyError('IK_FAILED', 'pre_grasp', f'{pick.name} 촬영 자세로 갈 수 없음 (ikin)')
    motion_cfg = MotionConfig.from_config(cfg)
    execute_steps(look_steps(pick.task, pick.look, motion_cfg), robot, gripper, grip_tol, log,
                  on_step)
    fixed = measure_and_replan(pick, robot, camera, cfg, log)
    robot.check_reachable(fixed.task)
    execute_steps(fixed.steps, robot, gripper, grip_tol, log, on_step)
    return fixed


def measure_and_replan(pick: PlannedPick, robot, camera, cfg: dict, log) -> PlannedPick:
    """지금 자세에서 깊이 영상 1장을 찍어 물건 위치를 재고, 그 위치로 다시 계획한다."""
    v = cfg['vision']
    vision_cfg = VisionConfig.from_config(cfg)
    depth, intrinsics = camera.capture(float(v['capture_timeout_s']), float(v['settle_s']))
    tcp_now = robot.current_posx()
    points = depth_to_base_points(depth_to_mm(depth, vision_cfg.depth_unit_mm), intrinsics, tcp_now,
                                  vision_cfg)
    result = refine_item(pick.item, points, vision_cfg)
    log(f'   👁 보정: {result.summary()}')
    return replan_with_item(pick, refined_item(pick.item, result), cfg)


def run_summary(done: list[str], planned: list[PlannedPick], rejected: list[str]) -> str:
    """실행 기록 결과 칸: '성공 3/3' · '일부 실패 2/3 (실패 pepero) · 계획 거절 1'."""
    failed = [p.name for p in planned if p.name not in done]
    text = f"{'성공' if not failed else '일부 실패'} {len(done)}/{len(planned)}"
    if failed:
        text += f" (실패 {', '.join(failed)})"
    if rejected:
        text += f' · 계획 거절 {len(rejected)}'
    return text


def recover_above(pick: PlannedPick, robot, gripper, log) -> None:
    """실패 후 안전하게: 그리퍼 열기 → 잡는 자리 위(pre_grasp)로 수직 상승."""
    try:
        gripper.open(pick.task.open_width_mm)
        robot.move_line_to(pick.task.poses['pre_grasp'], 20.0, '실패 후 상승')
    except Exception as e:  # 복구도 실패하면 사람이 봐야 함
        log(f'복구 실패 → 사람이 확인하세요: {e}')


# ---------------------------------------------------------------- 진입점
def plan_from_source(cfg: dict, node, source: str, item_param: str, target: str,
                     log) -> tuple[list[PlannedPick], list[str]]:
    """source 에 따라 물건 목록을 받고 계획한다."""
    if source == SOURCE_CONFIG:
        return plan_pick_tests(cfg, selected_names(cfg, item_param, target), target)
    if source != SOURCE_PERCEPTION:
        raise ValueError(f'source 는 config · perception · camera: {source!r}')
    from .perception_client import request_scene
    scene = request_scene(node, cfg)
    log(f'인지: 물건 {len(scene.items)} 개 받음, 제외 {len(scene.rejected)} 개')
    for text in scene.warnings:
        log(f'[인지 경고] {text}')
    picks = select_scene_items(cfg, scene.items, item_param, target)
    planned, rejected = plan_picks(cfg, picks, scene.items, target)
    return planned, [f'[인지] {r}' for r in scene.rejected] + rejected


def plan_from_camera(cfg: dict, node, robot, item_param: str, target: str, log,
                     go_to_observe: bool, show: bool = True, rviz: bool = True,
                     wait_key: bool = False) -> tuple[list[PlannedPick], list[str]]:
    """관찰 자세에서 카메라 + YOLO 로 물건을 찾아 계획한다 (scan_runner)."""
    from .scan_runner import scan_with_camera
    scan = scan_with_camera(cfg, node, robot, log, go_to_observe, show, rviz, wait_key)
    log(f'카메라: 물건 {len(scan.items)} 개 · 제외 {len(scan.rejected)} 개')
    picks = select_scene_items(cfg, scan.items, item_param, target)
    planned, rejected = plan_picks(cfg, picks, scan.items, target)
    return planned, [f'[카메라] {r}' for r in scan.rejected] + rejected


def main(args=None) -> None:
    import rclpy

    from .perception_client import PerceptionUnavailable
    from .robot import create_dsr_node, setup_dr_init
    from .run_log import RunTimer, append_run

    cfg = load_config()
    robot_id = cfg['robot']['id']
    setup_dr_init(robot_id, cfg['robot']['model'])
    # rclpy 기본 Ctrl+C 처리를 그대로 쓴다. DSR_ROBOT2 는 응답을 시간 제한 없이 기다리므로,
    # 기본 처리기가 없으면 Ctrl+C 로 기다림을 깨울 수 없다. 정지 서비스는 robot.stop() 이 새 연결로 부른다.
    rclpy.init(args=args)
    node = create_dsr_node('pick_test', robot_id)
    log = node.get_logger().info
    timer, params, outcome = RunTimer(), {}, '시작 전 중단'
    try:
        declare_params(node, (('source', SOURCE_CONFIG), ('vision', ''), ('target', TARGET_TABLE),
                              ('item', 'all'), ('dry_run', True), ('gripper_mode', ''),
                              ('place_force', ''), ('tcp', ''), ('scan_pose', 'config'),
                              ('show', True), ('rviz', True), ('pause_at_grasp', False),
                              ('grip_debug', False)))
        param = lambda name: node.get_parameter(name).value  # noqa: E731
        names = ('source', 'target', 'item', 'dry_run', 'vision', 'gripper_mode', 'place_force',
                 'tcp', 'scan_pose')
        params = {name: param(name) for name in names}
        cfg = apply_overrides(cfg, param('gripper_mode'), param('place_force'), param('tcp'),
                              param('vision'))
        target = param('target')
        robot = None
        if param('source') == SOURCE_CAMERA:
            # 카메라 스캔은 찍는 순간의 로봇 자세가 필요해서 dry_run 이어도 로봇에 연결한다.
            # scan_pose=config 면 관찰 자세까지 움직이고, current 면 지금 자세에서 찍는다 (안 움직임)
            outcome = '카메라 스캔 중 중단'
            robot = make_robot(cfg, node, log)
            dry = as_switch(param('dry_run')) is not False
            planned, rejected = plan_from_camera(
                cfg, node, robot, param('item'), target, log, param('scan_pose') != 'current',
                show=as_switch(param('show')) is not False,
                rviz=as_switch(param('rviz')) is not False, wait_key=dry)
        else:
            planned, rejected = plan_from_source(cfg, node, param('source'), param('item'),
                                                 target, log)
        note = ' (빈 상자에 robot.yaml box_layout 자리로 넣음)' if target == TARGET_BOX else ''
        log(f"source: {param('source')} / target: {target}{note}")
        print_plan(planned, rejected, cfg, log)
        if as_switch(param('dry_run')) is not False:
            log('dry_run=true → 물건을 집지 않습니다. 집으려면 -p dry_run:=false')
            outcome = f'계획만 (통과 {len(planned)} · 거절 {len(rejected)})'
            if robot is not None and param('scan_pose') != 'current':
                robot.move_home()                   # 관찰 자세에서 home 으로 돌아감
            return
        outcome = '실행 중 중단'
        done = run_on_robot(planned, cfg, node, log, robot,
                            pause_at_grasp=bool(as_switch(param('pause_at_grasp'))),
                            grip_debug=bool(as_switch(param('grip_debug'))))
        outcome = run_summary(done, planned, rejected)
    except PerceptionUnavailable as e:
        outcome = f'인지 결과 못 받음: {e}'
        node.get_logger().error(f'인지 결과를 못 받음: {e}')
    except (MotionError, GripperError, VisionError, SafetyError) as e:   # 준비 · 스캔 실패
        outcome = f'중단: {e}'
        node.get_logger().error(f'중단: {e}')
    except KeyboardInterrupt:
        outcome = 'Ctrl+C 중단'
    finally:
        path = append_run(cfg, 'pick_test', params, outcome, timer.elapsed_s,
                          when=timer.started_at, warn=print)
        if path is not None:
            print(f'실행 기록: {path}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

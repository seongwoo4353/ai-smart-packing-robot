"""집기 · 넣기 시험: 작업대 위 과자를 하나씩 집어서
    target=table : 들어 올렸다가 같은 자리에 다시 내려놓는다 (집기 시험)
    target=box   : 상자 안 정해진 자리에 넣는다 (robot.yaml box_layout, 큰 것 먼저)

물건 위치를 어디서 받나 (source)
    config      : robot.yaml items 고정값 (사진 배치)
    perception  : 인지 서비스 /perception/objects 의 SceneObject
                  (실제 인지 노드 또는 ros2 run integration_mock mock_perception)
    camera      : 관찰 자세에서 YOLO와 깊이 영상으로 물건 위치 측정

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
    source       : config | perception | camera (기본 config)
    vision       : '' 이면 robot.yaml vision.enabled, 'on' / 'off'
    target       : table | box (기본 table)
    item         : oreo | pepero | mychew | all (기본 all). perception 이면 그 종류만 고름
    dry_run      : true 면 파지 없이 계획 · 안전 검사 결과 출력 (기본 true)
    residual     : on 이면 source:=camera, vision:=on 에서만 잔차 RL 파지 보정 (기본 off)
    residual_model   : 모델 ZIP 경로. 빈 값이면 robot.yaml residual.model_path 사용
    residual_preview : true 면 dry_run 중 촬영 자세까지만 이동해 규칙 계획 또는 잔차 보정을 확인
                       이때 target:=table에서 diget · chocoss · chocob · chocopick을 선택할 수 있음
    pose         : auto | flat | side | end | standing | lying. 품목별 자세 시험, 빈 값은 기존 동작
    gripper_mode : '' 이면 robot.yaml 값 (virtual | digital | modbus)
    place_force  : '' 이면 robot.yaml 값, 'true' / 'false'
    tcp          : '' 이면 robot.yaml 값, 'none' 이면 set_tcp 건너뜀 (에뮬레이터에 TCP 가 없을 때만)
"""
from __future__ import annotations

import copy
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING

from .box_layout import BoxSpec, place_target_in_box, placements_from_config
from .config import load_config
from .dsr_safe import SafetyError, SafetyLimits, check_task, pose_problems
from .executor import execute_steps
from .grasp_geometry import (GraspConfig, GraspError, build_pick_place_task,
                             local_obstacle_top_mm, pick_close_dir_deg, place_close_dir_deg,
                             put_back_target)
from .grip_probe import GripForceProbe
from .gripper import GripperError
from .lying_table_trial import RELEASE_GAP_MM, TABLE_Z_TOL_MM, check_lying_approach, lying_table_steps
from .motion_steps import (GRASP, GRIPPER_OPEN, MOVE_LINE, PLACE, MotionConfig, Step,
                           after_look_steps, describe, look_steps,
                           pick_place_steps)
from .robot import MotionError
from .task import ItemSpec, PickPlaceTask, PlaceTarget, items_from_config
from .transforms import fold_parallel_wrist, wrap_deg, wrist_deg_of
from .vision_refine import (VisionConfig, VisionError, depth_to_base_points, depth_to_mm,
                            camera_posx, look_posx, look_wrist_candidates, refine_item,
                            refined_item)

if TYPE_CHECKING:
    from .camera_scan import Measurement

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
    initial_measurement: Measurement | None = None
    align_look_to_grasp: bool = False
    requires_residual: bool = False
    supervised_trial: bool = False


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
    if vision_cfg is not None:
        height = cfg['vision'].get('pick_test_camera_above_table_mm',
                                   vision_cfg.camera_above_table_mm)
        vision_cfg = replace(vision_cfg, camera_above_table_mm=float(height))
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
            raw = cfg['items'].get(item.kind, {})
            trial = raw.get('residual_trial', False)
            if trial and item.grasp_pose:
                reason = raw['pose_profiles'][item.grasp_pose]['live_block_reason']
                if reason:
                    raise GraspError('UNSAFE_POSE', reason)
            place = place_for(item)
            task = build_pick_place_task(item, place, pick_obstacle, place_obstacle,
                                         grasp_cfg, pick_hub='table_hub', place_hub=place_hub)
            check_task(task, limits)
            pick = PlannedPick(item.name, task, pick_place_steps(task, motion_cfg), item, place,
                               pick_obstacle, place_obstacle,
                               align_look_to_grasp=vision_cfg is not None,
                               requires_residual=trial and raw.get('require_residual_model', True),
                               supervised_trial=trial)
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

    집기 시험은 파지 손목의 두 대칭 방향 가운데 카메라를 더 높이 올릴 수 있는 쪽을 고른다.
    카메라를 물건 가운데에 둘 수 없으면 손끝을 물건 바로 위에 두고 촬영한다.
    """
    if pick.align_look_to_grasp:
        first = wrist_deg_of(pick.task.poses['grasp'])
        flipped = wrap_deg(first + 180.0)
    else:
        first, flipped = look_wrist_candidates(pick.item)
    if pick.item.grasp_pose:
        height = max(vision_cfg.camera_above_table_mm,
                     pick.item.height_mm + vision_cfg.min_camera_to_top_mm + 20.0)
        vision_cfg = replace(vision_cfg, camera_above_table_mm=height)
    tries = [(first, True), (flipped, True), (first, False)]
    look = None
    error = None
    for wrist, centered in tries:
        if look is not None and not centered:
            break
        try:
            candidate = look_posx(pick.item, wrist, pick.task.poses['pre_grasp'][2], vision_cfg,
                                  limits.arm, centered)
        except VisionError as e:
            error = e
            continue
        problems = pose_problems(candidate, limits)
        if problems:
            code, why = problems[0]
            error = SafetyError(code, 'pre_grasp', f'{pick.name} 촬영 자세: {why}')
            continue
        if look is None or candidate[2] > look[2]:
            look = candidate
        if not pick.align_look_to_grasp:
            break
    if look is None:
        raise error
    pick.look = look
    if pick.align_look_to_grasp:
        pick.task = match_grasp_to_look(pick.task, pick.item, pick.place, look)
        check_task(pick.task, limits)
    # dry run 출력용 (실행할 때는 보정한 자세로 after_look_steps 를 다시 만든다)
    pick.steps = look_steps(pick.task, look, motion_cfg) + after_look_steps(pick.task, motion_cfg)


def match_grasp_to_look(task: PickPlaceTask, item: ItemSpec, place: PlaceTarget,
                        look: list[float]) -> PickPlaceTask:
    """촬영 손목에 가까운 파지 방향을 선택하고 물건의 목표 회전을 유지한다."""
    look_wrist = wrist_deg_of(look)
    grasp_wrist = look_wrist + fold_parallel_wrist(wrist_deg_of(task.poses['grasp']) - look_wrist)
    # 양쪽 손가락의 대칭 방향 가운데 물건의 목표 회전에 맞는 쪽으로 놓는다.
    closing_turn = place_close_dir_deg(place) - pick_close_dir_deg(item)
    place_reference = grasp_wrist + fold_parallel_wrist(closing_turn)
    place_wrist = place_reference + fold_parallel_wrist(
        wrist_deg_of(task.poses['place']) - place_reference)
    poses = {stage: camera_posx(*xyzabc[:3],
                                grasp_wrist if stage in ('pre_grasp', 'grasp', 'lift') else place_wrist)
             for stage, xyzabc in task.ordered_poses()}
    return replace(task, poses=poses)


def replan_with_item(pick: PlannedPick, item: ItemSpec, cfg: dict) -> PlannedPick:
    """카메라로 보정한 물건 위치로 자세 6개를 다시 계산하고 안전 검사를 다시 한다."""
    grasp_cfg = GraspConfig.from_config(cfg)
    task = build_pick_place_task(item, pick.place, pick.pick_obstacle_mm, pick.place_obstacle_mm,
                                 grasp_cfg, pick_hub=pick.task.pick_hub,
                                 place_hub=pick.task.place_hub,
                                 approach_open_mm=pick.task.open_width_mm,
                                 release_open_mm=pick.task.release_width_mm)
    if pick.align_look_to_grasp and pick.look is not None:
        task = match_grasp_to_look(task, item, pick.place, pick.look)
    check_task(task, SafetyLimits.from_config(cfg))
    steps = after_look_steps(task, MotionConfig.from_config(cfg))
    return replace(pick, task=task, steps=steps, item=item)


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


def inspect_lying_trial(task: PickPlaceTask, log):
    """감독자가 하강 전에 경로를, 놓기 전에 실제 들림을 확인한다."""
    def hook(step: Step) -> None:
        if step.kind == MOVE_LINE and step.stage == GRASP:
            log('  하강 전 확인: 손가락 경로와 작업대 여유를 확인하세요.')
        elif step.kind == MOVE_LINE and step.stage == PLACE:
            log('  놓기 전 확인: 물건이 들렸고 기울거나 미끄러지지 않았는지 확인하세요.')
        elif step.kind == GRIPPER_OPEN and step.stage == PLACE:
            log('  열기 전 확인: 물건과 손가락이 작업대 및 주변 물체에 닿지 않았는지 확인하세요.')
        else:
            return
        try:
            if input('    Enter = 확인 후 계속, Ctrl+C = 중단 ').strip():
                raise VisionError('ABORTED', f'{task.item_id}: 감독 시험 확인이 취소됐습니다.')
        except EOFError as error:
            raise VisionError('ABORTED', f'{task.item_id}: 감독 시험에는 입력 가능한 터미널이 필요합니다.') from error

    return hook


def is_guarded_lying(pick: PlannedPick, cfg: dict) -> bool:
    if pick.item is None:
        return False
    profiles = cfg['items'].get(pick.item.kind, {}).get('pose_profiles', {})
    return bool(profiles.get(pick.item.grasp_pose, {}).get('guarded_lying'))


def run_on_robot(planned: list[PlannedPick], cfg: dict, node, log, robot=None,
                 pause_at_grasp: bool = False, grip_debug: bool = False, *,
                 residual_model: str | None = None, residual_preview: bool = False) -> list[str]:
    """물건마다 실행. 성공한 물건 이름 목록을 돌려준다 (실행 기록용).

    robot: 이미 준비한 로봇 (카메라 스캔에서 씀). 없으면 여기서 연결 · 준비.
    """
    from .gripper import make_gripper

    robot = robot or make_robot(cfg, node, log)
    gripper = make_gripper(cfg, robot.gripper_functions(), log)
    camera = make_camera(cfg, node) if cfg['vision']['enabled'] else None
    grip_tol = float(cfg['gripper']['grip_check_tol_mm'])
    pause = pause_at_grasp or any(pick.supervised_trial for pick in planned)
    on_step = combine_hooks(pause_before_grip(log) if pause else None,
                            GripForceProbe(robot, gripper, log) if grip_debug else None)
    done = []
    try:
        gripper.setup()
        robot.move_home()
        for pick in planned:
            if camera is not None and pick.look is not None:
                ok = run_one_with_vision(pick, robot, gripper, camera, cfg, log, on_step,
                                         residual_model=residual_model, preview=residual_preview)
            elif residual_preview:
                log(f'===== {pick.name}: 촬영 경로가 없어 비교할 수 없습니다.')
                continue
            elif pick.supervised_trial:
                raise VisionError('VISION_FAILED', f'{pick.name}: 실물 시험은 근접 촬영이 필요합니다.')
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
                        on_step=None, *, residual_model: str | None = None,
                        preview: bool = False) -> bool:
    """물건 1개 (카메라 보정): 촬영 자세 → 깊이 1장 → 위치 보정 → 자세 다시 계산 → 잡기 · 놓기."""
    log(f'===== {pick.name} 시작 (손목 카메라 보정)')
    try:
        execute_pick(pick, robot, gripper, camera, cfg, log, on_step,
                     residual_model=residual_model, preview=preview)
        log(f'===== {pick.name} {"촬영 및 계획 검사 완료" if preview else "성공"}')
        return True
    except (MotionError, SafetyError, GripperError, VisionError, GraspError) as e:
        if pick.supervised_trial:
            raise  # 시험 품목의 실패 시 다음 동작을 실행하기 전에 운영자가 자세를 확인한다.
        log(f'===== {pick.name} 실패: {e}')
        if not preview:
            recover_above(pick, robot, gripper, log)
        return False


def execute_pick(pick: PlannedPick, robot, gripper, camera, cfg: dict, log,
                 on_step=None, *, residual_model: str | None = None,
                 preview: bool = False) -> PlannedPick:
    """물건 1개를 실행하고 실제로 쓴 계획을 돌려준다. 실패하면 예외를 그대로 올린다 (/pack 서버용).

    camera 가 있고 촬영 자세가 있으면: 촬영 → 보정 → 다시 계산한 자세로 잡기 · 놓기.
    """
    grip_tol = float(cfg['gripper']['grip_check_tol_mm'])
    if pick.requires_residual and not residual_model:
        raise VisionError('RESIDUAL_REQUIRED', f'{pick.name}: 실물 시험은 잔차 모델이 필요합니다.')
    robot.check_reachable(pick.task)
    if camera is None or pick.look is None:
        if preview or pick.supervised_trial:
            raise VisionError('VISION_FAILED', f'{pick.name}: 근접 촬영이 필요합니다.')
        execute_steps(pick.steps, robot, gripper, grip_tol, log, on_step)
        return pick
    if not robot.ik_ok_for_solution(pick.look, robot.current_solution_space()):
        raise SafetyError('IK_FAILED', 'pre_grasp', f'{pick.name} 촬영 자세로 갈 수 없음 (ikin)')
    motion_cfg = MotionConfig.from_config(cfg)
    execute_steps(look_steps(pick.task, pick.look, motion_cfg), robot, gripper, grip_tol, log,
                  on_step)
    fixed = measure_and_replan(pick, robot, camera, cfg, log, residual_model=residual_model)
    robot.check_reachable(fixed.task)
    guarded_lying = is_guarded_lying(fixed, cfg)
    if guarded_lying:
        check_lying_approach(fixed.task, robot, SafetyLimits.from_config(cfg))
        floor_z = cfg['table']['z_mm']
        tip_clearance = fixed.task.poses['grasp'][2] - fixed.task.tip_offset_mm - floor_z
        log(f'   감독 시험: 보수적 손끝 여유 {tip_clearance:.1f} mm · '
            f'잡는 높이보다 {RELEASE_GAP_MM:.0f} mm 위에서 열기')
    if residual_model is not None:
        log(f'   [잔차 RL] {pick.name}: 최종 계획 안전·도달 가능 검사 통과')
    elif preview or pick.supervised_trial:
        x, y, z = fixed.task.poses['grasp'][:3]
        log(f'   [잔차 RL off] 파지 BASE ({x:.2f}, {y:.2f}, {z:.2f}) mm · '
            f'힘 {fixed.task.grip_force_n:.2f} N · 안전·도달 가능 검사 통과')
    if not preview:
        if guarded_lying:
            on_step = combine_hooks(on_step, inspect_lying_trial(fixed.task, log))
        execute_steps(fixed.steps, robot, gripper, grip_tol, log, on_step)
    return fixed


def measure_and_replan(pick: PlannedPick, robot, camera, cfg: dict, log, *,
                       residual_model: str | None = None) -> PlannedPick:
    """지금 자세에서 깊이 영상 1장을 찍어 물건 위치를 재고, 그 위치로 다시 계획한다."""
    v = cfg['vision']
    vision_cfg = VisionConfig.from_config(cfg)
    depth, intrinsics = camera.capture(float(v['capture_timeout_s']), float(v['settle_s']))
    tcp_now = robot.current_posx()
    points = depth_to_base_points(depth_to_mm(depth, vision_cfg.depth_unit_mm), intrinsics, tcp_now,
                                  vision_cfg)
    raw = cfg['items'].get(pick.item.kind, {})
    profile = raw['pose_profiles'][pick.item.grasp_pose] if pick.item.grasp_pose else raw
    build_steps = lying_table_steps if is_guarded_lying(pick, cfg) else after_look_steps
    yaw_symmetry = float(profile.get('yaw_symmetry_deg', 180.0))
    result = refine_item(pick.item, points, vision_cfg, yaw_symmetry_deg=yaw_symmetry)
    log(f'   👁 보정: {result.summary()}')
    fixed = replan_with_item(pick, refined_item(pick.item, result), cfg)
    rule_base = fixed.task
    if pick.item.grasp_pose:
        from .pose_trials import measured_pose, pose_task, with_com_shift

        seen_pose = measured_pose(raw, result.size_mm, result.top_z_mm - vision_cfg.table_z_mm,
                                  vision_cfg.max_size_diff_mm, cfg['camera_scan']['height_tol_mm'])
        if seen_pose != pick.item.grasp_pose:
            raise VisionError('VISION_MISMATCH', f'첫 자세 {pick.item.grasp_pose}, 재측정 {seen_pose}')
        result = with_com_shift(raw, seen_pose, points, result, vision_cfg.table_z_mm, log)
        task = pose_task(fixed.task, fixed.item, result, cfg, log=log)
        fixed = replace(fixed, task=task, steps=build_steps(task, MotionConfig.from_config(cfg)))
        log(f'   자세 {seen_pose} · 기준 접촉 폭 {task.grip_width_mm:.1f} mm · '
            f'그리퍼 기울기 {task.tool_tilt_deg:.0f}°')
    if residual_model is None:
        return fixed

    from .pick_residual import residual_task

    robot.check_reachable(fixed.task)
    task = residual_task(fixed.task, fixed.item, pick.initial_measurement, result,
                         residual_model, cfg, log, rule_base=rule_base)
    if task is fixed.task:
        if pick.requires_residual:
            raise VisionError('RESIDUAL_REQUIRED', f'{pick.name}: 보정 계획을 만들지 못해 하강을 중단합니다.')
        return fixed
    return replace(fixed, task=task, steps=build_steps(task, MotionConfig.from_config(cfg)))


def run_summary(done: list[str], planned: list[PlannedPick], rejected: list[str]) -> str:
    """실행 기록 결과 칸: '성공 3/3' · '일부 실패 2/3 (실패 pepero) · 계획 거절 1'."""
    if not planned:
        return f'실행 대상 없음 · 계획 거절 {len(rejected)}' if rejected else '실행 대상 없음'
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
    raw = cfg['items'].get(item_param, {})
    profiles = raw.get('pose_profiles', {})
    guarded_lying = any(profiles.get(it.grasp_pose, {}).get('guarded_lying') for it in scan.items)
    if profiles and (raw.get('residual_trial') or guarded_lying):
        if len(scan.objects) != 1 or len(scan.items) != 1:
            reasons = ', '.join(scan.rejected)
            detail = f' 제외 사유 {reasons}.' if reasons else ''
            raise VisionError('VISION_FAILED', '자세별 파지 시험은 지정한 물건 하나만 카메라에 있어야 합니다.'
                              + detail)
        if scan.table_z_measured is None or abs(scan.table_z_measured - cfg['table']['z_mm']) > TABLE_Z_TOL_MM:
            raise VisionError('VISION_MISMATCH', '측정 작업대 높이가 설정과 맞는지 확인하세요.')
    picks = select_scene_items(cfg, scan.items, item_param, target)
    planned, rejected = plan_picks(cfg, picks, scan.items, target)
    # scan_items 는 통과한 ScanObject 와 ItemSpec 을 같은 순서로 추가한다.
    accepted = (obj.measurement for obj in scan.objects if obj.accepted)
    initial_by_name = {item.name: measurement for item, measurement in zip(scan.items, accepted,
                                                                          strict=True)}
    for pick in planned:
        pick.initial_measurement = initial_by_name[pick.name]
    return planned, [f'[카메라] {r}' for r in scan.rejected] + rejected


def add_trial_item(cfg: dict, item_name: str, target: str, *, preview: bool,
                   residual_pick: bool, log) -> None:
    """선택 품목을 작업대 촬영 비교 또는 설정된 실물 파지 시험에 등록한다."""
    trial_items = cfg.get('residual', {}).get('preview_items', {})
    entry = trial_items.get(item_name)
    if entry is None:
        return
    if target == TARGET_TABLE and preview:
        cfg['items'][item_name] = entry
        log(f'촬영 시험 품목 {entry["product_id"]} · 놓인 자세 {entry["pose"]}')
        return
    if target != TARGET_TABLE or 'grip_force_n' not in entry:
        raise VisionError('VISION_FAILED', f'{entry["product_id"]}는 target:=table에서 '
                          'dry_run:=true, residual_preview:=true로 촬영 비교만 할 수 있습니다.')
    if not residual_pick or cfg['gripper']['mode'] != 'modbus':
        raise VisionError('VISION_FAILED', '실물 시험에는 source:=camera, vision:=on, residual:=on, '
                          'dry_run:=false, gripper_mode:=modbus가 필요합니다.')
    cfg['items'][item_name] = {**entry, 'residual_trial': True}
    log(f'실물 시험 품목 {entry["product_id"]} · 기준 힘 {entry["grip_force_n"]:.1f} N · 파지 직전 정지')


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
                              ('grip_debug', False), ('residual', 'off'),
                              ('residual_model', ''), ('residual_preview', False), ('pose', '')))
        param = lambda name: node.get_parameter(name).value  # noqa: E731
        names = ('source', 'target', 'item', 'dry_run', 'vision', 'gripper_mode', 'place_force',
                 'tcp', 'scan_pose', 'residual', 'residual_model', 'residual_preview', 'pose')
        params = {name: param(name) for name in names}
        cfg = apply_overrides(cfg, param('gripper_mode'), param('place_force'), param('tcp'),
                              param('vision'))
        dry = as_switch(param('dry_run')) is not False
        preview = as_switch(param('residual_preview')) is True
        camera_vision = param('source') == SOURCE_CAMERA and cfg['vision']['enabled']
        residual_model = None
        if as_switch(param('residual')) is True:
            if not camera_vision:
                raise VisionError('VISION_FAILED', 'residual:=on에는 source:=camera와 vision:=on이 필요합니다.')
            residual_model = str(param('residual_model') or cfg.get('residual', {}).get('model_path', ''))
            if not residual_model:
                raise VisionError('RESIDUAL_REQUIRED', 'residual:=on에는 모델 경로가 필요합니다.')
        if preview and (not dry or not camera_vision):
            raise VisionError('VISION_FAILED', 'residual_preview에는 dry_run:=true, source:=camera, '
                              'vision:=on이 필요합니다.')
        target = param('target')
        pose = str(param('pose')).strip().lower()
        if pose:
            from .pose_trials import configure_pose_trial

            live = not dry and cfg['gripper']['mode'] == 'modbus'
            if target != TARGET_TABLE or not camera_vision or not (preview or live):
                raise VisionError('VISION_FAILED', '자세 시험에는 source:=camera, vision:=on, target:=table, '
                                  '촬영 비교 또는 Modbus 실물 실행이 필요합니다.')
            try:
                configure_pose_trial(cfg, param('item'), pose, live=live,
                                     use_residual=residual_model is not None)
            except (ImportError, OSError) as error:
                raise VisionError('VISION_FAILED', f'시뮬 자세 표를 읽지 못했습니다: {error}') from error
        else:
            add_trial_item(cfg, param('item'), target, preview=preview,
                           residual_pick=not dry and bool(residual_model), log=log)
        if preview:
            mode = '잔차 RL 비교' if residual_model is not None else '규칙 파지 계획 확인'
            log(f'{mode}: 로봇이 관찰·근접 촬영 자세로 이동하고 그리퍼를 벌립니다. 파지는 생략합니다.')
        robot = None
        if param('source') == SOURCE_CAMERA:
            # 카메라 스캔은 찍는 순간의 로봇 자세가 필요해서 dry_run 이어도 로봇에 연결한다.
            # scan_pose=config 면 관찰 자세까지 움직이고, current 면 지금 자세에서 찍는다 (안 움직임)
            outcome = '카메라 스캔 중 중단'
            robot = make_robot(cfg, node, log)
            planned, rejected = plan_from_camera(
                cfg, node, robot, param('item'), target, log, param('scan_pose') != 'current',
                show=as_switch(param('show')) is not False,
                rviz=as_switch(param('rviz')) is not False, wait_key=dry and not preview)
        else:
            planned, rejected = plan_from_source(cfg, node, param('source'), param('item'),
                                                 target, log)
        note = ' (빈 상자에 robot.yaml box_layout 자리로 넣음)' if target == TARGET_BOX else ''
        log(f"source: {param('source')} / target: {target}{note}")
        print_plan(planned, rejected, cfg, log)
        if dry and not preview:
            if residual_model is not None:
                log('근접 촬영과 잔차 RL 비교를 하려면 -p residual_preview:=true를 추가하세요.')
            log('dry_run=true → 물건을 집지 않습니다. 집으려면 -p dry_run:=false')
            outcome = f'계획만 (통과 {len(planned)} · 거절 {len(rejected)})'
            if robot is not None and param('scan_pose') != 'current':
                robot.move_home()                   # 관찰 자세에서 home 으로 돌아감
            return
        outcome = '실행 중 중단'
        done = run_on_robot(planned, cfg, node, log, robot,
                            pause_at_grasp=bool(as_switch(param('pause_at_grasp'))),
                            grip_debug=bool(as_switch(param('grip_debug'))),
                            residual_model=residual_model, residual_preview=preview)
        outcome = (f'촬영·계획 검사 {len(done)}/{len(planned)} · 거절 {len(rejected)}'
                   if preview else run_summary(done, planned, rejected))
    except PerceptionUnavailable as e:
        outcome = f'인지 결과 못 받음: {e}'
        node.get_logger().error(f'인지 결과를 못 받음: {e}')
    except (MotionError, GripperError, GraspError, VisionError, SafetyError) as e:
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

"""시험 도구 2개 (실행 파일).

    ros2 run robot_control go_home
        두산 서비스 대기 → TCP 확인 → movej 로 home_j 이동 → 현재 TCP 자세 출력

    ros2 run robot_control ik_check --ros-args -p target:=box -p item:=oreo
        pick_test 와 같은 계획을 만들고, 자세 6개마다 해 공간 0 ~ 7 로 ikin → fkin 을 확인해 표로 출력.
        로봇은 움직이지 않는다. '현재' 열은 지금 로봇 자세의 해 공간 (pick_test 가 실제로 쓰는 값)
"""
from __future__ import annotations

from .config import load_config
from .robot import DoosanRobot, MotionError, RobotSettings, create_dsr_node, setup_dr_init

SOLUTION_SPACES = range(8)


def _start(node_name: str):
    """DR_init → rclpy.init → 노드 → DoosanRobot (서비스 대기 · TCP 확인까지)."""
    import rclpy
    cfg = load_config()
    setup_dr_init(cfg['robot']['id'], cfg['robot']['model'])
    rclpy.init()
    node = create_dsr_node(node_name, cfg['robot']['id'])
    return cfg, node


def _finish(node) -> None:
    import rclpy
    node.destroy_node()
    rclpy.try_shutdown()


# ---------------------------------------------------------------- go_home
def go_home_main(args=None) -> None:
    cfg, node = _start('go_home')
    log = node.get_logger().info
    try:
        robot = DoosanRobot(node, RobotSettings.from_config(cfg), log)
        robot.prepare()
        log(f"home 으로 이동: {cfg['robot']['home_j']}")
        robot.move_home()
        log(f'도착. 현재 TCP 자세 (BASE): {[round(v, 2) for v in robot.current_posx()]}')
    except MotionError as e:
        node.get_logger().error(f'실패: {e}')
    except KeyboardInterrupt:
        pass
    finally:
        _finish(node)


# ---------------------------------------------------------------- ik_check
def ik_check_main(args=None) -> None:
    from .pick_test import TARGET_TABLE, apply_overrides, plan_pick_tests, selected_names

    cfg, node = _start('ik_check')
    log = node.get_logger().info
    try:
        for name, default in (('target', TARGET_TABLE), ('item', 'all'), ('tcp', '')):
            node.declare_parameter(name, default)
        param = lambda name: node.get_parameter(name).value  # noqa: E731
        cfg = apply_overrides(cfg, '', '', param('tcp'))
        target = param('target')
        planned, rejected = plan_pick_tests(cfg, selected_names(cfg, param('item'), target),
                                            target)
        for reason in rejected:
            log(f'[계획 단계에서 거절] {reason}')

        robot = DoosanRobot(node, RobotSettings.from_config(cfg), log)
        robot.prepare()
        current = robot.current_solution_space()
        log(f'현재 해 공간: {current}  (✓ = 갈 수 있음, ✗ = 안 됨)')
        for pick in planned:
            log(f'== {pick.name}')
            log('   단계          ' + ' '.join(f'{s}' for s in SOLUTION_SPACES) + '   현재  posx')
            for stage, posx in pick.task.ordered_poses():
                marks = [robot.ik_ok_for_solution(posx, s) for s in SOLUTION_SPACES]
                row = ' '.join('✓' if ok else '✗' for ok in marks)
                now = '✓' if marks[current] else '✗'
                log(f'   {stage:<13} {row}    {now}   {[round(v, 1) for v in posx]}')
    except MotionError as e:
        node.get_logger().error(f'실패: {e}')
    except KeyboardInterrupt:
        pass
    finally:
        _finish(node)

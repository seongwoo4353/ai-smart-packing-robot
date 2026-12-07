"""두산 M0609 를 움직이는 유일한 곳 (DR_init → DSR_ROBOT2).

사용 순서 (두산 ROS 2 규칙: DR_init 에 id · model · node 를 넣은 뒤에야 DSR_ROBOT2 를 import 할 수 있다)
    setup_dr_init(robot_id, model)
    rclpy.init()
    node = create_dsr_node('pick_test', robot_id)     # DR_init.__dsr__node 에 등록
    robot = DoosanRobot(node, RobotSettings.from_config(cfg))

쓰는 두산 API [확인됨: dsr_common2/imp/DSR_ROBOT2.py]
    set_tcp(name)                                   TP 에 등록된 TCP 사용
    movej(posj, vel, acc)                           home 이동 (관절 좌표)
    movejx(posx, vel, acc, ref=DR_BASE, sol)        자세 목표, 관절 보간 (먼 거리 이동)
    movel(posx, vel, acc, ref=DR_BASE)              직선 이동 (내려가기 · 올라오기)
    get_current_posx(ref=DR_BASE)                   현재 자세. 성공 (posx, sol), 실패 0
    get_current_solution_space()                    현재 자세의 해 공간 (ikin · movejx 에 사용)
    get_tool_force(ref=DR_BASE)                     TCP 에 걸린 바깥 힘 (쥐기 확인용 grip_probe). 실패 −1
    ikin(posx, sol, ref) / fkin(posj, ref)          역 · 순기구학 (ikin 은 성공 여부가 없음 → fkin 으로 확인)
    set_ref_coord · task_compliance_ctrl · set_desired_force · check_force_condition
    release_force · release_compliance_ctrl         닿음 감지 놓기 · 옆으로 밀기 (반드시 finally 에서 해제)
    서비스 dsr_controller2/motion/move_stop          정지 (DSR_ROBOT2 에 stop() 이 없음. 협동1 실물 검증 방식)

모든 이동은 동기(movej · movejx · movel)로, 끝날 때까지 기다린다.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Callable

from .dsr_safe import (check_task_ik, dsr_ok, force_condition_met, ik_round_trip_ok,
                       posx_from_current)
from .push import PushConfig, PushMove, judge_push
from .task import PickPlaceTask

MOVE_STOP_SERVICE = 'dsr_controller2/motion/move_stop'   # 로봇 네임스페이스(dsr01) 기준

# 이 패키지가 쓰는 DSR_ROBOT2 내부 서비스 클라이언트 (DSR_ROBOT2.py 모듈 변수 이름)
# DSR_ROBOT2 는 서비스가 준비됐는지 확인하지 않고 바로 요청을 보낸다. 서비스 디스커버리 전에 보내면
# 응답이 오지 않아 무한 대기하므로, 첫 명령 전에 모두 준비될 때까지 기다린다 (협동1 ServiceWaiter 와 같은 방식).
DSR_SERVICE_CLIENTS = (
    '_ros2_get_current_tcp', '_ros2_set_current_tcp', '_ros2_movej', '_ros2_movel', '_ros2_movejx',
    '_ros2_ikin', '_ros2_fkin', '_ros2_set_ref_coord', '_ros2_get_current_posx',
    '_ros2_get_current_solution_space', '_ros2_task_compliance_ctrl', '_ros2_set_desired_force',
    '_ros2_release_force', '_ros2_release_compliance_ctrl', '_ros2_check_force_condition',
    '_ros2_set_digital_output', '_ros2_add_modbus_signal', '_ros2_set_modbus_output',
    '_ros2_get_modbus_input', '_ros2_get_tool_force',
)
SERVICE_WAIT_TIMEOUT_S = 20.0
ROTATION_VEL_DEG_S = 30.0       # movel 의 회전 속도 (손목은 이동 높이에서 movejx 로 미리 돌림)
ROTATION_ACC_DEG_S2 = 60.0
CONTACT_POLL_S = 0.02


class MotionError(Exception):
    """로봇 동작 실패. code 는 /pack result.reason_code, stage 는 failed_stage 로 보낸다."""

    def __init__(self, code: str, stage: str, message: str):
        super().__init__(f'{code} [{stage}] {message}')
        self.code = code
        self.stage = stage


@dataclass(frozen=True)
class ContactSettings:
    """robot.yaml place_force."""
    target_force_n: float
    contact_force_n: float
    max_down_mm: float          # 시작점에서 이만큼 내려가도 안 닿으면 실패
    timeout_s: float
    stiffness: tuple


@dataclass(frozen=True)
class RobotSettings:
    """robot.yaml 의 robot · motion · place_force."""
    robot_id: str
    model: str
    tcp: str
    home_j: tuple
    movej_vel: float
    movej_acc: float
    movel_acc: float
    contact: ContactSettings
    push: PushConfig | None = None      # robot.yaml push (없으면 밀기를 못 함)

    @classmethod
    def from_config(cls, cfg: dict) -> 'RobotSettings':
        robot, motion, force = cfg['robot'], cfg['motion'], cfg['place_force']
        contact = ContactSettings(
            target_force_n=float(force['target_force_n']),
            contact_force_n=float(force['contact_force_n']),
            max_down_mm=float(force['start_above_mm']) + float(force['max_extra_travel_mm']),
            timeout_s=float(force['timeout_s']),
            stiffness=tuple(float(v) for v in force['stiffness']),
        )
        return cls(robot['id'], robot['model'], robot['tcp'],
                   tuple(float(v) for v in robot['home_j']),
                   float(motion['movej_vel_deg_s']), float(motion['movej_acc_deg_s2']),
                   float(motion['movel_acc_mm_s2']), contact,
                   PushConfig.from_config(cfg) if 'push' in cfg else None)


# ---------------------------------------------------------------- DR_init (DSR_ROBOT2 import 전에)
def setup_dr_init(robot_id: str, model: str) -> None:
    import DR_init
    DR_init.__dsr__id = robot_id
    DR_init.__dsr__model = model


def create_dsr_node(node_name: str, robot_id: str):
    """로봇 네임스페이스에 노드를 만들고 DR_init 에 등록한다. rclpy.init() 뒤에 부른다."""
    import DR_init
    import rclpy
    node = rclpy.create_node(node_name, namespace=robot_id)
    DR_init.__dsr__node = node
    return node


def send_move_stop(robot_id: str, stop_mode: int, timeout_s: float = 2.0) -> None:
    """새 컨텍스트 · 새 노드로 dsr_controller2/motion/move_stop 을 부른다.

    Ctrl+C 로 기본 컨텍스트가 꺼진 뒤에도 쓸 수 있다. 실패하면 RuntimeError.
    """
    import rclpy
    from dsr_msgs2.srv import MoveStop
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    context = Context()
    rclpy.init(context=context)
    try:
        node = rclpy.create_node('robot_control_stop', namespace=robot_id, context=context)
        try:
            client = node.create_client(MoveStop, MOVE_STOP_SERVICE)
            if not client.wait_for_service(timeout_sec=1.0):
                raise RuntimeError(f'{MOVE_STOP_SERVICE} 서비스 없음')
            request = MoveStop.Request()
            request.stop_mode = stop_mode
            future = client.call_async(request)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            executor.spin_until_future_complete(future, timeout_sec=timeout_s)
            if not future.done() or not future.result().success:
                raise RuntimeError('정지 서비스 응답 없음 또는 실패')
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown(context=context)


# ---------------------------------------------------------------- 로봇
class DoosanRobot:
    """DSR_ROBOT2 함수를 감싸 '실패하면 예외' 로 통일한다."""

    def __init__(self, node, settings: RobotSettings, log: Callable[[str], None] = print):
        import DSR_ROBOT2 as dsr                      # DR_init 설정 뒤에만 import 가능
        from DR_common2 import posj, posx
        self._dsr, self._posx, self._posj = dsr, posx, posj
        self._node, self._settings, self._log = node, settings, log

    # ------------------------------------------------ 준비
    def wait_for_services(self, timeout_s: float = SERVICE_WAIT_TIMEOUT_S) -> None:
        """두산 서비스가 모두 준비될 때까지 기다린다. 시간 안에 안 되면 MotionError."""
        deadline = time.monotonic() + timeout_s
        for name in DSR_SERVICE_CLIENTS:
            client = getattr(self._dsr, name, None)
            if client is None:          # 이 DSR_ROBOT2 버전에 없는 클라이언트
                continue
            while not client.wait_for_service(timeout_sec=0.5):
                if time.monotonic() > deadline:
                    raise MotionError('ABORTED', 'prepare',
                                      f'두산 서비스 {client.srv_name} 가 {timeout_s:.0f} 초 안에 준비되지 않음'
                                      ' (bringup 실행 중인지 확인)')
                self._log(f'두산 서비스 기다리는 중: {client.srv_name}')
        self._log('두산 서비스 준비 완료')

    def prepare(self) -> None:
        """서비스 준비를 기다린 뒤 TP 에 등록된 TCP 를 쓴다.

        tcp 가 비어 있으면 set_tcp 를 건너뜀 (에뮬레이터에 TCP 가 없을 때).
        TCP 를 건너뛰면 자세의 기준점이 손가락 끝이 아니라 플랜지가 되므로 실제 로봇에서는 쓰지 않는다.
        """
        self.wait_for_services()
        tcp = self._settings.tcp
        if not tcp:
            self._log('⚠ TCP 설정 건너뜀 (플랜지 기준). 에뮬레이터 경로 확인용으로만 사용')
            return
        current = self._dsr.get_tcp()
        if current == tcp:
            # 이미 같은 TCP 면 다시 설정하지 않는다 (에뮬레이터에서 같은 TCP 재설정이 −1 을 돌려줌)
            self._log(f'TCP 이미 {tcp}')
            return
        self._check(self._dsr.set_tcp(tcp), 'ABORTED', 'prepare',
                    f'set_tcp({tcp}) (현재 TCP {current!r}) — TP 에서 {tcp} 로 설정하거나,'
                    ' 에뮬레이터면 수동 모드에서 등록 · 설정 후 자동 모드로 (또는 -p tcp:=none)')
        self._log(f'TCP 설정: {tcp}')

    def move_home(self) -> None:
        self.move_joints_to(self._settings.home_j, 'home')

    def move_joints_to(self, posj_deg, stage: str) -> None:
        """관절 좌표(거점 · home)로 movej. 역기구학이 필요 없어 어느 자세에서든 갈 수 있다."""
        s = self._settings
        ret = self._dsr.movej(self._posj(list(posj_deg)), vel=s.movej_vel, acc=s.movej_acc)
        self._check(ret, 'ABORTED', stage, 'movej')

    def current_posx(self) -> list[float]:
        return posx_from_current(self._dsr.get_current_posx(ref=self._dsr.DR_BASE))

    def tool_force(self) -> list[float]:
        """TCP 에 걸린 바깥 힘 [Fx, Fy, Fz, Mx, My, Mz] (N, Nm, BASE 기준). 읽기만 한다."""
        ret = self._dsr.get_tool_force(ref=self._dsr.DR_BASE)
        if not isinstance(ret, (list, tuple)):          # 실패하면 −1 (리스트 아님)
            raise MotionError('ABORTED', 'tool_force', f'get_tool_force 실패 (반환값 {ret!r})')
        return [float(v) for v in ret]

    # ------------------------------------------------ 움직이기 전 역기구학 검사
    def check_reachable(self, task: PickPlaceTask) -> None:
        """6단계 자세 모두 ikin → fkin 으로 확인. 안 되면 SafetyError(IK_FAILED)."""
        dsr = self._dsr
        sol = self._solution_space('prepare')
        check_task_ik(task,
                      lambda p: dsr.ikin(self._posx(list(p)), sol, ref=dsr.DR_BASE),
                      lambda j: dsr.fkin(self._posj(list(j)), ref=dsr.DR_BASE))

    def current_solution_space(self) -> int:
        return self._solution_space('check')

    def ik_ok_for_solution(self, target, sol: int) -> bool:
        """해 공간 sol 로 target 에 갈 수 있는지 (ikin → fkin 되돌려 비교). 로봇은 안 움직임."""
        dsr = self._dsr
        return ik_round_trip_ok(target,
                                lambda p: dsr.ikin(self._posx(list(p)), sol, ref=dsr.DR_BASE),
                                lambda j: dsr.fkin(self._posj(list(j)), ref=dsr.DR_BASE))

    # ------------------------------------------------ 이동
    def move_joint_to(self, target, stage: str) -> None:
        """자세 목표로 관절 보간 이동 (먼 거리, 손목 회전 포함). 현재 해 공간을 유지한다."""
        dsr, s = self._dsr, self._settings
        sol = self._solution_space(stage)
        ret = dsr.movejx(self._posx(list(target)), vel=s.movej_vel, acc=s.movej_acc,
                         ref=dsr.DR_BASE, sol=sol)
        self._check(ret, 'ABORTED', stage, 'movejx')

    def move_line_to(self, target, vel_mm_s: float, stage: str) -> None:
        """직선 이동 (BASE 기준)."""
        dsr = self._dsr
        ret = dsr.movel(self._posx(list(target)),
                        vel=[vel_mm_s, ROTATION_VEL_DEG_S],
                        acc=[self._settings.movel_acc, ROTATION_ACC_DEG_S2],
                        ref=dsr.DR_BASE)
        self._check(ret, 'ABORTED', stage, 'movel')

    # ------------------------------------------------ 닿음 감지 놓기
    def lower_until_contact(self, start, vel_mm_s: float, stage: str) -> float:
        """start 에서 −Z 로 살살 누르며 내려가다 닿으면 멈춘다. 닿은 높이(z mm)를 돌려준다.

        두산 매뉴얼: 접촉 직전 높이에서 mod=DR_FC_MOD_REL 로 힘 제어를 시작한다.
        check_force_condition 은 ROS 2 에서 '만족 = 0' (DRL True/False 와 반대).
        """
        dsr, c = self._dsr, self._settings.contact
        self.move_line_to(start, vel_mm_s, stage)
        start_z = float(start[2])
        self._check(dsr.set_ref_coord(dsr.DR_BASE), 'ABORTED', stage, 'set_ref_coord')
        self._check(dsr.task_compliance_ctrl(list(c.stiffness)), 'ABORTED', stage,
                    'task_compliance_ctrl')
        try:
            ret = dsr.set_desired_force([0.0, 0.0, -c.target_force_n, 0.0, 0.0, 0.0],
                                        [0, 0, 1, 0, 0, 0], mod=dsr.DR_FC_MOD_REL)
            self._check(ret, 'ABORTED', stage, 'set_desired_force')
            return self._wait_for_contact(start_z, stage)
        finally:
            dsr.release_force()
            dsr.release_compliance_ctrl()

    def _wait_for_contact(self, start_z: float, stage: str) -> float:
        dsr, c = self._dsr, self._settings.contact
        deadline = time.monotonic() + c.timeout_s
        while True:
            met = dsr.check_force_condition(dsr.DR_AXIS_Z, min=c.contact_force_n, ref=dsr.DR_BASE)
            z = self.current_posx()[2]
            if force_condition_met(met):
                self._log(f'닿음: z {z:.1f} mm')
                return z
            if start_z - z > c.max_down_mm:
                raise MotionError('PLACE_OFFSET', stage,
                                  f'{c.max_down_mm:.0f} mm 내려가도 닿지 않음 (z {z:.1f})')
            if time.monotonic() > deadline:
                raise MotionError('TIMEOUT', stage, f'{c.timeout_s:.0f} 초 동안 닿지 않음')
            time.sleep(CONTACT_POLL_S)

    # ------------------------------------------------ 옆으로 밀기
    def push_until_contact(self, start, move: PushMove, vel_mm_s: float, stage: str) -> float:
        """start 에서 move 방향(x · y)으로 move.force_n 으로 밀다가 닿으면 멈춘다. 민 거리(mm)를 돌려준다.

        두산 순서는 lower_until_contact 와 같고 방향 · 멈춤 판정만 다르다:
          set_ref_coord(DR_BASE) → task_compliance_ctrl → set_desired_force(미는 축만)
          → check_force_condition(미는 축) == 0 이면 닿음
          → (finally) release_force · release_compliance_ctrl
        닿은 뒤 민 거리가 예상보다 짧거나, 너무 멀리 가도 안 닿으면 MotionError (push.judge_push).
        """
        dsr, p = self._dsr, self._settings.push
        if p is None:
            raise MotionError('ABORTED', stage, 'robot.yaml 에 push 설정이 없음')
        self.move_line_to(start, vel_mm_s, stage)
        self._check(dsr.set_ref_coord(dsr.DR_BASE), 'ABORTED', stage, 'set_ref_coord')
        self._check(dsr.task_compliance_ctrl(list(p.stiffness)), 'ABORTED', stage,
                    'task_compliance_ctrl')
        try:
            ret = dsr.set_desired_force(move.force_vector(), move.selection(),
                                        mod=dsr.DR_FC_MOD_REL)
            self._check(ret, 'ABORTED', stage, 'set_desired_force')
            moved, touched = self._wait_for_push_contact(start, move, p, stage)
        finally:
            dsr.release_force()
            dsr.release_compliance_ctrl()
        failure = judge_push(moved, touched, move, p)
        if failure is not None:
            raise MotionError(failure[0], stage, failure[1])
        self._log(f'밀기 닿음: {moved:.1f} mm (예상 {move.expect_mm:.0f})')
        return moved

    def _wait_for_push_contact(self, start, move: PushMove, p: PushConfig,
                               stage: str) -> tuple[float, bool]:
        """닿을 때까지 기다린다. (민 거리, 닿았는지). 시간 초과는 바로 MotionError."""
        dsr = self._dsr
        axis = dsr.DR_AXIS_X if move.direction.axis == 'x' else dsr.DR_AXIS_Y
        threshold = p.contact_force_n(move)
        deadline = time.monotonic() + p.timeout_s
        while True:
            met = dsr.check_force_condition(axis, min=threshold, ref=dsr.DR_BASE)
            moved = move.moved_mm(start, self.current_posx())
            if force_condition_met(met):
                return moved, True
            if moved > p.max_travel_mm(move):
                return moved, False
            if time.monotonic() > deadline:
                raise MotionError('TIMEOUT', stage, f'{p.timeout_s:.0f} 초 동안 밀어도 닿지 않음')
            time.sleep(CONTACT_POLL_S)

    # ------------------------------------------------ 정지
    def stop(self) -> None:
        """모션 정지 서비스 직접 호출 (DR_QSTOP: 최대 감속 정지).

        Ctrl+C 를 누르면 rclpy 기본 처리기가 기본 컨텍스트를 먼저 끈다. 그래서 정지 요청은
        새 컨텍스트 · 새 노드로 따로 연결해서 보낸다. 실패하면 TP 비상정지를 쓰라고 알린다.
        """
        try:
            send_move_stop(self._settings.robot_id, int(self._dsr.DR_QSTOP))
            print('정지 요청 보냄 (DR_QSTOP)')
        except Exception as e:
            print(f'정지 서비스 호출 실패 → TP 비상정지를 쓰세요: {e!r}')

    # ------------------------------------------------ 그리퍼에 넘길 두산 함수
    def gripper_functions(self) -> dict:
        dsr = self._dsr
        return {
            'set_digital_output': dsr.set_digital_output,
            'add_modbus_signal': dsr.add_modbus_signal,
            'set_modbus_output': dsr.set_modbus_output,
            'get_modbus_input': dsr.get_modbus_input,
            'DR_MODBUS_REG_OUTPUT': dsr.DR_MODBUS_REG_OUTPUT,
        }

    # ------------------------------------------------ 관찰 이동용 (packing_looping 12-01). 동기 호출, 결과만 돌려줌
    def current_posj(self):
        """get_current_posj → 관절각 6개 (deg) 또는 None."""
        r = self._dsr.get_current_posj()
        return [float(v) for v in list(r)[:6]] if _six(r) else None

    def ikin_posj(self, posx, sol: int):
        """ikin(posx, sol, DR_BASE) → 관절각 6개 또는 None (ROS 2 ikin 은 성공 여부가 없어 fkin 으로 따로 확인)."""
        r = self._dsr.ikin(self._posx(list(posx)), int(sol), ref=self._dsr.DR_BASE)
        return [float(v) for v in list(r)[:6]] if _six(r) else None

    def fkin_posx(self, posj):
        r = self._dsr.fkin(self._posj(list(posj)), ref=self._dsr.DR_BASE)
        return [float(v) for v in list(r)[:6]] if _six(r) else None

    def solution_space_or_none(self):
        sol = self._dsr.get_current_solution_space()
        return sol if isinstance(sol, int) and sol >= 0 else None

    def movejx_once(self, posx, vel_deg_s: float, acc_deg_s2: float, sol: int) -> bool:
        """movejx (동기: 서비스 응답까지 기다림, DSR_ROBOT2 sync_type=0). 반환 성공 여부.
        [확인됨: DSR_ROBOT2._movejx → MoveJointx.Request vel deg/s · acc deg/s² · ref · sol, success bool]"""
        ret = self._dsr.movejx(self._posx(list(posx)), vel=float(vel_deg_s), acc=float(acc_deg_s2),
                               ref=self._dsr.DR_BASE, sol=int(sol))
        return dsr_ok(ret)

    def movej_once(self, posj_deg, vel_deg_s: float, acc_deg_s2: float) -> bool:
        """movej (동기). 관절 홈 같은 관절 목표 (역기구학 없음). 반환 성공 여부. [12-02 화면 수동 조작 '홈으로']"""
        ret = self._dsr.movej(self._posj(list(posj_deg)), vel=float(vel_deg_s), acc=float(acc_deg_s2))
        return dsr_ok(ret)

    # ------------------------------------------------ 공통
    def _solution_space(self, stage: str) -> int:
        """get_current_solution_space: 성공 0 ~ 7, 실패 −1."""
        sol = self._dsr.get_current_solution_space()
        if not isinstance(sol, int) or sol < 0:
            raise MotionError('ABORTED', stage, f'get_current_solution_space 실패 ({sol!r})')
        return sol

    @staticmethod
    def _check(ret, code: str, stage: str, what: str) -> None:
        if not dsr_ok(ret):
            raise MotionError(code, stage, f'{what} 실패 (반환값 {ret!r})')


def _six(v) -> bool:
    try:
        return not isinstance(v, (int, float)) and len(v) >= 6 and all(math.isfinite(float(x)) for x in list(v)[:6])
    except (TypeError, ValueError):
        return False

"""OnRobot RG2 그리퍼 (두산 API 로 제어). DSR_ROBOT2 를 직접 import 하지 않는다.

두산 함수는 robot.py 가 import 한 뒤 인자로 넘겨준다 → 가짜 함수로 pytest 가능.

모드 (robot.yaml gripper.mode)
  virtual : 에뮬레이터용. 로그만 남기고 폭은 읽지 못함 (None)
  digital : A 방법. 컨트롤러 디지털 출력 set_digital_output 으로 열기 · 닫기만. 폭 · 힘 설정 불가
            닫기 순서는 협동1 실물 검증 [확인됨], 열기 순서는 [확인 필요]
  modbus  : C 방법. 컨트롤러 Modbus (add_modbus_signal · set_modbus_output · get_modbus_input) 로
            RG2 레지스터에 폭 · 힘을 쓰고 실제 폭을 읽음 [확인 필요: 첫 시험]
            레지스터 번호는 팀 test/common/onrobot.py 기준 (slave 65, 힘 0 · 폭 1 · 명령 2, 폭 읽기 267)

DSR_ROBOT2 반환값: 성공 0, 실패 −1. Modbus 함수는 서비스 예외 시 UnboundLocalError 가 날 수 있어 감싼다.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable, Optional

RG2_MOVE_COMMAND = 16          # 레지스터 2 에 쓰면 지정 폭 · 힘으로 움직임 (팀 onrobot.py)
TENTHS = 10.0                  # RG2 레지스터 단위: 0.1 mm, 0.1 N
DEFAULT_OPEN_FORCE_N = 20.0    # 열 때 힘 (물건을 누르지 않으므로 크게 상관없음)
MOTION_START_S = 0.2           # 명령 직후 RG2 가 '움직임' 비트를 켤 때까지 기다림 [추정: 실물 확인 필요]
STATUS_POLL_S = 0.05           # 상태 비트를 다시 읽는 간격
STATUS_FUNCTION = 'FC3'        # 팀 pack_control_sim/rg2_modbus.py 와 같은 holding register 읽기


class GripperError(Exception):
    """그리퍼 명령 실패 (두산 함수가 0 이 아닌 값을 돌려주거나 예외)."""


def call_dsr(fn: Callable, what: str, *args, **kwargs):
    """두산 함수를 부르고, 0 이 아니거나 예외면 GripperError."""
    try:
        ret = fn(*args, **kwargs)
    except Exception as e:  # Modbus 함수의 UnboundLocalError 포함
        raise GripperError(f'{what} 예외: {e!r}') from e
    if ret != 0:
        raise GripperError(f'{what} 실패 (반환값 {ret})')
    return ret


def grip_ok(measured_mm: Optional[float], expected_mm: float, tol_mm: float) -> Optional[bool]:
    """닫은 뒤 폭으로 잡기 판단. 폭을 못 읽으면 None (판단 안 함)."""
    if measured_mm is None:
        return None
    return abs(measured_mm - expected_mm) <= tol_mm


# ---------------------------------------------------------------- 가상
class VirtualGripper:
    """에뮬레이터용. 명령만 로그로 남긴다."""

    def __init__(self, log: Callable[[str], None] = print):
        self._log = log

    def setup(self) -> None:
        self._log('[가상 그리퍼] 준비')

    def open(self, width_mm: float) -> None:
        self._log(f'[가상 그리퍼] 열기 {width_mm:.0f} mm')

    def grip(self, width_mm: float, force_n: float) -> Optional[float]:
        self._log(f'[가상 그리퍼] 닫기 목표 {width_mm:.0f} mm, 힘 {force_n:.0f} N')
        return None


# ---------------------------------------------------------------- A: 디지털 출력
@dataclass
class DigitalOutputGripper:
    """컨트롤러 디지털 출력으로 열기 · 닫기. 폭과 힘은 RG2 쪽 설정을 따른다."""
    set_digital_output: Callable
    close_sequence: list
    open_sequence: list
    settle_s: float = 1.0
    sleep: Callable[[float], None] = time.sleep

    def setup(self) -> None:
        pass

    def open(self, width_mm: float) -> None:
        self._run(self.open_sequence, '열기')

    def grip(self, width_mm: float, force_n: float) -> Optional[float]:
        self._run(self.close_sequence, '닫기')
        return None

    def _run(self, sequence, what: str) -> None:
        for channel, value in sequence:
            call_dsr(self.set_digital_output, f'RG2 {what} 디지털 출력 {channel}={value}',
                     int(channel), int(value))
        self.sleep(self.settle_s)


# ---------------------------------------------------------------- C: 두산 Modbus
@dataclass
class ModbusSettings:
    """robot.yaml gripper.modbus."""
    ip: str
    port: int
    slave_id: int
    reg_target_force: int
    reg_target_width: int
    reg_control: int
    reg_actual_width: int
    actual_width_reg_type: int

    @classmethod
    def from_config(cls, mb: dict) -> 'ModbusSettings':
        return cls(str(mb['ip']), int(mb['port']), int(mb['slave_id']),
                   int(mb['reg_target_force']), int(mb['reg_target_width']),
                   int(mb['reg_control']), int(mb['reg_actual_width']),
                   int(mb['actual_width_reg_type']))


@dataclass
class DoosanModbusGripper:
    """두산 컨트롤러 Modbus 로 RG2 레지스터에 직접 쓰고 읽는다.

    status (rg2_reader.RG2Reader) 가 있으면:
      - 명령 뒤 RG2 '움직임' 비트가 꺼질 때까지 기다린다 (정해진 시간만 기다리면 들기 중에 닫히는 문제, 12-03 실물)
      - 실제 폭 · '잡힘' 비트를 pymodbus 로 읽는다 (두산 get_modbus_input 267 은 항상 0.0, 11-28 C1)
    없으면 예전처럼 settle_s 만 기다리고 잡힘은 모른다 (None).
    """
    add_modbus_signal: Callable
    set_modbus_output: Callable
    get_modbus_input: Callable
    settings: ModbusSettings
    reg_output_type: int            # DSR_ROBOT2.DR_MODBUS_REG_OUTPUT (= 3)
    settle_s: float = 1.0
    sleep: Callable[[float], None] = time.sleep
    log: Callable[[str], None] = print
    status: Optional[object] = None          # read(function) → rg2_reader.Reading
    motion_timeout_s: float = 5.0
    clock: Callable[[], float] = time.monotonic

    SIGNAL_FORCE = 'rg2_force'
    SIGNAL_WIDTH = 'rg2_width'
    SIGNAL_CONTROL = 'rg2_control'
    SIGNAL_ACTUAL = 'rg2_actual_width'

    def setup(self) -> None:
        """컨트롤러에 Modbus 신호 4개를 등록한다 (프로그램 시작 시 1번)."""
        s = self.settings
        outputs = ((self.SIGNAL_FORCE, s.reg_target_force),
                   (self.SIGNAL_WIDTH, s.reg_target_width),
                   (self.SIGNAL_CONTROL, s.reg_control))
        for name, index in outputs:
            self._add_signal(name, self.reg_output_type, index)
        self._add_signal(self.SIGNAL_ACTUAL, s.actual_width_reg_type, s.reg_actual_width)

    def open(self, width_mm: float) -> None:
        self._move(width_mm, DEFAULT_OPEN_FORCE_N)

    def grip(self, width_mm: float, force_n: float) -> Optional[float]:
        """목표 폭으로 닫다가 force_n 에서 멈춘다. 멈춘 실제 폭을 돌려준다 (못 읽으면 None)."""
        self._move(width_mm, force_n)
        return self.read_width_mm()

    def gripped(self) -> Optional[bool]:
        """RG2 '잡힘' 비트. 상태를 읽지 않는 설정이면 None (판단 안 함)."""
        if self.status is None:
            return None
        return self._read_status().gripped

    def read_width_mm(self) -> Optional[float]:
        if self.status is not None:
            return self._read_status().width_mm
        try:
            raw = self.get_modbus_input(self.SIGNAL_ACTUAL)
        except Exception as e:
            self.log(f'[RG2] 폭 읽기 예외 → 폭 확인 생략: {e!r}')
            return None
        if not isinstance(raw, (int, float)) or raw < 0:
            self.log(f'[RG2] 폭 읽기 실패 (반환값 {raw!r}) → 폭 확인 생략')
            return None
        return raw / TENTHS

    def _move(self, width_mm: float, force_n: float) -> None:
        call_dsr(self.set_modbus_output, 'RG2 힘 쓰기', self.SIGNAL_FORCE, round(force_n * TENTHS))
        call_dsr(self.set_modbus_output, 'RG2 폭 쓰기', self.SIGNAL_WIDTH, round(width_mm * TENTHS))
        call_dsr(self.set_modbus_output, 'RG2 이동 명령', self.SIGNAL_CONTROL, RG2_MOVE_COMMAND)
        self._wait_until_stopped()

    def _wait_until_stopped(self) -> None:
        """손가락이 멈출 때까지 기다린다.

        제한 시간을 넘겨도 '잡힘' 비트가 켜져 있으면 경고만 하고 계속 (12-04 실물: 눕힌 초코비를 30° 기울여
        쥐면 움직임 비트가 3 초 넘게 켜져 있음). 잡힘도 꺼져 있으면 GripperError (그다음 단계로 가지 않음).
        """
        if self.status is None:
            self.sleep(self.settle_s)
            return
        self.sleep(MOTION_START_S)
        deadline = self.clock() + self.motion_timeout_s
        while (reading := self._read_status()).moving:
            if self.clock() > deadline:
                self._accept_if_gripped(reading)
                return
            self.sleep(STATUS_POLL_S)

    def _accept_if_gripped(self, reading) -> None:
        """제한 시간이 지났을 때: 잡힘 비트가 켜져 있으면 경고, 아니면 실패."""
        waited = f'RG2 가 {self.motion_timeout_s:.1f} 초 안에 멈추지 않음'
        if not reading.gripped:
            raise GripperError(f'{waited} (잡힘 신호 꺼짐)')
        self.log(f'⚠ {waited} · 잡힘 신호 켜짐 → 계속')

    def _read_status(self):
        reading = self.status.read(STATUS_FUNCTION)
        if not reading.ok:
            raise GripperError(f'RG2 상태 읽기 실패: {reading.error}')
        return reading

    def _add_signal(self, name: str, reg_type: int, index: int) -> None:
        s = self.settings
        call_dsr(self.add_modbus_signal, f'Modbus 신호 등록 {name}',
                 s.ip, s.port, name, reg_type, index, 0, s.slave_id)


# ---------------------------------------------------------------- 만들기
def make_gripper(cfg: dict, dsr: Optional[dict] = None, log: Callable[[str], None] = print):
    """robot.yaml gripper.mode 에 맞는 그리퍼를 만든다.

    dsr: 두산 함수 · 상수 dict (robot.DoosanRobot.gripper_functions()). virtual 이면 필요 없음.
    """
    gripper = cfg['gripper']
    made = _make(cfg, dsr, log)
    # 잡기 확인: strict = 폭이 예상과 다르면 실패 처리 / warn = 경고만 하고 계속 (폭 읽기 확인 전)
    made.check_strict = str(gripper.get('grip_check_mode', 'strict')).lower() != 'warn'
    return made


def _make(cfg: dict, dsr: Optional[dict], log: Callable[[str], None]):
    gripper = cfg['gripper']
    mode = gripper['mode']
    settle = float(gripper['settle_s'])
    if mode == 'virtual':
        return VirtualGripper(log)
    if mode == 'digital':
        return DigitalOutputGripper(dsr['set_digital_output'], gripper['digital_close_sequence'],
                                    gripper['digital_open_sequence'], settle)
    if mode == 'modbus':
        return DoosanModbusGripper(dsr['add_modbus_signal'], dsr['set_modbus_output'],
                                   dsr['get_modbus_input'],
                                   ModbusSettings.from_config(gripper['modbus']),
                                   dsr['DR_MODBUS_REG_OUTPUT'], settle, log=log,
                                   status=_make_status_reader(cfg, log),
                                   motion_timeout_s=float(gripper.get('motion_timeout_s', 5.0)))
    raise ValueError(f'gripper.mode 가 잘못됨: {mode!r} (virtual | digital | modbus)')


def _make_status_reader(cfg: dict, log: Callable[[str], None], connect: Optional[Callable] = None):
    """gripper.status_read: pymodbus → RG2Reader, none → None (예전처럼 settle_s 대기 · 잡힘 확인 없음).

    pymodbus 로 정했는데 연결이 안 되면 실행하지 않는다 (확인 없이 놓기 단계로 가면 물건을 깔고 뭉갬, 12-03 실물).
    """
    mode = str(cfg['gripper'].get('status_read', 'none')).lower()
    if mode == 'none':
        log('[RG2] 상태 읽기 끔 → 닫은 뒤 고정 시간만 기다리고 잡힘은 확인하지 않음')
        return None
    if mode != 'pymodbus':
        raise ValueError(f'gripper.status_read 가 잘못됨: {mode!r} (pymodbus | none)')
    from .rg2_reader import RG2Reader, Target
    try:
        return (connect or RG2Reader)(Target.from_config(cfg))
    except Exception as e:  # pymodbus 없음 · 네트워크 · 연결 실패
        raise GripperError(f'RG2 상태 읽기 연결 실패: {e!r}. 확인 없이 돌리려면 '
                           'robot.yaml gripper.status_read: none') from e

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


class GripperError(Exception):
    """그리퍼 명령 실패 (두산 함수가 0 이 아닌 값을 돌려주거나 예외)."""


SLOW_CALL_S = 0.2                      # [진단 12-02] 이보다 오래 걸린 두산 호출은 slow_log 로 알림
slow_log: Optional[Callable[[str], None]] = None   # 실물 노드가 로거를 넣음 (없으면 알리지 않음)


def call_dsr(fn: Callable, what: str, *args, **kwargs):
    """두산 함수를 부르고, 0 이 아니거나 예외면 GripperError."""
    t0 = time.monotonic()
    try:
        ret = fn(*args, **kwargs)
    except Exception as e:  # Modbus 함수의 UnboundLocalError 포함
        raise GripperError(f'{what} 예외: {e!r}') from e
    finally:
        dt = time.monotonic() - t0
        if dt > SLOW_CALL_S and slow_log is not None:
            slow_log(f'[느린호출] {what} {dt:.2f} s')
    if ret != 0:
        raise GripperError(f'{what} 실패 (반환값 {ret})')
    return ret


def grip_ok(measured_mm: Optional[float], expected_mm: float, tol_mm: float) -> Optional[bool]:
    """닫은 뒤 폭으로 잡기 판단. 폭을 못 읽으면 None (판단 안 함)."""
    if measured_mm is None:
        return None
    return abs(measured_mm - expected_mm) <= tol_mm


# RG2 상태 레지스터(268) 비트 (팀 onrobot.py get_status · OnRobot RG2 Modbus 표)
STATUS_BUSY_BIT = 0            # 움직이는 중 (새 명령 안 받음)
STATUS_GRIP_BIT = 1            # 안쪽 · 바깥쪽 잡힘 감지 (설정 힘에 닿아서 멈춤)
POLL_S = 0.1                   # 움직이는 중 비트를 다시 읽는 간격
MIN_VALID_WIDTH_MM = 0.5       # 이보다 작은 폭은 '읽기 실패' 로 봄 (11-28 · 11-30 실물: 쥐었는데 0.0)
#   쥐는 목표 폭은 항상 물건 폭 − grip_squeeze(2 mm) 라 손가락이 0 까지 닫힐 일이 없다


def grip_detected_from_status(raw) -> Optional[bool]:
    """상태 레지스터 값 → 잡힘 여부. 못 읽었으면 None."""
    if not isinstance(raw, int) or isinstance(raw, bool) or raw < 0:
        return None
    return bool(raw >> STATUS_GRIP_BIT & 1)


class PcModbusReader:
    """PC 가 RG2 Compute Box(192.168.1.1:502)를 pymodbus 로 직접 읽는다 (팀 onrobot.py 와 같은 FC3 holding).

    두산 컨트롤러 Modbus 로 읽으면 폭이 0.0 으로만 나와서(11-28 · 11-30 실물) 읽기만 이쪽으로 한다.
    쓰기(폭 · 힘 · 이동)는 그대로 두산 컨트롤러 Modbus. 연결이 안 되면 None 을 돌려주고 호출 쪽이 컨트롤러로 읽는다.
    """

    def __init__(self, ip: str, port: int, slave_id: int, timeout_s: float = 1.0,
                 log: Callable[[str], None] = print, client=None):
        self.ip, self.port, self.slave_id, self.log = ip, port, slave_id, log
        self._client = client
        self._timeout_s = timeout_s
        self._warned = False

    def _connect(self):
        if self._client is None:
            try:
                from pymodbus.client import ModbusTcpClient
            except ImportError as e:
                self._warn(f'pymodbus 없음 → PC 직접 읽기 못 함: {e}')
                return None
            self._client = ModbusTcpClient(self.ip, port=self.port, timeout=self._timeout_s)
        try:
            if not self._client.connected and not self._client.connect():
                self._warn(f'{self.ip}:{self.port} 연결 실패 → 컨트롤러로 읽음')
                return None
        except Exception as e:  # 네트워크 예외
            self._warn(f'{self.ip}:{self.port} 연결 예외 → 컨트롤러로 읽음: {e!r}')
            return None
        return self._client

    def read(self, address: int) -> Optional[int]:
        client = self._connect()
        if client is None:
            return None
        try:
            r = client.read_holding_registers(address=address, count=1, slave=self.slave_id)
        except Exception as e:
            self._warn(f'레지스터 {address} 읽기 예외: {e!r}')
            return None
        if r.isError():
            self._warn(f'레지스터 {address} 읽기 오류: {r}')
            return None
        return int(r.registers[0])

    def _warn(self, text: str) -> None:
        if not self._warned:                  # 같은 경고를 집을 때마다 찍지 않음
            self.log(f'[RG2 PC 읽기] {text}')
            self._warned = True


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
    reg_status: int = 268          # 읽기, 비트 1 = 잡힘 감지
    read_source: str = 'controller'  # pc: PC 가 pymodbus 로 직접 읽음 (먼저) · controller: 두산 컨트롤러만

    @classmethod
    def from_config(cls, mb: dict) -> 'ModbusSettings':
        source = str(mb.get('read_source', 'controller')).lower()
        if source not in ('pc', 'controller'):
            raise ValueError(f"gripper.modbus.read_source 는 pc | controller: {source!r}")
        return cls(str(mb['ip']), int(mb['port']), int(mb['slave_id']),
                   int(mb['reg_target_force']), int(mb['reg_target_width']),
                   int(mb['reg_control']), int(mb['reg_actual_width']),
                   int(mb['actual_width_reg_type']), int(mb.get('reg_status', 268)), source)


@dataclass
class DoosanModbusGripper:
    """두산 컨트롤러 Modbus 로 RG2 레지스터에 직접 쓰고 읽는다."""
    add_modbus_signal: Callable
    set_modbus_output: Callable
    get_modbus_input: Callable
    settings: ModbusSettings
    reg_output_type: int            # DSR_ROBOT2.DR_MODBUS_REG_OUTPUT (= 3)
    settle_s: float = 1.0
    sleep: Callable[[float], None] = time.sleep
    log: Callable[[str], None] = print

    SIGNAL_FORCE = 'rg2_force'
    SIGNAL_WIDTH = 'rg2_width'
    SIGNAL_CONTROL = 'rg2_control'
    SIGNAL_ACTUAL = 'rg2_actual_width'
    SIGNAL_STATUS = 'rg2_status'
    pc_reader: Optional[PcModbusReader] = None
    move_timeout_s: float = 8.0      # settle_s 뒤 '움직이는 중' 이 꺼지길 기다리는 최대 시간

    def setup(self) -> None:
        """컨트롤러에 Modbus 신호 4개를 등록한다 (프로그램 시작 시 1번)."""
        s = self.settings
        outputs = ((self.SIGNAL_FORCE, s.reg_target_force),
                   (self.SIGNAL_WIDTH, s.reg_target_width),
                   (self.SIGNAL_CONTROL, s.reg_control))
        for name, index in outputs:
            self._add_signal(name, self.reg_output_type, index)
        self._add_signal(self.SIGNAL_ACTUAL, s.actual_width_reg_type, s.reg_actual_width)
        self._add_signal(self.SIGNAL_STATUS, s.actual_width_reg_type, s.reg_status)

    def open(self, width_mm: float) -> None:
        self._move(width_mm, DEFAULT_OPEN_FORCE_N)

    def grip(self, width_mm: float, force_n: float) -> Optional[float]:
        """목표 폭으로 닫다가 force_n 에서 멈춘다. 멈춘 실제 폭을 돌려준다 (못 읽으면 None)."""
        self._move(width_mm, force_n)
        return self.read_width_mm()

    def read_width_mm(self) -> Optional[float]:
        raw = self._read(self.SIGNAL_ACTUAL, self.settings.reg_actual_width, '폭')
        if raw is None:
            return None
        width = raw / TENTHS
        if width < MIN_VALID_WIDTH_MM:
            self.log(f'[RG2] 폭 {width:.1f} mm → 읽기 실패로 봄 (손가락이 0 까지 닫힐 일 없음) → 폭 확인 생략')
            return None
        return width

    def grip_detected(self) -> Optional[bool]:
        """RG2 상태 비트 '잡힘 감지'. 못 읽으면 None (판단 안 함)."""
        return grip_detected_from_status(self._read(self.SIGNAL_STATUS, self.settings.reg_status, '상태'))

    def _read(self, signal: str, address: int, what: str) -> Optional[int]:
        """PC 직접 읽기(설정 시) → 안 되면 두산 컨트롤러 Modbus."""
        if self.pc_reader is not None:
            raw = self.pc_reader.read(address)
            if raw is not None:
                return raw
        try:
            raw = self.get_modbus_input(signal)
        except Exception as e:
            self.log(f'[RG2] {what} 읽기 예외 → 확인 생략: {e!r}')
            return None
        if isinstance(raw, float) and not isinstance(raw, bool):
            raw = int(round(raw))
        if not isinstance(raw, int) or raw < 0:
            self.log(f'[RG2] {what} 읽기 실패 (반환값 {raw!r}) → 확인 생략')
            return None
        return raw

    def _move(self, width_mm: float, force_n: float) -> None:
        call_dsr(self.set_modbus_output, 'RG2 힘 쓰기', self.SIGNAL_FORCE, round(force_n * TENTHS))
        call_dsr(self.set_modbus_output, 'RG2 폭 쓰기', self.SIGNAL_WIDTH, round(width_mm * TENTHS))
        call_dsr(self.set_modbus_output, 'RG2 이동 명령', self.SIGNAL_CONTROL, RG2_MOVE_COMMAND)
        self.sleep(self.settle_s)
        self.wait_until_stopped()

    def wait_until_stopped(self) -> Optional[bool]:
        """상태 비트 0(움직이는 중)이 꺼질 때까지 기다린다. 멈췄으면 True, 시간 넘김 False, 상태를 못 읽으면 None.

        11-30 rg2_probe 실측: 힘 6 N 에서는 약 12 mm/s 라 110 → 50 에 5 초 가까이 걸림 (1.5 초 뒤에도 움직이는 중).
        settle_s(1 초)만 기다리면 닫히는 중에 잡힘 비트를 읽어 빈손으로 잘못 보고, 덜 닫힌 채 들어 올린다.
        """
        waited = 0.0
        while True:
            raw = self._read(self.SIGNAL_STATUS, self.settings.reg_status, '상태')
            if raw is None:
                return None
            if not raw >> STATUS_BUSY_BIT & 1:
                return True
            if waited >= self.move_timeout_s:
                self.log(f'[RG2] {self.settle_s + waited:.1f} 초 지나도 움직이는 중 → 그대로 진행 (막혔는지 확인)')
                return False
            self.sleep(POLL_S)
            waited += POLL_S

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
    made = _make(gripper, dsr, log)
    # 잡기 확인: strict = 폭이 예상과 다르면 실패 처리 / warn = 경고만 하고 계속 (폭 읽기 확인 전)
    made.check_strict = str(gripper.get('grip_check_mode', 'strict')).lower() != 'warn'
    # 빈손 확인: RG2 상태 '잡힘 감지' 비트. strict = 안 잡혔으면 실패 · warn = 경고만 · off = 안 봄
    made.detect_mode = str(gripper.get('grip_detect_mode', 'strict')).lower()
    if made.detect_mode not in ('strict', 'warn', 'off'):
        raise ValueError(f"gripper.grip_detect_mode 는 strict | warn | off: {made.detect_mode!r}")
    return made


def _make(gripper: dict, dsr: Optional[dict], log: Callable[[str], None]):
    mode = gripper['mode']
    settle = float(gripper['settle_s'])
    if mode == 'virtual':
        return VirtualGripper(log)
    if mode == 'digital':
        return DigitalOutputGripper(dsr['set_digital_output'], gripper['digital_close_sequence'],
                                    gripper['digital_open_sequence'], settle)
    if mode == 'modbus':
        settings = ModbusSettings.from_config(gripper['modbus'])
        made = DoosanModbusGripper(dsr['add_modbus_signal'], dsr['set_modbus_output'],
                                   dsr['get_modbus_input'], settings,
                                   dsr['DR_MODBUS_REG_OUTPUT'], settle, log=log)
        made.move_timeout_s = float(gripper.get('move_timeout_s', 8.0))
        if settings.read_source == 'pc':
            made.pc_reader = PcModbusReader(settings.ip, settings.port, settings.slave_id, log=log)
        return made
    raise ValueError(f'gripper.mode 가 잘못됨: {mode!r} (virtual | digital | modbus)')

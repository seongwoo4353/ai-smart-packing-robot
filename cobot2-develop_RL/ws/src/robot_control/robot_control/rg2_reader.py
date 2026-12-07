"""RG2 실제 폭 · 상태를 pymodbus 로 직접 읽는다 (읽기 전용 — 그리퍼에 쓰지 않는다).

왜: 두산 get_modbus_input 으로 267 을 읽으면 항상 0.0 mm (트러블슈팅 11-28 C1).
    팀원 코드(pack_control_sim/rg2_modbus.py)는 pymodbus 로 RG2 에 직접 붙어 FC3 로 읽는다.
레지스터 (OnRobot RG2, 장치 65): 267 실제 폭 (0.1 mm) · 268 상태 비트
    상태 비트 0 움직이는 중 · 1 잡힘 · 2 ~ 6 안전 스위치 · 회로
RG2 는 실제 쥐는 힘을 알려 주지 않는다 (힘은 쓰기만 됨). ROS · DSR_ROBOT2 를 import 하지 않는다.
"""
from __future__ import annotations

from dataclasses import dataclass

WIDTH_REGISTER = 267
TENTHS = 10.0
STATUS_BITS = ('움직임', '잡힘', '안전2', '안전3', '안전4', '안전5', '안전6')
MOVING_BIT = 0
GRIP_BIT = 1
UNIT_KEYWORDS = ('slave', 'device_id', 'unit')   # pymodbus 3.0 ~ 3.9 · 3.10 ~ · 2.x
FUNCTIONS = ('FC3', 'FC4')                       # holding · input register


@dataclass(frozen=True)
class Target:
    ip: str
    port: int
    unit: int

    @classmethod
    def from_config(cls, cfg: dict) -> 'Target':
        modbus = cfg['gripper']['modbus']
        return cls(str(modbus['ip']), int(modbus['port']), int(modbus['slave_id']))


@dataclass(frozen=True)
class Reading:
    """한 번 읽은 결과. 읽기 실패면 error 에 이유, 값은 None."""
    function: str
    width_raw: int | None = None
    status_raw: int | None = None
    error: str = ''

    @property
    def ok(self) -> bool:
        return not self.error

    @property
    def width_mm(self) -> float | None:
        return None if self.width_raw is None else self.width_raw / TENTHS

    @property
    def moving(self) -> bool | None:
        return self._bit(MOVING_BIT)

    @property
    def gripped(self) -> bool | None:
        return self._bit(GRIP_BIT)

    def _bit(self, bit: int) -> bool | None:
        return None if self.status_raw is None else bool((self.status_raw >> bit) & 1)

    def describe(self) -> str:
        if self.error:
            return f'{self.function}: 실패 ({self.error})'
        on = [name for bit, name in enumerate(STATUS_BITS) if (self.status_raw >> bit) & 1]
        return (f'{self.function}: 폭 {self.width_mm:6.1f} mm (원시 {self.width_raw:4d})'
                f' · 상태 {self.status_raw:#06x} [{", ".join(on) or "없음"}]')


class RG2Reader:
    """pymodbus 로 RG2 에 붙어 267 · 268 을 읽기만 한다."""

    def __init__(self, target: Target, timeout_s: float = 1.0, client=None):
        if client is None:
            from pymodbus.client import ModbusTcpClient
            client = ModbusTcpClient(target.ip, port=target.port, timeout=timeout_s)
        self._target, self._client = target, client
        self._unit_keyword: str | None = None
        if not self._client.connect():
            raise ConnectionError(f'RG2 {target.ip}:{target.port} 연결 실패')

    def read(self, function: str = 'FC3') -> Reading:
        readers = {'FC3': self._client.read_holding_registers, 'FC4': self._client.read_input_registers}
        try:
            response = self._call(readers[function], WIDTH_REGISTER, count=2)
            if response.isError():
                raise IOError(str(response))
        except Exception as error:                        # 진단용: 어떤 실패든 이유를 남긴다
            return Reading(function, error=repr(error))
        return Reading(function, response.registers[0], response.registers[1])

    def close(self) -> None:
        self._client.close()

    def _call(self, reader, address: int, count: int):
        """pymodbus 버전마다 장치 번호 인자 이름이 달라서, 처음 성공한 이름을 기억한다."""
        keywords = [self._unit_keyword] if self._unit_keyword else UNIT_KEYWORDS
        last_error: Exception | None = None
        for keyword in keywords:
            try:
                response = reader(address, count=count, **{keyword: self._target.unit})
            except TypeError as error:
                last_error = error
                continue
            self._unit_keyword = keyword
            return response
        raise last_error


class NoReader:
    """읽기를 끈 경우 (read:=none · 연결 실패). 항상 '읽지 않음'."""

    def read(self, function: str = 'FC3') -> Reading:
        return Reading(function, error='읽기 끔')

    def close(self) -> None:
        pass

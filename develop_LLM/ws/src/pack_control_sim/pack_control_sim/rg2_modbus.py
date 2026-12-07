"""OnRobot RG2 그리퍼 Modbus TCP (2026-11-29, 계획 파트 시험용).

팀 test/common/onrobot.py 와 같은 레지스터 · 같은 함수 이름. 다른 점: pymodbus 2.x · 3.x 어느 버전이든 동작.
  (onrobot.py 는 시리얼 인자 stopbits 등을 넘겨 pymodbus 3.16 에서 ModbusTcpClient 생성이 실패함)

레지스터 (장치 65): 0 힘(0.1 N) · 1 폭(0.1 mm) · 2 명령(16 = 지정 폭으로 이동) / 읽기 267 폭(0.1 mm) · 268 상태
상태 비트: 0 움직이는 중 · 1 잡힘 · 2 ~ 6 안전 스위치 · 회로
"""
from __future__ import annotations

UNIT = 65


class RG2:
    max_width = 1100       # 0.1 mm
    max_force = 400        # 0.1 N

    def __init__(self, ip: str = "192.168.1.1", port: int = 502, timeout: float = 1.0, client=None):
        if client is None:
            from pymodbus.client import ModbusTcpClient
            client = ModbusTcpClient(ip, port=int(port), timeout=timeout)
        self.client = client
        if not self.client.connect():
            raise ConnectionError(f"RG2 {ip}:{port} 연결 실패")
        self._unit_kw = None

    def _call(self, fn, *args, **kw):
        """pymodbus 버전마다 장치 번호 인자 이름이 다름: device_id (3.10~) · slave (3.x) · unit (2.x)."""
        names = [self._unit_kw] if self._unit_kw else ["device_id", "slave", "unit"]
        last = None
        for name in names:
            try:
                r = fn(*args, **kw, **{name: UNIT})
                self._unit_kw = name
                break
            except TypeError as e:
                last = e
        else:
            raise last
        if r.isError():
            raise ConnectionError(f"RG2 Modbus 오류: {r}")
        return r

    def _read(self, address: int) -> int:
        return self._call(self.client.read_holding_registers, address, count=1).registers[0]

    def get_width(self) -> float:
        return self._read(267) / 10.0

    def get_status(self) -> list[int]:
        v = self._read(268)
        return [(v >> k) & 1 for k in range(7)]

    def move_gripper(self, width_val: int, force_val: int = 400) -> None:
        w = max(0, min(int(width_val), self.max_width))
        f = max(0, min(int(force_val), self.max_force))
        self._call(self.client.write_registers, 0, values=[f, w, 16])

    def close_gripper(self, force_val: int = 400) -> None:
        self.move_gripper(0, force_val)

    def open_gripper(self, force_val: int = 400) -> None:
        self.move_gripper(self.max_width, force_val)

    def close_connection(self) -> None:
        self.client.close()

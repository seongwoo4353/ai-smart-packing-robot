"""gripper.py 시험: 가짜 두산 함수로 명령 순서 · 단위 · 실패 처리를 확인."""
import pytest

from robot_control.config import load_config
from robot_control.gripper import (DigitalOutputGripper, DoosanModbusGripper, GripperError,
                                   ModbusSettings, VirtualGripper, _make_status_reader, grip_ok,
                                   make_gripper)
from robot_control.rg2_reader import Reading


class FakeModbus:
    """add_modbus_signal · set_modbus_output · get_modbus_input 흉내."""

    def __init__(self, width_raw=500, set_ret=0):
        self.signals, self.writes = [], []
        self.width_raw, self.set_ret = width_raw, set_ret

    def add(self, ip, port, name, reg_type, index, value, slaveid):
        self.signals.append((name, reg_type, index, slaveid))
        return 0

    def set(self, name, value):
        self.writes.append((name, value))
        return self.set_ret

    def get(self, name):
        if isinstance(self.width_raw, Exception):
            raise self.width_raw
        return self.width_raw


def modbus_gripper(fake):
    settings = ModbusSettings.from_config(load_config()['gripper']['modbus'])
    return DoosanModbusGripper(fake.add, fake.set, fake.get, settings, reg_output_type=3,
                               settle_s=0.0, sleep=lambda s: None, log=lambda m: None)


def test_grip_ok():
    assert grip_ok(51.0, 50.0, 8.0) is True
    assert grip_ok(3.0, 50.0, 8.0) is False     # 놓침: 거의 끝까지 닫힘
    assert grip_ok(None, 50.0, 8.0) is None     # 폭을 못 읽음


def test_virtual_gripper_cannot_measure():
    assert VirtualGripper(log=lambda m: None).grip(45.0, 10.0) is None


def test_digital_output_runs_close_sequence():
    calls = []
    gripper = DigitalOutputGripper(lambda ch, v: calls.append((ch, v)) or 0,
                                   [[1, 0], [2, 0], [1, 1], [2, 0]], [[1, 0], [2, 1]],
                                   settle_s=0.0, sleep=lambda s: None)
    gripper.grip(45.0, 10.0)
    assert calls == [(1, 0), (2, 0), (1, 1), (2, 0)]


def test_digital_output_failure_raises():
    gripper = DigitalOutputGripper(lambda ch, v: -1, [[1, 1]], [[1, 0]], 0.0, lambda s: None)
    with pytest.raises(GripperError):
        gripper.grip(45.0, 10.0)


def test_modbus_setup_registers_four_signals_on_slave_65():
    fake = FakeModbus()
    modbus_gripper(fake).setup()
    assert [(name, index) for name, _, index, _ in fake.signals] == [
        ('rg2_force', 0), ('rg2_width', 1), ('rg2_control', 2), ('rg2_actual_width', 267)]
    assert {slave for *_, slave in fake.signals} == {65}


def test_modbus_grip_writes_tenths_and_reads_width():
    fake = FakeModbus(width_raw=502)
    width = modbus_gripper(fake).grip(45.0, 10.0)
    assert fake.writes == [('rg2_force', 100), ('rg2_width', 450), ('rg2_control', 16)]
    assert width == pytest.approx(50.2)


@pytest.mark.parametrize('raw', [-1, UnboundLocalError('ret')])
def test_modbus_width_read_failure_returns_none(raw):
    assert modbus_gripper(FakeModbus(width_raw=raw)).grip(45.0, 10.0) is None


def test_modbus_write_failure_raises():
    with pytest.raises(GripperError):
        modbus_gripper(FakeModbus(set_ret=-1)).open(70.0)


def test_make_gripper_virtual_by_default():
    assert isinstance(make_gripper(load_config(), None, log=lambda m: None), VirtualGripper)


# ---------------------------------------------------------------- RG2 상태 읽기 (12-03)
MOVING, GRIPPED, STOPPED_EMPTY = 0b01, 0b10, 0b00


class FakeStatus:
    """RG2Reader.read 흉내: 읽을 때마다 상태 값을 차례로 돌려주고, 끝나면 마지막 값을 반복."""

    def __init__(self, statuses, width_raw=480, error=''):
        self.statuses, self.width_raw, self.error, self.reads = list(statuses), width_raw, error, 0

    def read(self, function='FC3'):
        self.reads += 1
        if self.error:
            return Reading(function, error=self.error)
        status = self.statuses[min(self.reads, len(self.statuses)) - 1]
        return Reading(function, self.width_raw, status)


class FakeClock:
    """sleep 한 만큼만 시간이 흐른다."""

    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def status_gripper(status, timeout_s=3.0):
    clock = FakeClock()
    settings = ModbusSettings.from_config(load_config()['gripper']['modbus'])
    return DoosanModbusGripper(FakeModbus().add, FakeModbus().set, FakeModbus().get, settings,
                               reg_output_type=3, settle_s=1.0, sleep=clock.sleep, log=lambda m: None,
                               status=status, motion_timeout_s=timeout_s, clock=clock), clock


def test_grip_waits_until_fingers_stop():
    status = FakeStatus([MOVING, MOVING, GRIPPED])
    gripper, clock = status_gripper(status)
    assert gripper.grip(45.0, 10.0) == pytest.approx(48.0)      # 폭도 pymodbus 값
    assert status.reads == 4                                     # 움직임 2번 → 멈춤 → 폭 읽기
    assert clock.now < 1.0                                       # 고정 1 초를 기다리지 않음


def test_grip_times_out_when_fingers_keep_moving_without_grip():
    gripper, _ = status_gripper(FakeStatus([MOVING]), timeout_s=0.3)
    with pytest.raises(GripperError, match='멈추지 않음 \\(잡힘 신호 꺼짐\\)'):
        gripper.grip(45.0, 10.0)


def test_grip_continues_after_timeout_when_grip_bit_on():
    logs = []
    gripper, clock = status_gripper(FakeStatus([MOVING | GRIPPED]), timeout_s=0.3)
    gripper.log = logs.append
    assert gripper.grip(45.0, 10.0) == pytest.approx(48.0)
    assert 0.3 < clock.now < 1.0                                 # 제한 시간만큼만 기다림
    assert any('잡힘 신호 켜짐 → 계속' in m for m in logs)


def test_status_read_failure_raises():
    gripper, _ = status_gripper(FakeStatus([], error='timeout'))
    with pytest.raises(GripperError, match='상태 읽기 실패'):
        gripper.grip(45.0, 10.0)


@pytest.mark.parametrize('status, expected', [(GRIPPED, True), (STOPPED_EMPTY, False)])
def test_gripped_reads_grip_bit(status, expected):
    gripper, _ = status_gripper(FakeStatus([status]))
    assert gripper.gripped() is expected


def test_gripped_unknown_without_status():
    assert modbus_gripper(FakeModbus()).gripped() is None


def modbus_cfg(status_read):
    cfg = load_config()
    cfg['gripper'] = {**cfg['gripper'], 'status_read': status_read}
    return cfg


def test_status_reader_off_returns_none():
    assert _make_status_reader(modbus_cfg('none'), log=lambda m: None) is None


def test_status_reader_connect_failure_stops_run():
    def refuse(target):
        raise ConnectionError('timed out')
    with pytest.raises(GripperError, match='status_read: none'):
        _make_status_reader(modbus_cfg('pymodbus'), log=lambda m: None, connect=refuse)


def test_status_reader_rejects_unknown_mode():
    with pytest.raises(ValueError):
        _make_status_reader(modbus_cfg('maybe'), log=lambda m: None)

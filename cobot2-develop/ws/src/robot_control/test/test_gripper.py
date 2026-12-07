"""gripper.py 시험: 가짜 두산 함수로 명령 순서 · 단위 · 실패 처리를 확인."""
import pytest

from robot_control.config import load_config
from robot_control.gripper import (DigitalOutputGripper, DoosanModbusGripper, GripperError,
                                   ModbusSettings, VirtualGripper, grip_ok, make_gripper)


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

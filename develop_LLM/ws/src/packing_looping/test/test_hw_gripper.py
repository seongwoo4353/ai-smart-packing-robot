"""gripper.py 시험: 가짜 두산 함수로 명령 순서 · 단위 · 실패 처리를 확인."""
import pytest

from packing_looping.hw.config import load_config
from packing_looping.hw.gripper import (DigitalOutputGripper, DoosanModbusGripper, GripperError,
                                   ModbusSettings, PcModbusReader, VirtualGripper,
                                   grip_detected_from_status, grip_ok, make_gripper)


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


def test_modbus_setup_registers_signals_on_slave_65():
    fake = FakeModbus()
    modbus_gripper(fake).setup()
    assert [(name, index) for name, _, index, _ in fake.signals] == [
        ('rg2_force', 0), ('rg2_width', 1), ('rg2_control', 2), ('rg2_actual_width', 267),
        ('rg2_status', 268)]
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


# ---------------------------------------------------------------- 2026-11-30 빈손 확인
def test_zero_width_is_read_failure_not_measurement():
    """11-28 · 11-30 실물: 쥐었는데 0.0 → 읽기 실패로 봄 (목표 폭이 0 일 일 없음)."""
    assert modbus_gripper(FakeModbus(width_raw=0)).grip(50.0, 6.0) is None


@pytest.mark.parametrize('raw, expected', [(0b10, True), (0b00, False), (0b11, True), (-1, None), (None, None)])
def test_grip_detected_from_status_bit1(raw, expected):
    assert grip_detected_from_status(raw) is expected


class FakePc:
    def __init__(self, values):
        self.values, self.asked = values, []

    def read(self, address):
        self.asked.append(address)
        return self.values.get(address)


def test_pc_reader_first_then_controller_fallback():
    g = modbus_gripper(FakeModbus(width_raw=0b10))
    g.pc_reader = FakePc({267: 521, 268: 0})
    assert g.read_width_mm() == pytest.approx(52.1)
    assert g.grip_detected() is False                 # PC 값(0) 이 컨트롤러 값보다 먼저
    g.pc_reader = FakePc({})                           # PC 연결 안 됨 → 컨트롤러 값
    assert g.grip_detected() is True


def test_pc_reader_without_connection_returns_none():
    class Down:
        connected = False

        def connect(self):
            return False
    logs = []
    r = PcModbusReader('192.168.1.1', 502, 65, log=logs.append, client=Down())
    assert r.read(267) is None and r.read(268) is None and len(logs) == 1   # 경고는 한 번만


def test_make_gripper_modbus_reads_from_pc_and_detect_mode():
    cfg = load_config()
    cfg['gripper']['mode'] = 'modbus'
    fake = FakeModbus()
    dsr = {'add_modbus_signal': fake.add, 'set_modbus_output': fake.set, 'get_modbus_input': fake.get,
           'DR_MODBUS_REG_OUTPUT': 3}
    g = make_gripper(cfg, dsr, log=lambda m: None)
    assert isinstance(g.pc_reader, PcModbusReader) and g.detect_mode == 'strict'
    cfg['gripper']['grip_detect_mode'] = 'nope'
    with pytest.raises(ValueError):
        make_gripper(cfg, dsr, log=lambda m: None)


class StatusSeq:
    """PC 읽기 흉내: 상태(268)를 차례로 돌려줌 (움직이는 중 → 멈춤)."""

    def __init__(self, statuses, width=520):
        self.statuses, self.width = list(statuses), width

    def read(self, address):
        if address == 268:
            return self.statuses.pop(0) if len(self.statuses) > 1 else self.statuses[0]
        return self.width


def test_grip_waits_until_gripper_stops_before_judging():
    """11-30 실측: 힘 6 N 은 느려서 1 초 뒤에도 움직이는 중 → 멈춘 뒤 잡힘 비트를 본다."""
    slept = []
    g = modbus_gripper(FakeModbus())
    g.sleep = slept.append
    g.pc_reader = StatusSeq([0b01, 0b01, 0b01, 0b10])      # 움직이는 중 3번 → 멈춤 + 잡힘
    assert g.grip(50.0, 6.0) == pytest.approx(52.0)
    assert g.grip_detected() is True
    assert len(slept) == 1 + 3                              # settle 1번 + 0.1 초 3번


def test_wait_gives_up_after_timeout():
    g = modbus_gripper(FakeModbus())
    g.sleep, g.move_timeout_s = (lambda s: None), 0.3
    g.pc_reader = StatusSeq([0b01])                         # 계속 움직이는 중
    assert g.wait_until_stopped() is False

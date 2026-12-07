"""RG2 그리퍼 폭 · 상태 레지스터 점검 (로봇 팔은 움직이지 않는다).

  ros2 run robot_control rg2_probe                    # 읽기만: 폭(267) · 상태(268) · 손끝 오프셋(258 · 275), FC3 · FC4
  ros2 run robot_control rg2_probe --move 50 --force 6  # 그리퍼만 50 mm 로 닫기(힘 6 N) → 1 초 뒤 다시 읽기
  ros2 run robot_control rg2_probe --move 100           # 벌리기

확인 순서 (2026-11-30 빈손 사고 뒤)
  1. 읽기만 → FC3 에서 폭이 0 이 아닌 값이면 PC 직접 읽기(read_source: pc)가 된다
  2. 빈손으로 --move 50 --force 6 → '잡힘 감지 아니오', 폭 ≈ 50
  3. 오레오(짧은 변 52)를 손으로 넣고 --move 50 --force 6 → '잡힘 감지 예', 폭 ≈ 52
  2 · 3 이 맞으면 robot.yaml grip_detect_mode: strict 그대로 쓴다.
pymodbus 로 Compute Box(robot.yaml gripper.modbus.ip)에 바로 붙는다. 두산 노드 · 컨트롤러는 필요 없다.
"""
from __future__ import annotations

import argparse
import sys
import time

from .config import load_config
from .gripper import STATUS_BUSY_BIT, STATUS_GRIP_BIT, TENTHS

REGISTERS = ((258, '손끝 오프셋', 'mm'), (267, '폭', 'mm'), (268, '상태', 'bits'), (275, '폭(오프셋 포함)', 'mm'))


def describe(address: int, raw: int) -> str:
    if address == 268:
        bits = [name for bit, name in ((STATUS_BUSY_BIT, '움직이는 중'), (STATUS_GRIP_BIT, '잡힘 감지'),
                                       (2, '안전 스위치1'), (3, '안전 회로1'), (4, '안전 스위치2'),
                                       (5, '안전 회로2'), (6, '안전 스위치 눌림')) if raw >> bit & 1]
        grip = '예' if raw >> STATUS_GRIP_BIT & 1 else '아니오'
        return f'{raw:#06x} ({", ".join(bits) or "켜진 비트 없음"}) → 잡힘 감지 {grip}'
    return f'{raw} → {raw / TENTHS:.1f} mm'


def read_all(client, slave: int) -> None:
    for label, fn in (('FC3 holding', client.read_holding_registers), ('FC4 input', client.read_input_registers)):
        for address, name, _ in REGISTERS:
            try:
                r = fn(address=address, count=1, slave=slave)
                text = f'오류 {r}' if r.isError() else describe(address, int(r.registers[0]))
            except Exception as e:  # noqa: BLE001
                text = f'예외 {e!r}'
            print(f'  {label:11s} {address} {name:12s} {text}')


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--move', type=float, help='그리퍼를 이 폭(mm)으로 움직인 뒤 다시 읽기')
    ap.add_argument('--force', type=float, default=6.0, help='--move 힘 N (기본 6)')
    ap.add_argument('--ip', help='Compute Box 주소 (기본 robot.yaml)')
    args = ap.parse_args([a for a in (argv if argv is not None else sys.argv[1:]) if not a.startswith('--ros-args')])
    mb = load_config()['gripper']['modbus']
    ip, port, slave = args.ip or mb['ip'], int(mb['port']), int(mb['slave_id'])
    from pymodbus.client import ModbusTcpClient
    client = ModbusTcpClient(ip, port=port, timeout=2)
    if not client.connect():
        print(f'{ip}:{port} 연결 실패 — 로봇 랜선 · 컨트롤러 전원 · ping {ip} 확인')
        return 1
    try:
        print(f'[{ip}:{port} slave {slave}] 지금 값')
        read_all(client, slave)
        if args.move is not None:
            values = [round(args.force * TENTHS), round(args.move * TENTHS), 16]
            print(f'\n그리퍼 이동: 폭 {args.move:.0f} mm · 힘 {args.force:.0f} N (레지스터 0~2 ← {values})')
            r = client.write_registers(address=0, values=values, slave=slave)
            if r.isError():
                print(f'  쓰기 오류 {r}')
                return 1
            t0 = time.monotonic()
            time.sleep(0.3)
            while time.monotonic() - t0 < 10.0:          # 움직이는 중(비트 0)이 꺼질 때까지
                r = client.read_holding_registers(address=268, count=1, slave=slave)
                if r.isError() or not r.registers[0] >> STATUS_BUSY_BIT & 1:
                    break
                time.sleep(0.1)
            print(f'{time.monotonic() - t0:.1f} 초 뒤 (멈춘 뒤 값)')
            read_all(client, slave)
    finally:
        client.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())

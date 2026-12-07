#!/usr/bin/env python3
"""RG2 폭 · 상태 읽기 진단 (읽기 전용 — 그리퍼에 아무것도 쓰지 않는다).

같은 레지스터(267 폭 · 268 상태)를 FC3(holding) · FC4(input) 둘 다로 읽어, TP 에 보이는 폭과 맞는 쪽을 찾는다.
읽는 코드는 robot_control/rg2_reader.py (grip_measure 와 같이 씀).

실행 (ROS 빌드 필요 없음, 시스템 python3 + python3-pymodbus, 로봇 노드는 끈 상태 권장):
    python3 ws/src/robot_control/scripts/rg2_read_check.py               # 1초마다 10번
    python3 ws/src/robot_control/scripts/rg2_read_check.py --count 30 --period 0.5
읽는 동안 TP 로 그리퍼를 열고 닫아 보면서, 출력 폭이 TP 표시 · 자로 잰 폭과 같이 바뀌는지 본다.
IP · 포트 · 장치 번호는 config/robot.yaml gripper.modbus 에서 읽는다 (--ip 등으로 바꿀 수 있음).
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))
from robot_control.rg2_reader import FUNCTIONS, RG2Reader, Target  # noqa: E402,I100  (빌드 없이 실행)

CONFIG = PACKAGE_ROOT / 'config' / 'robot.yaml'


def load_target(args: argparse.Namespace) -> Target:
    configured = Target.from_config(yaml.safe_load(CONFIG.read_text(encoding='utf-8')))
    return Target(args.ip or configured.ip, args.port or configured.port, args.unit or configured.unit)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--count', type=int, default=10, help='읽는 횟수')
    parser.add_argument('--period', type=float, default=1.0, help='읽는 간격 (초)')
    parser.add_argument('--ip', default='', help='기본: robot.yaml gripper.modbus.ip')
    parser.add_argument('--port', type=int, default=0)
    parser.add_argument('--unit', type=int, default=0, help='장치 번호 (기본 robot.yaml slave_id)')
    return parser.parse_args()


def main() -> None:
    import pymodbus
    args = parse_args()
    target = load_target(args)
    print(f'RG2 {target.ip}:{target.port} 장치 {target.unit} · pymodbus {pymodbus.__version__} · 읽기 전용')
    gripper = RG2Reader(target)
    try:
        for index in range(1, args.count + 1):
            readings = [gripper.read(function) for function in FUNCTIONS]
            print(f'[{index:2d}] ' + '  |  '.join(reading.describe() for reading in readings), flush=True)
            if index < args.count:
                time.sleep(args.period)
    except KeyboardInterrupt:
        pass
    finally:
        gripper.close()


if __name__ == '__main__':
    main()

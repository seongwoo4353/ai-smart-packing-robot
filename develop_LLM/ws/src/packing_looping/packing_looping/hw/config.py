"""설정 파일(config/robot.yaml) 읽기.

빌드해서 설치한 경우: install/packing_looping/share/packing_looping/config/robot.yaml
소스에서 바로 실행·시험하는 경우: ws/src/packing_looping/config/robot.yaml
두 곳 중 있는 쪽을 읽는다. ROS 를 import 하지 않아 pytest 로 바로 시험할 수 있다.
"""
from __future__ import annotations

import os

import yaml

PACKAGE_NAME = 'packing_looping'
CONFIG_FILE = 'robot.yaml'


def default_config_path() -> str:
    """설치된 share 폴더를 먼저 찾고, 없으면 소스 폴더의 config 를 쓴다."""
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = os.path.join(get_package_share_directory(PACKAGE_NAME), 'config', CONFIG_FILE)
        if os.path.exists(installed):
            return installed
    except Exception:  # 빌드 전이거나 ROS 환경을 source 하지 않은 경우
        pass
    source_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    return os.path.join(source_root, 'config', CONFIG_FILE)


def load_config(path: str | None = None) -> dict:
    """robot.yaml 전체를 dict 로 읽는다."""
    with open(path or default_config_path(), encoding='utf-8') as f:
        return yaml.safe_load(f)

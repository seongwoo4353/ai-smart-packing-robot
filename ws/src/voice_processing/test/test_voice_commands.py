"""ROS 없이: python3 -m pytest ws/src/voice_processing/test/test_voice_commands.py"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from voice_processing.voice_commands import detect_command  # noqa: E402


@pytest.mark.parametrize("text,cmd", [
    ("멈춰", "stop"), ("정지!", "stop"), ("헬로 로키 멈춰", "stop"), ("취소해 줘", "cancel"),
    ("홈으로", "home"), ("홈으로 가", "home"), ("홈으로 돌아가", "home"), ("원위치", "home"),
    ("직접 교시", "teach"), ("직접 교시 모드로 바꿔", "teach"), ("교시 모드", "teach"),
])
def test_commands(text, cmd):
    assert detect_command(text) == cmd


@pytest.mark.parametrize("text", [
    "빼빼로 두 개 넣어 줘", "멈추지 말고 포장해 줘", "홈 위치 옆에 있는 오레오 넣어 줘", "직접 교시 끝나면 빼빼로 넣어줘",
])
def test_orders_are_not_commands(text):
    assert detect_command(text) is None

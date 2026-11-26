"""정지 · 취소 음성 명령 (Phase 1).

안전과 관련된 명령이라 LLM 을 거치지 않고 규칙으로 먼저 잡는다 (빠르고 확실하게).
지금은 **명령을 알아듣는 것까지만** 한다. 실제로 로봇을 멈추거나 작업을 취소하는 부분은
on_stop() / on_cancel() 에 비워 두었다. (제어 파트와 연결할 자리)
"""
import re

STOP = "stop"
CANCEL = "cancel"

# 공백 · 문장부호를 지운 뒤 비교한다.
_STOP_WORDS = ("멈춰", "멈춰줘", "멈춰요", "정지", "스톱", "스탑", "stop")
_CANCEL_WORDS = ("취소", "취소해", "취소해줘", "취소할게", "cancel")
_WAKE_WORDS = ("헤이로키", "헬로로키", "hellorokey", "heyrokey")


def _normalize(text):
    t = re.sub(r"[\s\.,!?~·]", "", text.lower())
    for w in _WAKE_WORDS:
        t = t.replace(w, "")
    return t


def detect_command(text):
    """'stop' / 'cancel' / None.

    문장 전체가 짧은 명령일 때만 잡는다. ("멈추지 말고 포장해 줘" 같은 문장을 잘못 잡지 않게)
    """
    t = _normalize(text)
    if not t or len(t) > 8:
        return None
    if any(w in t for w in _STOP_WORDS):
        return STOP
    if any(w in t for w in _CANCEL_WORDS):
        return CANCEL
    return None


def on_stop(node=None):
    """정지 명령을 받았을 때 할 일. TODO(제어 연결): 로봇 정지 (/pack Action 취소, 안전 정지)."""
    pass


def on_cancel(node=None):
    """취소 명령을 받았을 때 할 일. TODO(계획 · 제어 연결): 진행 중인 주문 · 작업 취소."""
    pass

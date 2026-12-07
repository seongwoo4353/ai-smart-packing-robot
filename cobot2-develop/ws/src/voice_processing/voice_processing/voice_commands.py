"""로봇 조작 음성 명령: 정지 · 취소 · 홈으로 · 직접 교시 (Phase 1).

안전과 관련된 명령이라 LLM 을 거치지 않고 규칙으로 먼저 잡는다 (빠르고 확실하게).
알아들은 명령은 /voice/command (std_msgs/String) 로 보낸다:
  "stop" / "cancel" / "home" / "teach"
실제 로봇 동작은 `manual_control` 노드가 /voice/command 를 받아서 한다 (2026-11-27 공통):
  stop   → 로봇 멈춤(move_stop) + 진행 중인 /pack 취소
  cancel → 진행 중인 /pack 취소
  home   → 자동 모드로 바꾸고 홈 자세로 이동
  teach  → 멈춘 뒤 수동 모드 (손목 콕핏 버튼을 누르고 손으로 이동). 끝나면 "홈으로"
웹 UI 개발자 모드 버튼도 같은 토픽을 보낸다.
"""
import re

STOP = "stop"
CANCEL = "cancel"
HOME = "home"
TEACH = "teach"
COMMANDS = (STOP, CANCEL, HOME, TEACH)

# 공백 · 문장부호를 지운 뒤 비교한다. 위에서부터 먼저 맞는 것 (정지가 가장 먼저)
_WORDS = (
    (STOP, ("멈춰", "멈춰줘", "멈춰요", "멈춰라", "정지", "스톱", "스탑", "stop")),
    (CANCEL, ("취소", "취소해", "취소해줘", "취소할게", "cancel")),
    (TEACH, ("직접교시", "교시모드", "직접티칭", "티칭모드", "핸드가이드", "손으로움직", "directteach")),
    (HOME, ("홈으로", "홈위치", "홈자세", "홈으로가", "홈으로돌아", "원위치", "처음자리", "제자리로", "home")),
)
_MAX_LEN = {STOP: 8, CANCEL: 8, TEACH: 12, HOME: 10}
_WAKE_WORDS = ("헤이로키", "헬로로키", "hellorokey", "heyrokey")


def _normalize(text):
    t = re.sub(r"[\s\.,!?~·]", "", text.lower())
    for w in _WAKE_WORDS:
        t = t.replace(w, "")
    return t


def detect_command(text):
    """'stop' / 'cancel' / 'home' / 'teach' / None.

    문장 전체가 짧은 명령일 때만 잡는다. ("멈추지 말고 포장해 줘", "홈 위치 옆에 있는 오레오 넣어 줘"
    같은 주문 문장을 잘못 잡지 않게)
    """
    t = _normalize(text)
    if not t:
        return None
    for cmd, words in _WORDS:
        if len(t) <= _MAX_LEN[cmd] and any(w in t for w in words):
            return cmd
    return None


def on_command(node, cmd):
    """명령을 받았을 때 음성 노드가 따로 할 일 (지금은 없음: 실제 동작은 manual_control 노드)."""
    return None

"""STT 문장 하나를 해석한다: 정지 · 취소 명령 → (아니면) LLM 주문 분석.

노드 · CLI · 평가 스크립트가 모두 이 함수를 쓴다. (같은 결과가 나오게)
"""
from voice_processing.voice_commands import detect_command


def interpret(text, parser, order_id=None):
    cmd = detect_command(text)
    if cmd:
        return {
            "order_id": order_id, "raw_text": text, "order_status": cmd, "mode": "simple",
            "items": [], "conditions": [], "question": "", "box_id": None,
        }
    return parser.parse(text, order_id)

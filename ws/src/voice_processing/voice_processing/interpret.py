"""STT 문장 하나를 해석한다: 정지 · 취소 명령 → (아니면) LLM 주문 분석.

노드 · CLI · 평가 스크립트가 모두 이 함수를 쓴다. (같은 결과가 나오게)
"""
from voice_processing.voice_commands import detect_command


def interpret(text, parser, run_id):
    cmd = detect_command(text)
    if cmd:
        return {
            "run_id": run_id, "raw_text": text, "status": cmd, "mode": "simple",
            "items": [], "conditions": [], "question": "",
        }
    return parser.parse(text, run_id)

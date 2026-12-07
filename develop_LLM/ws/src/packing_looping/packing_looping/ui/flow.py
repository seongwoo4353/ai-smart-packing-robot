"""구조 탭 흐름도: 지휘 단계(contracts.Stage) + 다시 찾기 사다리. 화면은 이 정의로 SVG 를 그리고
`/looping/event` 의 stage 사건으로 지금 단계에 불을 켠다 (새 토픽 없음).

좌표는 1000 × 520 판 기준 (화면이 비율대로 늘림). 단계 이름은 Stage 값과 같아야 한다 (test_ui_flow 가 확인).
"""
from __future__ import annotations

_N = [
    # id, 사람 말, x, y, 묶음 (main · except · end)
    ("READY", "대기", 70, 80, "main"),
    ("PERCEIVE", "인식", 215, 80, "main"),
    ("PLAN", "계획", 360, 80, "main"),
    ("WAIT_CONFIRM", "주문 확인", 505, 80, "main"),
    ("CHECK_NEXT", "위치 확인", 650, 80, "main"),
    ("EXECUTE", "집어 놓기", 795, 80, "main"),
    ("VERIFY", "적재 확인", 940, 80, "main"),
    ("BOX_CHECK", "상자 확인", 940, 190, "main"),
    ("DONE", "완료", 940, 330, "end"),
    ("PAUSED", "일시 정지", 505, 300, "except"),
    ("REOBSERVE", "재관측", 650, 300, "except"),
    ("REPLAN", "재계획", 360, 300, "except"),
    ("SAFETY_STOP", "안전 정지", 795, 300, "except"),
    ("CANCELLED", "취소", 215, 440, "end"),
    ("FAILED", "실패", 360, 440, "end"),
]

_E = [
    ("READY", "PERCEIVE", "주문"), ("PERCEIVE", "PLAN", "장면"), ("PLAN", "WAIT_CONFIRM", "미리 보기"),
    ("WAIT_CONFIRM", "CHECK_NEXT", "확인"), ("CHECK_NEXT", "EXECUTE", "위치 확인됨"),
    ("EXECUTE", "VERIFY", "놓음"), ("VERIFY", "BOX_CHECK", "놓임 확인"), ("BOX_CHECK", "CHECK_NEXT", "그대로"),
    ("BOX_CHECK", "REPLAN", "조금 밀림"), ("BOX_CHECK", "PAUSED", "크게 다름 · 안 보임 · 상자 문제"),
    ("WAIT_CONFIRM", "BOX_CHECK", "빈 상자 확인"), ("BOX_CHECK", "REOBSERVE", "상자 이동 따라감"),
    ("REPLAN", "BOX_CHECK", "따라간 뒤 다시 확인"), ("EXECUTE", "BOX_CHECK", "감시: 상자 쪽 바뀜"),
    ("VERIFY", "CHECK_NEXT", "다음 물건"), ("VERIFY", "DONE", "남은 것 없음"),
    ("EXECUTE", "CHECK_NEXT", "다시 찾기"), ("CHECK_NEXT", "PAUSED", "확인 불가"),
    ("EXECUTE", "PAUSED", "감시 판정"), ("PAUSED", "REOBSERVE", "재관측"), ("REOBSERVE", "CHECK_NEXT", "계획 유효"),
    ("REOBSERVE", "REPLAN", "다시 계획"), ("REPLAN", "CHECK_NEXT", "새 계획"),
    ("EXECUTE", "SAFETY_STOP", "안전 입력"), ("SAFETY_STOP", "REOBSERVE", "해제 + 재개"),
    ("PAUSED", "CANCELLED", "취소"), ("REPLAN", "FAILED", "계획 실패"), ("CHECK_NEXT", "DONE", "부분 완료"),
]

# CHECK_NEXT 안 다시 찾기 사다리 (workers.PickCheckWorker). 화면은 CHECK_NOTE 사건 문장으로 칸을 고른다.
LADDER = [
    {"id": "above", "label": "바로 위", "match": "바로 위"},
    {"id": "home", "label": "작업대 전체", "match": "작업대 전체"},
    {"id": "edge", "label": "가장자리", "match": "가장자리"},
    {"id": "alt", "label": "다른 시점", "match": "다른 시점"},
]

FLOW = {
    "size": [1000, 520],
    "nodes": [{"id": i, "label": l, "x": x, "y": y, "group": g} for i, l, x, y, g in _N],
    "edges": [{"from": a, "to": b, "label": l} for a, b, l in _E],
    "ladder": LADDER,
    "ladder_at": "CHECK_NEXT",
}

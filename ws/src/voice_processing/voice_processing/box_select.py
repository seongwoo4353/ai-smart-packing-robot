"""상자 지정: 음성("상자 1호에 적재해 줘") 또는 UI(/ui/box_select) → box_id.

box_id 는 우체국 박스 호수 문자열 "1" | "2" | "2-1" (docs/인터페이스.md "상자 정보", 확정 2026-11-27 통합)
size 는 UI 값 small | medium | large (주문 JSON box)

우선순위: 음성으로 말한 상자 > UI 에서 고른 상자 > 없음(None → 계획이 /alert 로 "상자를 고르세요")
"""
import re

# box_id → (size, 표시 이름). 내부 실측 mm 는 DB(Box 컬렉션)가 가진다
BOXES = {
    "1": ("small", "소(1호)"),
    "2": ("medium", "중(2호)"),
    "2-1": ("large", "대(2-1호)"),
}
SIZE_TO_ID = {size: box_id for box_id, (size, _) in BOXES.items()}

# 순서 중요: "2-1호" 를 "2호" · "1호" 보다 먼저 찾는다
_PATTERNS = [
    ("2-1", r"(2|이)\s*(-|–|~|의|다시)\s*(1|일)\s*호"),
    ("1", r"(?<![\d-])(1\s*|일)호"),
    ("2", r"(?<![\d-])(2\s*|이)호(?!\s*[-–])"),
    ("1", r"(소|작은)\s*(상자|박스)"),
    ("2", r"(중|중간)\s*(상자|박스)"),
    ("2-1", r"(대|큰)\s*(상자|박스)"),
]


def detect_box(text):
    """문장에서 상자 지정을 찾는다. 없으면 None."""
    t = text or ""
    for box_id, pat in _PATTERNS:
        if re.search(pat, t):
            return box_id
    return None


def box_from_ui(value):
    """/ui/box_select 값(small/medium/large 또는 "1"/"2"/"2-1") → box_id. 모르는 값이면 None."""
    v = (value or "").strip().lower()
    if v in BOXES:
        return v
    return SIZE_TO_ID.get(v)


def resolve_box(spoken_box_id, ui_value):
    """(box_id, size, source). source = "voice" | "ui" | None."""
    if spoken_box_id in BOXES:
        return spoken_box_id, BOXES[spoken_box_id][0], "voice"
    ui_id = box_from_ui(ui_value)
    if ui_id:
        return ui_id, BOXES[ui_id][0], "ui"
    return None, None, None

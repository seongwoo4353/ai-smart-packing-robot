"""물건이 인식되지 않을 때 알리고 다시 인식 (2026-11-30). ROS 없이 동작.

흐름: 인식 실패 · 주문한 물건이 안 보임 → "물건이 인식이 안 되었습니다. …" → perception.retry_wait_s 뒤 다시 인식
      → perception.retry_max 번 해도 안 되면 원래 알림(PERCEPTION_FAILED · ORDER_MISMATCH)으로 끝낸다.
다시 인식하는 것은 물건을 못 본 경우만. 로봇 서비스 · 안전 검사 · 설정 문제는 다시 해도 같으므로 바로 끝낸다.
"""
from __future__ import annotations

import re

from .load_verify import spoken_name

# 인지(perception_node)가 물건을 못 봤을 때의 문장. 그 밖(두산 서비스 없음, 안전 검사, ultralytics 없음 …)은 다시 인식하지 않음
NOT_SEEN = ("장면 없음", "개 인식", "카메라 영상 없음", "선반 위 물건 없음", "인식 중")
CLASS_ALIAS = {"peppero_almond": "pepero_almond", "oreo": "OREO_original", "mychew": "jelly_red",
               "mychew_grape": "jelly_red", "monshell": "pie"}       # YOLO 클래스 → DB product_name (말할 이름용)


def retryable(code: str, message: str) -> bool:
    if code == "ORDER_MISMATCH":
        return True
    return code == "PERCEPTION_FAILED" and any(t in (message or "") for t in NOT_SEEN)


def edge_items(message: str) -> list[tuple[str, str]]:
    """'… OREO_original 0.94(가장자리: 오른쪽), …' → [("오레오", "오른쪽")]."""
    out = []
    for cls, sides in re.findall(r"([A-Za-z_][\w]*) \d\.\d+\(가장자리: ([^)]+)\)", message or ""):
        out.append((spoken_name(CLASS_ALIAS.get(cls, cls)), sides))
    return out


def retry_text(message: str, wait_s: float) -> str:
    """말하고 화면에 띄울 문장. 첫 문장은 늘 같다."""
    why = "".join(f"{n} 일부가 카메라 화면 {s} 밖에 있습니다. " for n, s in edge_items(message))
    if not why and "카메라 영상 없음" in (message or ""):
        why = "카메라 영상이 들어오지 않습니다. "
    return f"물건이 인식이 안 되었습니다. {why}{wait_s:.0f}초 뒤 다시 인식합니다."

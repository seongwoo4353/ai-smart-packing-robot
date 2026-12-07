"""물건 하나를 넣을 때마다 CV 로 '정말 담겼는지' 판단 (2026-11-30). ROS 없이 동작.

흐름 (packing_planner_node._send_items, pack.per_item 일 때)
  /pack 성공(제어) → /perception/objects 다시 → judge()  (+ pack.verify_box_view 면 /perception/check 로 상자 안 → combine())
    LOADED      → "(물품명)이 잘 적재 되었습니다" → 다음 물건
    NOT_LOADED  → "적재를 다시 진행합니다" → 인식 → 적재 알고리즘 → /pack 을 처음부터 다시 (이미 담긴 물건은 고정 장애물)
    UNKNOWN     → 다시 인식, 그래도 모르면 멈추고 사람에게 알림
    CONFLICT    → 작업대와 상자 안이 서로 안 맞음 (떨어뜨림 등) → 멈추고 사람에게 알림
왜: 제어는 쥐기 폭을 못 읽어(0.0) 빈손이어도 success 를 보낸다. 11-30 12:45 시연에서 오레오가 작업대에 남았는데 성공으로 봄.

작업대로 판단 (카메라 관찰 자세는 작업대만 본다)
  - 상자 놓는 자리 안에 같은 상품이 늘었으면 LOADED
  - 작업대의 같은 상품 개수가 집기 전보다 줄었으면 LOADED, 그대로면 NOT_LOADED (옮겨져 있어도)
  - 줄었지만 크기가 안 맞아 제외된 인식이 늘었으면 UNKNOWN (넘어진 물건일 수 있음)
한계: 상자 안을 안 보면 작업대 밖으로 떨어진 물건, 처음에 포개져 하나로 보인 같은 상품은 구분하지 못한다.
"""
from __future__ import annotations

import re
from dataclasses import dataclass, replace
from typing import Sequence

from .order_json import NAME_ALIAS_DEFAULT

LOADED, NOT_LOADED, UNKNOWN, CONFLICT = "loaded", "not_loaded", "unknown", "conflict"
RELOAD_SPEECH = "적재를 다시 진행합니다."
FAKE_PERCEPTION_NODES = ("fake_perception", "mock_perception")   # 물건을 집어도 장면이 안 바뀜 → 판단할 수 없음


@dataclass
class View:
    """한 번 본 장면. outside: 상자 밖 물건, inside: 상자 놓는 자리 안 물건, rejected: 인지가 크기로 제외한 개수."""
    outside: list
    inside: list
    rejected: int = 0


def count(objects: Sequence, product_id: str, min_confidence: float = 0.0) -> int:
    return sum(1 for o in objects if o.product_id == product_id and o.confidence >= min_confidence)


def judge(before: View, after: View, product_id: str, min_confidence: float = 0.0) -> tuple[str, str]:
    """집기 전 장면 · 놓은 뒤 장면 → (LOADED | NOT_LOADED | UNKNOWN, 이유)."""
    b, a = count(before.outside, product_id, min_confidence), count(after.outside, product_id, min_confidence)
    bi, ai = count(before.inside, product_id, min_confidence), count(after.inside, product_id, min_confidence)
    if ai > bi:
        return LOADED, f"상자 안 {bi} → {ai}개"
    if a and a >= b:
        return NOT_LOADED, f"작업대에 {a}개 남음 (집기 전 {b}개)"
    if after.rejected > before.rejected:
        return UNKNOWN, f"작업대 {b} → {a}개, 크기가 안 맞아 제외된 물건 {before.rejected} → {after.rejected}개"
    return LOADED, f"작업대 {b} → {a}개"


def combine(table: tuple[str, str], box_passed: bool | None, box_text: str = "") -> tuple[str, str]:
    """작업대 판단 + 상자 보기(/perception/check placed). box_passed None = 상자를 못 봄 → 작업대 판단 그대로."""
    verdict, why = table
    if box_passed is None or verdict == UNKNOWN:
        return verdict, why
    why = f"{why}, 상자 안: {box_text}"
    if verdict == LOADED and not box_passed:
        return CONFLICT, f"작업대에서 없어졌지만 상자 안에 안 보임 ({why})"
    if verdict == NOT_LOADED and box_passed:
        return CONFLICT, f"작업대에 남아 있는데 상자 안에도 보임 ({why})"
    return verdict, why


# ---------------------------------------------------------------- 인지 응답 문장 (perception_node · fake_perception)
def rejected_count(message: str) -> int:
    """'2개 인식, 제외 1개' → 1."""
    m = re.search(r"\d+개 인식, 제외 (\d+)개", message or "")
    return int(m.group(1)) if m else 0


def lying_products(message: str) -> list[str]:
    """'0개 인식, 제외 1개 (누움: P004)' → ['P004'] (인지가 누워 있어 제외한 물건, 2026-12-03)."""
    m = re.search(r"누움: ([^)\s]+)\)", message or "")
    return [p for p in m.group(1).split(",") if p] if m else []


def resolve_lying(verdict: str, why: str, product_id: str, message: str) -> tuple[str, str]:
    """확인이 애매(UNKNOWN)할 때 '누움' 으로 제외된 물건을 보고 판단. 놓은 물건이 누워 있으면 안 담김,
    제외된 물건이 모두 다른 물건(누움)이면 놓은 물건은 작업대에서 없어졌으니 담김."""
    if verdict != UNKNOWN:
        return verdict, why
    lying = lying_products(message)
    if not lying:
        return verdict, why
    if product_id in lying:
        return NOT_LOADED, f"{why}, 놓은 물건이 작업대에 누워 있음"
    if len(lying) >= rejected_count(message):
        return LOADED, f"{why}, 제외된 물건은 다른 물건(누움 {lying})"
    return verdict, why


def empty_table(message: str) -> bool:
    """인식 실패 응답이 '작업대에 아무것도 없음' 인지. 카메라 없음 · 가장자리에 걸림 · 모두 제외됨은 아니다.

    인지는 물건이 하나도 없으면 '다 보인 장면' 을 못 찾아 실패로 돌려준다 (마지막 장면: 인식 0개, 다 보인 장면 0/40장).
    [제안] 인지가 빈 작업대를 성공 + 빈 목록으로 주면 이 함수는 필요 없다.
    """
    t = message or ""
    if rejected_count(t):
        return False
    if "마지막 장면: 인식 0개" in t:
        return bool(re.search(r"다 보인 장면 0/", t))
    return t.startswith("0개 인식") or "선반 위 물건 없음" in t


def depth_clear(message: str) -> bool | None:
    """인지가 깊이로 본 결과: 비어 있음 True, 물체 있음 False, 모름 None (이전 인지 · 작업면 안 보임)."""
    t = message or ""
    if "깊이: 작업대 비어 있음" in t:
        return True
    return False if "깊이: 물체 있음" in t else None


# ---------------------------------------------------------------- 번호 겹침 막기
def unique_ids(objects: Sequence, used: set, view_no: int) -> list:
    """인지는 볼 때마다 번호를 CAM-001 부터 다시 매긴다 → 상자에 담긴 물건과 같은 번호면 뒤에 -V{n} 을 붙인다."""
    return [replace(o, instance_id=f"{o.instance_id}-V{view_no}") if o.instance_id in used else o for o in objects]


# ---------------------------------------------------------------- 말할 문장
def spoken_name(product_name: str) -> str:
    """DB product_name(영문) → 음성 주문 이름(한국어). 없으면 그대로."""
    return next((k for k, v in NAME_ALIAS_DEFAULT.items() if v == product_name), product_name) or "물건"


def i_ga(word: str) -> str:
    """주격 조사: 받침 있으면 '이', 없으면 '가' (몽쉘이 · 오레오가)."""
    ch = word[-1] if word else ""
    return word + ("이" if "가" <= ch <= "힣" and (ord(ch) - 0xAC00) % 28 else "가")


def loaded_speech(product_name: str) -> str:
    return f"{i_ga(spoken_name(product_name))} 잘 적재 되었습니다."

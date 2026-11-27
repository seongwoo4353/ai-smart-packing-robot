"""DB(MongoDB Order 컬렉션)로 보낼 주문 기록. ERD: docs/데이터 흐름.webp

- order_status 가 "ok" 인 주문만 DB 로 보낸다. 되묻기 · 주문 아님 · 정지 · 취소 · 수량 부족은 대화 중간 상태라 저장하지 않는다.
- order_id 는 음성 노드가 만든다 (new_order_id). ok 로 확정된 주문에만 붙인다.
- items 는 {name, count} 를 쓴다 (확정: ERD 의 product_id · quantity 대신).
"""
import datetime
import secrets

SAVE_STATUSES = ("ok",)

# ERD Order 필드 + 추가 확정 필드(mode, raw_text, box, box_id, box_source, conditions)
# box = small/medium/large, box_id = "1"/"2"/"2-1" (DB Box.box_id FK), box_source = "voice"(말로 지정) / "ui" / None
# (box_id · box_source · conditions 추가: 2026-11-27 통합)
_FIELDS = ("order_id", "order_status", "items", "mode", "raw_text", "conditions", "box", "box_id", "box_source")


def new_order_id(now=None):
    """주문 ID: YYYY-MM-DD_HHMMSS_xxxxxx (xxxxxx = 16진수 6자리 난수).

    노드를 다시 켜도 겹치지 않게 시각 + 난수로 만든다. 사람이 읽어도 언제 주문인지 알 수 있다.
    """
    now = now or datetime.datetime.now()
    return f"{now:%Y-%m-%d_%H%M%S}_{secrets.token_hex(3)}"


def should_save(order):
    return order.get("order_status") in SAVE_STATUSES


def to_db_record(order):
    return {k: order.get(k) for k in _FIELDS}

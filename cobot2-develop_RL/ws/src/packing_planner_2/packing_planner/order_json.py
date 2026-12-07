"""음성·LLM 주문 JSON -> 계획 입력 {product_id: 수량}.

[현재 기준] 음성 파트 voice_order_node (cobot2 PR #7, 2026-11-26) 가 /order 로 보내는 형식:
    {"order_id": "2026-11-26_175100_a1b2c3", "raw_text": "빼빼로 두 개 포장해 줘", "order_status": "ok",
     "mode": "simple" | "group", "items": [{"name": "빼빼로", "count": 2}], "conditions": [], "question": "",
     "box": "small" | "medium" | "large" | null}
  - /order 는 order_status == "ok" 일 때만 온다 (되묻기·주문 아님·수량 부족은 음성 노드가 처리)
  - items == [] 는 "선반 위 물건 전부"
  - name 은 음성 노드 물건 목록(item_names) 이름 그대로 (물건 4종: 빼빼로·오레오·몽쉘·마이쮸. STT 오인식은 NAME_ALIAS_DEFAULT 로 보정)
  - box 는 UI(/ui/box_select) 에서 고른 값을 음성 노드가 실어 보냄
  - 정지·취소는 /order 가 아니라 /voice/command ("stop" / "cancel") 로 온다 → parse_voice_command

아래는 이전 형식 (호환용으로 계속 받음).

받는 형식 (음성 파트 출력, 2026-11-26 예시):
    {"run_id": "2026-11-26_001", "raw_text": "포장해줘", "status": "ok", "mode": "simple",
     "items": [], "conditions": [], "question": ""}

- status 가 ok 가 아니면 계획하지 않는다 (question 이 있으면 그대로 돌려줌)
- items 가 비어 있으면 '작업대에 인식된 물건 전부'를 적재 대상으로 본다 (최대 5개)
- items 원소 형식은 [제안]: {"product_id": "...", "quantity": 1} 또는 문자열 "product_id"
- conditions 는 아직 계획에 반영하지 않고 경고로만 남긴다 [미정]
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass

from .grasp import SceneObj
from .ontology import PlanningError


def parse_voice_order(data: dict | str, objects: list[SceneObj], icepack_item_id: str = "icepack",
                      min_confidence: float = 0.6) -> tuple[str, dict[str, int], list[str]]:
    """(run_id, {product_id: 수량}, 경고) 반환. 적재 방식은 pack_mode_of(data)."""
    if isinstance(data, str):
        try:
            data = json.loads(data)
        except json.JSONDecodeError as e:
            raise PlanningError("BAD_ORDER_JSON", f"주문 JSON 해석 실패: {e}") from e
    run_id = str(data.get("run_id", ""))
    status = data.get("status", "ok")
    if status != "ok":
        raise PlanningError("ORDER_NOT_READY", data.get("question") or f"주문 상태: {status}")

    warnings: list[str] = []
    order: dict[str, int] = {}
    items = data.get("items") or []
    if not items:
        for o in objects:
            if o.product_id != icepack_item_id and o.confidence >= min_confidence:
                order[o.product_id] = order.get(o.product_id, 0) + 1
        warnings.append(f"주문 물건 지정 없음('{data.get('raw_text', '')}') → 인식된 물건 {sum(order.values())}개 전부 적재")
    else:
        for it in items:
            if isinstance(it, str):
                iid, qty = it, 1
            else:
                iid = it.get("product_id") or it.get("item") or it.get("name")
                qty = int(it.get("quantity", it.get("count", 1)))
            if not iid:
                raise PlanningError("BAD_ORDER_JSON", f"물건 ID가 없는 항목: {it}")
            order[iid] = order.get(iid, 0) + qty
    if data.get("conditions"):
        warnings.append(f"조건 미반영(계획 규칙 미정): {data['conditions']}")
    return run_id, order, warnings


def pack_mode_of(data: dict | str) -> str:
    """음성 JSON mode -> 계획 적재 방식. simple = 그냥 적재, same_kind/group = 같은 물체끼리 [제안: 값 이름 협의]."""
    if isinstance(data, str):
        data = json.loads(data)
    return str(data.get("mode", "simple") or "simple")


# --------------------------------------------------------------------------- 2026-11-26 16:44 형식
# {"order_id": null, "order_status": "ok", "items": [{"name": "빼빼로", "count": 2}],
#  "mode": "simple", "raw_text": "빼빼로 두 개 포장해 줘", "box": "large"}

BOX_ALIAS_DEFAULT = {   # 주문 JSON box · box_id · UI 값 → MongoDB Box.box_id (DB 기준 B001 · B002 · B003, 2026-11-27)
    # 노드는 MongoDB Box(post_no · size)로 이 표를 다시 만든다 (mongo_source.box_alias_from_docs). 이건 접속 안 될 때 기본값
    "small": "B001", "medium": "B002", "large": "B003",
    "소": "B001", "중": "B002", "대": "B003",
    "1": "B001", "2": "B002", "2-1": "B003",
    "1호": "B001", "2호": "B002", "2-1호": "B003",
    "B001": "B001", "B002": "B002", "B003": "B003",
}


# ---------------------------------------------------------------- 음성 명령 (/voice/command)
VOICE_STOP, VOICE_CANCEL = "stop", "cancel"
# 음성 노드 물건 이름 → DB 상품 이름이 다를 때 쓰는 별칭 [확인 필요: DB product_name 확정 후 정리]
# 물건 4종(18:25 결정): 빼빼로 · 오레오 · 몽쉘 · 마이쮸. STT 오인식·제품 정식 이름을 DB 이름으로 맞춘다
# 주문 물건 이름(음성 · 한국어) → MongoDB Product.product_name (DB 기준, 2026-11-27)
NAME_ALIAS_DEFAULT = {
    "빼빼로": "pepero_almond", "빼빼로 아몬드": "pepero_almond", "아몬드 빼빼로": "pepero_almond",   # DB 2026-11-27 갱신
    "오레오": "OREO_original", "오레오 오리지널": "OREO_original",
    "마이쮸": "jelly_red", "마이쮸 포도": "jelly_red", "포도 마이쮸": "jelly_red", "마이츄": "jelly_red", "젤리": "jelly_red",
    "몽쉘": "pie", "몽셀": "pie", "몽쉘통통": "pie", "파이": "pie",   # 2026-11-29 DB 에서 삭제됨 → 주문하면 '상품 없음'
    "다이제": "Diget", "초코송이": "chocoss", "초코비": "chocob", "초코픽": "chocopick",   # 실제 DB 이름 = YOLO v9 클래스 (2026-12-01)
}


def parse_voice_command(payload: str) -> str:
    """/voice/command 문자열 → "stop" | "cancel" | "" (모르는 값)."""
    t = (payload or "").strip().lower()
    if t.startswith("{"):
        try:
            t = str(json.loads(t).get("cmd", "")).strip().lower()
        except json.JSONDecodeError:
            return ""
    return t if t in (VOICE_STOP, VOICE_CANCEL) else ""


# ---------------------------------------------------------------- UI 상자 선택 (/ui/box_select, latched)
# UI(ws/src/ui web_ui.py)는 "small" / "medium" / "large" 를 보낸다. 예전 UI 번호(0~2) 방식은 box_id "1"·"2" 와 겹쳐 뺐다.
UI_BOX_CLEAR = {"", "auto", "자동", "none", "null", "-1"}


def parse_ui_box_select(payload: str, alias: dict | None = None) -> tuple[str, str]:
    """UI 상자 선택 메시지 → (box_id, 경고). box_id "" 는 선택 해제(자동 선택).

    받는 형식 (메시지 타입 미정이라 std_msgs/String 하나로 모두 받음):
      "small" | "medium" | "large", "소" | "중" | "대", "1호" | "2호" | "2-1호"
      box_id "1" | "2" | "2-1"
      {"box": ...} 또는 {"box_id": ...} JSON
      "" | "auto"               선택 해제
    """
    alias = alias or BOX_ALIAS_DEFAULT
    raw = (payload or "").strip()
    if raw.startswith("{"):
        try:
            d = json.loads(raw)
        except json.JSONDecodeError:
            return "", f"UI 상자 선택 JSON 해석 실패: {raw!r}"
        raw = str(d.get("box", d.get("box_id", ""))).strip()
    key = raw.lower()
    if key in UI_BOX_CLEAR:
        return "", ""
    for k in (raw, key):                      # box_id "B002" 처럼 대문자가 있는 값도 그대로 받는다
        if k in alias:
            return alias[k], ""
        if k in set(alias.values()):
            return k, ""
    return "", f"UI 상자 선택 값을 알 수 없음: {raw!r} → 자동 선택"


@dataclass
class ParsedOrder:
    order_id: str
    names: dict[str, int]          # 상품 이름(또는 product_id) → 수량. 비어 있으면 인식된 물건 전부
    mode: str
    box_hint: str                  # 고른 상자: 주문 JSON box_id 가 있으면 그것, 없으면 box (없으면 "")
    raw_text: str
    warnings: list[str]
    conditions: tuple = ()
    status: str = "ok"
    box: str | None = None         # 주문 JSON box  small | medium | large
    box_id: str | None = None      # 주문 JSON box_id "1" | "2" | "2-1" (음성 노드: 말로 지정 > UI 선택, 2026-11-27 통합)
    box_source: str | None = None  # voice | ui


def parse_order(data: dict | str) -> ParsedOrder:
    """두 형식 모두 받는다: 16:12 형식(run_id·status·items[product_id/quantity]) / 16:44 형식(order_id·order_status·items[name/count]·box)."""
    if isinstance(data, str):
        try:
            data = json.loads(data)
        except json.JSONDecodeError as e:
            raise PlanningError("BAD_ORDER_JSON", f"주문 JSON 해석 실패: {e}") from e
    if not isinstance(data, dict):
        raise PlanningError("BAD_ORDER_JSON", f"주문 JSON 이 객체가 아님: {type(data).__name__}")
    status = data.get("order_status", data.get("status", "ok"))
    if status in (VOICE_STOP, VOICE_CANCEL):
        raise PlanningError("ORDER_NOT_READY", f"{status} 는 /voice/command 로 처리 (주문 아님)")
    if status != "ok":
        raise PlanningError("ORDER_NOT_READY", data.get("question") or f"주문 상태: {status}")
    order_id = data.get("order_id") or data.get("run_id")
    warnings: list[str] = []
    if not order_id:
        order_id = time.strftime("ORD-%Y%m%d-%H%M%S")
        warnings.append(f"order_id 가 비어 있어 {order_id} 로 생성")
    names: dict[str, int] = {}
    for it in data.get("items") or []:
        if isinstance(it, str):
            key, qty = it, 1
        else:
            key = it.get("name") or it.get("product_id") or it.get("item_id") or it.get("item")
            qty = int(it.get("count", it.get("quantity", 1)))
        if not key:
            raise PlanningError("BAD_ORDER_JSON", f"물건 이름이 없는 항목: {it}")
        if qty < 1:
            raise PlanningError("BAD_ORDER_JSON", f"수량이 1보다 작음: {it}")
        key = NAME_ALIAS_DEFAULT.get(str(key).strip(), str(key).strip())
        names[str(key)] = names.get(str(key), 0) + qty
    if data.get("conditions"):
        warnings.append(f"조건 미반영(계획 규칙 미정): {data['conditions']}")
    box_hint = str(data.get("box_id") or data.get("box") or "")
    return ParsedOrder(str(order_id), names, str(data.get("mode") or "simple"), box_hint,
                       str(data.get("raw_text", "")), warnings, tuple(data.get("conditions") or ()), str(status),
                       data.get("box"), data.get("box_id"), data.get("box_source"))


def resolve_order(parsed: ParsedOrder, objects: list[SceneObj], product_names: dict[str, str],
                  icepack_product_id: str = "icepack", min_confidence: float = 0.6,
                  links: dict[str, str] | None = None) -> tuple[dict[str, int], list[str]]:
    """상품 이름 → product_id. product_names = {product_id: product_name} (작업대에서 인식된 상품들).

    맞추는 순서: product_id 일치 → product_name 일치 → 이름이 product_name 에 포함("마이쮸" ⊂ "마이쮸 포도").
    후보가 여러 개면 ORDER_AMBIGUOUS, 없으면 UNKNOWN_PRODUCT.
    """
    warnings: list[str] = []
    if not parsed.names:
        order: dict[str, int] = {}
        for o in objects:
            if o.product_id != icepack_product_id and o.confidence >= min_confidence:
                order[o.product_id] = order.get(o.product_id, 0) + 1
        warnings.append(f"주문 물건 지정 없음('{parsed.raw_text}') → 인식된 물건 {sum(order.values())}개 전부 적재")
        return order, warnings
    order = {}
    for name, qty in parsed.names.items():
        if name in product_names:
            pid = name
            if links is not None:
                links[name] = pid
        else:
            # 별칭으로 바꾼 이름(jelly_red)과 원래 한국어 이름(마이쮸)을 둘 다 써 본다
            #   (MongoDB 는 영문 product_name, /ontology/dict 는 name 에 한국어를 줄 수 있음)
            alts = [name] + [k for k, v in NAME_ALIAS_DEFAULT.items() if v == name]
            exact = [p for p, n in product_names.items() if n in alts]
            part = [p for p, n in product_names.items() if any(a in n or n in a for a in alts)]
            cands = exact or part
            if not cands:
                # DB product_name 철자가 조금 달라도 (pepero_almond ↔ peppero_almond, 대소문자 · 밑줄) 같은 상품으로 본다
                import difflib
                norm = lambda t: "".join(ch for ch in t.lower() if ch.isalnum())
                by_norm = {norm(n): p for p, n in product_names.items()}
                close = difflib.get_close_matches(norm(name), list(by_norm), n=1, cutoff=0.85)
                if close:
                    cands = [by_norm[close[0]]]
                    warnings.append(f"'{name}' ≈ DB '{product_names[cands[0]]}' 로 봄 (철자 다름)")
            if not cands:
                raise PlanningError("UNKNOWN_PRODUCT", f"'{name}' 에 해당하는 상품이 작업대에 없음")
            if len(cands) > 1:
                raise PlanningError("ORDER_AMBIGUOUS",
                                    f"'{name}' 후보가 여러 개: {', '.join(product_names[c] for c in cands)}")
            pid = cands[0]
            if links is not None:
                links[name] = pid
            if pid != name:
                warnings.append(f"'{name}' → {pid}({product_names[pid]})")
        order[pid] = order.get(pid, 0) + qty
    return order, warnings


def order_document(parsed: ParsedOrder, links: dict[str, str] | None = None):
    """MongoDB Order 문서 (실제 스키마). items[].product_id 는 resolve_order 가 찾은 값으로 채운다 (FK).
    음성 노드가 /db/order 로 먼저 저장한 문서에 product_id 를 채워 넣는 용도 [제안]."""
    from .db_schema import Order, OrderItem
    links = links or {}
    return Order(parsed.order_id, parsed.status, parsed.mode,
                 tuple(OrderItem(n, c, links.get(n, "")) for n, c in parsed.names.items()),
                 tuple(parsed.conditions), parsed.raw_text, parsed.box, parsed.box_id, parsed.box_source)

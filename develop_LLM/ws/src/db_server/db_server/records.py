"""주문 · 적재 결과 저장, 상자 조회 (ROS 없이 동작하는 부분). 형식은 integration_mock/mock_db.py 와 같다.

- /db/order      (Topic, 음성 → DB)  Order 문서 JSON → order_id 로 upsert
- /db/save_run   (Service, 계획 → DB) PackingResult upsert + Order 갱신 (items[].product_id 채운 값)
- /db/box        (Service, 계획 → DB) Box 목록 (size "" 이면 전체)
                  BoxSpec 에 corners 칸이 없어서, 꼭짓점은 응답 message 뒤에 "corners_json=" + JSON 으로 붙인다
                  → 받는 쪽: json.loads(res.message.split(CORNERS_TAG, 1)[1])  = {box_id: [{x, y, z} × 4]}

Order 는 두 번 들어온다: ① 음성 /db/order ② 계획 /db/save_run. 순서가 바뀌거나 ①이 빠져도 기록이 남게
order_id 로 upsert 하고, 값이 None 인 칸은 덮어쓰지 않는다 (먼저 들어온 값 유지).
"""
import json
from datetime import datetime

# 우체국 박스 외경 (mm, 길이 · 너비 · 높이). DB 에는 안쪽 크기만 있어 결정사항 값을 둔다
OUTER_MM = {"1": (220, 190, 90), "2": (270, 180, 150), "2-1": (350, 250, 100)}
LABEL = {"small": "소", "medium": "중", "large": "대"}
CORNERS_TAG = " | corners_json="   # /db/box message 에서 꼭짓점 JSON 이 시작되는 표시


def _set_not_none(doc, skip=()):
    return {k: v for k, v in doc.items() if v is not None and k not in skip and k != "_id"}


def upsert_merge(coll, key, doc):
    """key 로 찾아 None 이 아닌 칸만 $set. 처음이면 created_at 도 넣는다. → "inserted" | "updated"."""
    r = coll.update_one({key: doc[key]}, {"$set": {**_set_not_none(doc), "updated_at": datetime.now()},
                                          "$setOnInsert": {"created_at": datetime.now()}}, upsert=True)
    return "inserted" if r.upserted_id is not None else "updated"


# ---------------------------------------------------------------- /db/order
def save_order(db, data):
    """음성 노드의 Order JSON 문자열 → (success, message)."""
    try:
        doc = json.loads(data)
    except json.JSONDecodeError as e:
        return False, f"JSON 아님: {e}"
    if not isinstance(doc, dict) or not doc.get("order_id"):
        return False, f"order_id 없음: {str(data)[:80]}"
    try:
        how = upsert_merge(db.Order, "order_id", doc)
    except Exception as e:
        return False, f"DB_ERROR: {type(e).__name__}"
    return True, f"Order {how}: {doc['order_id']} items={doc.get('items')}"


# ---------------------------------------------------------------- /db/save_run
def _box_ids(db):
    """Box 를 가리킬 수 있는 값 전부 (box_id B001 · post_no "1" · size small)."""
    ids = set()
    for b in db.Box.find({}, {"_id": 0}):
        ids |= {b.get("box_id"), b.get("post_no"), b.get("size")}
    return ids - {None}


def save_run(db, order_id, packing_result_json, order_json):
    """→ (success, message). PackingResult upsert + Order 갱신."""
    try:
        pr = json.loads(packing_result_json or "{}")
        order = json.loads(order_json) if order_json else None
    except json.JSONDecodeError as e:
        return False, f"JSON 오류: {e}"
    if pr and not pr.get("packing_result_id"):
        return False, "packing_result_json 에 packing_result_id 없음"
    warns = []
    try:
        if pr and pr.get("box_id") not in _box_ids(db):
            warns.append(f"PackingResult.box_id={pr.get('box_id')!r} 가 Box 에 없음")
        if order_id and db.Order.find_one({"order_id": order_id}) is None:
            warns.append("음성 /db/order 기록이 없어 계획 값으로 Order 를 새로 만듦")
        if pr:
            pr.setdefault("order_id", order_id or None)
            upsert_merge(db.PackingResult, "packing_result_id", pr)
        if order:
            order.setdefault("order_id", order_id)
            if order.get("order_id"):
                upsert_merge(db.Order, "order_id", order)
            else:
                warns.append("order_json 에 order_id 없음 → Order 저장 안 함")
    except Exception as e:
        return False, f"DB_ERROR: {type(e).__name__}"
    return True, "저장" + (f" (경고: {'; '.join(warns)})" if warns else "")


# ---------------------------------------------------------------- /db/box
def list_boxes(db, size=""):
    """→ (boxes(dict 목록), message). size: "" 전체 | small · medium · large | box_id B001 | post_no "1" · "2-1"."""
    try:
        boxes = list(db.Box.find({}, {"_id": 0}))
    except Exception as e:
        return [], f"DB_ERROR: {type(e).__name__}"
    if size:
        boxes = [b for b in boxes if size in (b.get("size"), b.get("box_id"), b.get("post_no"))]
    out = []
    for b in sorted(boxes, key=lambda b: (b.get("length", 0) * b.get("width", 0) * b.get("height", 0))):
        if not all(isinstance(b.get(k), (int, float)) for k in ("length", "width", "height")):
            continue
        out.append({"box_id": b.get("box_id", ""), "box_name": b.get("box_name", ""),
                    "length": float(b["length"]), "width": float(b["width"]), "height": float(b["height"]),
                    "size": b.get("size", ""), "label": LABEL.get(b.get("size"), ""),
                    "outer_mm": OUTER_MM.get(str(b.get("post_no")), (0, 0, 0)),
                    "corners": b.get("corners") if isinstance(b.get("corners"), list) else None})
    return out, f"상자 {[b['box_id'] for b in out]}" if out else f"상자 없음 (size={size!r})"


def corners_message(text, boxes):
    """message 문자열 뒤에 꼭짓점 JSON 을 붙인다. {box_id: [{x, y, z} × 4] (로봇 베이스 mm)}. 꼭짓점 없는 상자는 null."""
    corners = {b["box_id"]: b.get("corners") for b in boxes}
    return text + CORNERS_TAG + json.dumps(corners, ensure_ascii=False)

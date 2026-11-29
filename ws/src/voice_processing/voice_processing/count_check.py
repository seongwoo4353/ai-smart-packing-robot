"""주문 수량과 선반 위 실제 수량이 같은지 확인한다 (Phase 1).

- 선반 위 수량(inventory)은 원래 인지 파트가 준다. 아직 인지 노드가 없으므로
  `/perception/inventory` (std_msgs/String, JSON {"빼빼로": 2, "오레오": 1}) 를 받아 쓰고,
  테스트할 때는 UI 에서 직접 넣는다. (토픽 이름 · 형식은 제안)
- 수량이 맞지 않으면 주문을 보내지 않고 사용자에게 다시 묻는다.
"""


def check_counts(items, inventory):
    """부족한 물건 목록을 돌려준다. [{"name", "requested", "available"}, ...]

    - items == [] (선반 위 전부) 이면 비교할 것이 없으므로 [].
    - inventory 가 None (인지 정보 없음) 이면 확인을 건너뛴다 → [].
    """
    if not items or inventory is None:
        return []
    short = []
    for it in items:
        have = int(inventory.get(it["name"], 0))
        # 요청이 더 많을 때만 막는다. 선반에 더 많이 있으면 요청한 만큼만 집으면 된다.
        if it["count"] > have:
            short.append({"name": it["name"], "requested": it["count"], "available": have})
    return short


def mismatch_message(short):
    """TTS · UI 로 읽어 줄 문장."""
    parts = []
    for s in short:
        if s["available"] == 0:
            parts.append(f"{s['name']}은(는) 선반에 없어요")
        else:
            parts.append(f"{s['name']}은(는) {s['requested']}개를 말씀하셨는데 {s['available']}개만 있어요")
    return ", ".join(parts) + ". 수량을 다시 말씀해 주세요."

#!/usr/bin/env python3
"""마이크 없이 문장으로 주문 (음성 인식 뒤의 과정은 같다): say.py "오레오 하나랑 마이쮸 두 개 포장해 줘"

OPENAI_API_KEY 가 있으면 음성 노드와 같은 해석(LLM, 문장이 OpenAI 로 전송됨), 없으면 간단한 규칙으로 해석한다.
"""
import json
import os
import re
import sys
import time

import rclpy
from std_msgs.msg import String

NAMES = ("빼빼로", "오레오", "마이쮸", "다이제", "초코송이", "초코비", "초코픽")
NUM = {"하나": 1, "한": 1, "둘": 2, "두": 2, "셋": 3, "세": 3, "넷": 4, "네": 4}


def rules(text):
    items = []
    for n in NAMES:
        m = re.search(n + r"\s*(\d+|하나|한|둘|두|셋|세|넷|네)?", text)
        if m:
            w = m.group(1)
            items.append({"name": n, "count": int(w) if (w or "").isdigit() else NUM.get(w, 1)})
    return items


def main():
    text = " ".join(sys.argv[1:]).strip()
    if not text:
        sys.exit(__doc__)
    oid = time.strftime("SAY-%Y%m%d-%H%M%S")
    if os.environ.get("OPENAI_API_KEY"):
        from openai import OpenAI
        from voice_processing.config import DEFAULT_ITEM_NAMES, DEFAULT_LLM_MODEL
        from voice_processing.interpret import interpret
        from voice_processing.order_parser import OrderParser
        order = interpret(text, OrderParser(OpenAI(), item_names=DEFAULT_ITEM_NAMES, model=DEFAULT_LLM_MODEL), oid)
        order = order.get("order", order)
        order["order_id"] = order.get("order_id") or oid
    else:
        print("OPENAI_API_KEY 없음 → 간단한 규칙으로 해석")
        order = {"order_id": oid, "order_status": "ok", "mode": "simple", "raw_text": text, "items": rules(text),
                 "conditions": [], "question": ""}
    print(json.dumps(order, ensure_ascii=False))
    if not order.get("items"):
        sys.exit("물건 이름을 알아듣지 못함")
    rclpy.init()
    node = rclpy.create_node("say_order")
    pub = node.create_publisher(String, "/order", 10)
    end = time.monotonic() + 5
    while pub.get_subscription_count() == 0 and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        sys.exit("계획 노드가 없습니다 → 터미널 1 을 먼저 켜세요")
    pub.publish(String(data=json.dumps(order, ensure_ascii=False)))
    rclpy.spin_once(node, timeout_sec=0.5)
    print("주문 보냄")


if __name__ == "__main__":
    main()

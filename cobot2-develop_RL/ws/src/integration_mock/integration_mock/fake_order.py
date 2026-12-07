"""마이크 · LLM 없이 음성 노드와 같은 형식의 주문을 보낸다 (통합 테스트용).

voice_processing 의 order_record 함수를 그대로 써서 형식이 음성 노드와 같다.
  /order     주문 JSON  → 계획
  /db/order  Order 기록 → DB
그리고 /alert 를 wait 초 동안 받아서 보여 준다 (예: "2호 상자를 사용합니다. 작업 위치에 놓아 주세요.").
상자는 계획이 자동으로 고른다 (결정 2026-11-27).

예)
  ros2 run integration_mock fake_order                                 # items [] = 선반 전부
  ros2 run integration_mock fake_order --items 마이쮸:2                 # → 1호
  ros2 run integration_mock fake_order --items 오레오:1                 # 220mm > 1호 211mm → 2호
"""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from voice_processing.order_record import new_order_id, to_db_record


def build_order(items, text="", mode="simple"):
    """음성 노드 converse() 의 ok 분기와 같은 형식."""
    parsed_items = []
    for it in items:
        name, _, cnt = it.partition(":")
        parsed_items.append({"name": name, "count": int(cnt or 1)})
    order = {"raw_text": text or "(fake_order)", "order_status": "ok", "mode": mode, "items": parsed_items,
             "exclude": [], "valuables": [], "conditions": [], "question": ""}
    order["order_id"] = new_order_id()
    return order


def main():
    ap = argparse.ArgumentParser(description="가짜 음성 주문 보내기")
    ap.add_argument("--items", nargs="*", default=[], help="이름:수량 (예: 빼빼로:2). 없으면 선반 위 전부")
    ap.add_argument("--text", default="", help="STT 문장 역할 (raw_text 에 기록)")
    ap.add_argument("--mode", default="simple", choices=["simple", "group"])
    ap.add_argument("--wait", type=float, default=8.0, help="/alert 를 기다릴 초")
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = Node("fake_order")
    order_pub = node.create_publisher(String, "/order", 10)
    db_pub = node.create_publisher(String, "/db/order", 10)
    alerts = []
    node.create_subscription(String, "/alert", lambda m: alerts.append(m.data), 10)

    order = build_order(args.items, args.text, args.mode)
    # 구독자와 연결될 시간을 준다 (Topic 은 연결 전에 보낸 메시지를 버린다)
    deadline = time.monotonic() + 3.0
    while order_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if order_pub.get_subscription_count() == 0:
        node.get_logger().warn("/order 구독자 없음 (계획 노드가 떠 있는지 확인)")
    if db_pub.get_subscription_count() == 0:
        node.get_logger().warn("/db/order 구독자 없음 (mock_db · db_server 가 떠 있는지 확인)")

    payload = json.dumps(order, ensure_ascii=False)
    order_pub.publish(String(data=payload))
    db_pub.publish(String(data=json.dumps(to_db_record(order), ensure_ascii=False)))
    node.get_logger().info(f"/order 보냄: {payload}")

    end = time.monotonic() + args.wait
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if alerts:
        for a in alerts:
            node.get_logger().warn(f"/alert 받음: {a}")
    else:
        node.get_logger().info(f"{args.wait:.0f}초 동안 /alert 없음 (계획 · 적재 로그를 확인하세요)")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()

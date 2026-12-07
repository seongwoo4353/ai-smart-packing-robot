"""마이크 없이 /order 를 한 번 보낸다 (음성 노드와 같은 형식). 시뮬레이션 시험용.

  ros2 run pack_control_sim send_order                                  # 빼빼로 · 오레오 · 마이쮸, 2호
  ros2 run pack_control_sim send_order --items 몽쉘:1 --box large       # → /alert (pie 202mm: RG2 로 못 다룸)
  ros2 run pack_control_sim send_order --items 빼빼로:1 마이쮸:1 --box small
  ros2 run pack_control_sim send_order --items 오레오:1 --box small     # → /alert box_too_small
"""
import argparse
import json
import time

import rclpy
from std_msgs.msg import String

BOX_ID = {"small": "1", "medium": "2", "large": "2-1"}


def build(items, box):
    parsed = []
    for it in items:
        name, _, cnt = it.partition(":")
        parsed.append({"name": name, "count": int(cnt or 1)})
    order = {"order_id": time.strftime("SIM-%Y%m%d-%H%M%S"), "order_status": "ok", "mode": "simple",
             "raw_text": "(send_order)", "items": parsed, "conditions": [], "question": ""}
    if box:
        order.update(box=box, box_id=BOX_ID[box], box_source="ui")
    return order


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--items", nargs="*", default=["빼빼로:1", "오레오:1", "마이쮸:1"])   # DB 실측으로 담을 수 있는 3종
    ap.add_argument("--box", default="medium", choices=["small", "medium", "large", ""])
    ap.add_argument("--wait", type=float, default=3.0, help="/alert 를 기다리는 시간 (초)")
    args, _ = ap.parse_known_args()
    rclpy.init()
    node = rclpy.create_node("send_order")
    pub = node.create_publisher(String, "/order", 10)
    node.create_subscription(String, "/alert", lambda m: print(f"/alert {m.data}"), 10)
    end = time.monotonic() + 5.0
    while pub.get_subscription_count() == 0 and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    order = build(args.items, args.box)
    pub.publish(String(data=json.dumps(order, ensure_ascii=False)))
    print(f"/order {json.dumps(order, ensure_ascii=False)}")
    end = time.monotonic() + args.wait
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()

#!/usr/bin/env python3
"""실제 카메라 + YOLO 검출 데이터를 받아 JSON 으로 저장한다 (preview · dry · live 가 켜져 있을 때, 다른 터미널에서).

로봇이 관찰 자세로 움직인 뒤 /perception/objects (RealSense + YOLO) 결과를 받는다. torch 는 쓰지 않는다.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import rclpy
from packing_interfaces.srv import PerceptionObjects


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--timeout", type=float, default=120.0)
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("yolo_capture")
    cli = node.create_client(PerceptionObjects, "/perception/objects")
    if not cli.wait_for_service(timeout_sec=10.0):
        sys.exit("인지 노드(/perception/objects)가 없습니다 → 터미널 1 에서 bash yolo_phase2_muzoko.sh rl 을 먼저 켜세요")
    req = PerceptionObjects.Request()
    req.order_id = time.strftime("YOLO-%H%M%S")
    print("YOLO 검출 요청 (로봇이 관찰 자세로 움직입니다) ...", flush=True)
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=args.timeout)
    res = fut.result() if fut.done() else None
    if res is None:
        sys.exit(f"{args.timeout:.0f}초 안에 응답 없음")
    if not res.success:
        sys.exit(f"검출 실패: {res.message}")
    objs = [{"instance_id": o.instance_id, "class_name": o.class_name, "product_id": o.product_id,
             "confidence": round(float(o.confidence), 3),
             "position_m": [o.pose.position.x, o.pose.position.y, o.pose.position.z],
             "quat_xyzw": [o.pose.orientation.x, o.pose.orientation.y, o.pose.orientation.z, o.pose.orientation.w],
             "measured_m": [o.dimensions_m.x, o.dimensions_m.y, o.dimensions_m.z]} for o in res.objects]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps({"time": time.strftime("%Y-%m-%d %H:%M:%S"), "message": res.message,
                                       "objects": objs}, ensure_ascii=False, indent=1))
    print(f"YOLO 검출 {len(objs)}개 ({res.message}) → {args.output}")
    for o in objs:
        x, y, _ = o["position_m"]
        print(f"  {o['class_name']:16} 점수 {o['confidence']:.2f}  위치 ({x*1000:.0f}, {y*1000:.0f}) mm  "
              f"잰 크기 {' × '.join(f'{v*1000:.0f}' for v in o['measured_m'])} mm")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

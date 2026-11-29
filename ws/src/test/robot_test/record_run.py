"""두산 M0609 실행 기록 (가상 · 실제 공통): TCP(posx) · 관절 · 계획 미리 보기 · /alert 를 JSON 으로 저장.

  python3 record_run.py run.json 600        # 600초 동안 기록 (robot_test.launch.py 와 같은 ROS_DOMAIN_ID)
  필요: source ~/cobot2_ws/install/setup.bash (dsr_msgs2) + ~/cobot2/ws/install/setup.bash (packing_interfaces)
"""
import json
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from dsr_msgs2.srv import GetCurrentPosx
from packing_interfaces.msg import PackingPlan

OUT = sys.argv[1]
DURATION = float(sys.argv[2]) if len(sys.argv) > 2 else 600.0
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def main():
    rclpy.init()
    n = rclpy.create_node("run_recorder")
    data = {"t0": time.time(), "posx": [], "joints": [], "plans": [], "alerts": [], "done": False}
    lock = threading.Lock()

    def on_js(m):
        with lock:
            data["joints"].append([time.time() - data["t0"], list(m.name), [round(v, 5) for v in m.position]])

    def on_plan(m):
        items = []
        for it in m.items:
            items.append({"seq": it.sequence, "id": it.instance_id, "pid": it.product_id,
                          "corner": [it.placement_min_corner_mm.x, it.placement_min_corner_mm.y, it.placement_min_corner_mm.z],
                          "size": [it.placed_size_mm.x, it.placed_size_mm.y, it.placed_size_mm.z],
                          "pick": [it.pick_pose.pose.position.x, it.pick_pose.pose.position.y, it.pick_pose.pose.position.z],
                          "method": it.place_method, "open": it.gripper_open_width_mm,
                          "grip": it.gripper_grip_width_mm, "release": it.gripper_release_width_mm,
                          "tool": it.place_method == "tool_push", "tipped": it.tipped})
        bp = m.box_pose.position
        with lock:
            data["plans"].append({"t": time.time() - data["t0"], "order_id": m.order_id, "box_id": m.box_id,
                                  "inner": [m.box_inner_mm.x, m.box_inner_mm.y, m.box_inner_mm.z],
                                  "box_pose": [bp.x, bp.y, bp.z], "items": items, "replan": m.is_replan})

    def on_alert(m):
        with lock:
            data["alerts"].append([time.time() - data["t0"], json.loads(m.data)])

    n.create_subscription(JointState, "/dsr01/joint_states", on_js, 50)
    n.create_subscription(PackingPlan, "/plan/preview", on_plan, LATCHED)
    n.create_subscription(String, "/alert", on_alert, 10)
    cli = n.create_client(GetCurrentPosx, "/dsr01/dsr_controller2/aux_control/get_current_posx")
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    cli.wait_for_service(timeout_sec=10.0)
    print("recorder ready", flush=True)
    end = time.time() + DURATION
    last_save = 0.0
    while time.time() < end:
        req = GetCurrentPosx.Request()
        req.ref = 0
        fut = cli.call_async(req)
        t_wait = time.time() + 1.0
        while not fut.done() and time.time() < t_wait:
            time.sleep(0.01)
        if fut.done() and fut.result() is not None and fut.result().success and fut.result().task_pos_info:
            p = list(fut.result().task_pos_info[0].data)[:6]
            with lock:
                data["posx"].append([time.time() - data["t0"]] + [round(v, 2) for v in p])
        if time.time() - last_save > 2.0:
            with lock:
                json.dump(data, open(OUT, "w"), ensure_ascii=False)
            last_save = time.time()
        time.sleep(0.1)
    with lock:
        json.dump(data, open(OUT, "w"), ensure_ascii=False)
    ex.shutdown()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

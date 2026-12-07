"""시뮬 정답 인식: YOLO 대신 MuJoCo 가 아는 물건 화소를 준다 (CV=truth). 실제 로봇에는 쓰지 않는다.

YOLO v9 가 위에서 본 페이즈 2 상품을 헷갈려서 (v10 · v11 은 2026-12-02 교체, v10 도 초코비 · 초코송이를 자주 놓침)(초코비 → 빼빼로, 초코픽 → 마이쮸, 2026-12-01) 나머지 흐름을 시험하려고 둔다.
"""
import json
import threading
import time

import numpy as np

NAMES = {"P001": "peppero_almond", "P002": "OREO_original", "P003": "jelly_red", "P004": "Diget", "P005": "chocoss",
         "P006": "chocob", "P007": "chocopick"}


def make(_path):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from robot_control.camera_scan import Detection
    from sensor_msgs.msg import Image

    from .scene import product_names
    last = {}
    node = rclpy.create_node("sim_truth_detector")
    node.create_subscription(Image, "/sim/labels", lambda m: last.update(img=m), qos_profile_sensor_data)
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, "/sim/state", lambda m: last.update(spawn=json.loads(m.data).get("spawn", 0)), latched)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    items = product_names()
    from .faults import Faults
    faults = Faults(log=node.get_logger().warn)         # 고장 주입 (SIM_FAULTS): 못 봄 · 잘못 봄 · 위치 어긋남

    def detect(color, _confidence):
        end = time.monotonic() + 3.0
        while "img" not in last and time.monotonic() < end:
            time.sleep(0.05)
        if "img" not in last:
            raise RuntimeError("/sim/labels 없음 (가상 로봇이 켜져 있는지 확인)")
        m = last["img"]
        lab = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width)
        found = [(int(i), NAMES[items[i - 1].split("_")[0]], lab == i) for i in np.unique(lab) if i and (lab == i).sum() >= 60]
        out = []
        for name, mask in faults.detections(found, last.get("spawn", 0)):
            v, u = np.nonzero(mask)
            out.append(Detection(class_name=name, confidence=0.99, bbox=(int(u.min()), int(v.min()), int(u.max()) + 1, int(v.max()) + 1), mask=mask))
        return out
    return detect

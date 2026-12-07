"""시스템 점검 노드: 자동 점검 + 사람 확인 → /system/health (JSON, period_s 마다).

  ros2 launch system_check system_check.launch.py                 # 실제 로봇 (config/real.yaml)
  ros2 launch system_check system_check.launch.py profile:=mock   # 가짜 노드 (config/mock.yaml)

받는 것
  /system/confirm (std_msgs/String JSON)  {"key": "workspace_clear", "checked": true} / {"reset": true}
  /pack/_action/status                    적재 Action 이 끝나면(성공 · 실패 · 취소) 사람 확인을 풀어 준다
보내는 것
  /system/health  (std_msgs/String JSON)  형식: docs/인터페이스.md "시스템 점검"

파라미터는 매 주기 다시 읽는다 → 개발자 모드(웹 UI)나 `ros2 param set` 으로 바꾸면 바로 반영된다.
서비스 · 노드는 ROS 그래프에 있는지만 본다 (호출하지 않음). 토픽은 실제로 받아서 주기(Hz)를 잰다.
"""
import json
import os
import time
from collections import deque

import rclpy
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import String

from system_check.checks import (ConfirmState, RateCounter, check_names, check_rate, compute_ready,
                                 env_key_present, make_check)

try:
    import psutil
except ImportError:
    psutil = None

STRS = ParameterDescriptor(type=ParameterType.PARAMETER_STRING_ARRAY)
BEST_EFFORT = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
TERMINAL_STATUS = {4, 5, 6}   # action_msgs/GoalStatus SUCCEEDED, CANCELED, ABORTED

DEFAULTS = {
    "period_s": 1.0,
    "profile": "real",
    "required_checks": ["robot", "camera", "joint_states", "db", "planner", "voice"],
    "robot.services": ["/dsr01/dsr_controller2/aux_control/get_current_posj",
                       "/dsr01/dsr_controller2/motion/move_stop"],
    "camera.color_topic": "/camera/camera/color/image_raw",
    "camera.depth_topic": "/camera/camera/aligned_depth_to_color/image_raw",
    "camera.info_topic": "/camera/camera/color/camera_info",
    "camera.min_hz": 10.0,
    "joint_states.topic": "/dsr01/joint_states",
    "joint_states.min_hz": 20.0,
    "db.services": ["/db/box", "/ontology/dict", "/db/save_run"],
    "planner.nodes": ["planner"],
    "voice.services": ["/voice/order"],
    "llm.env_name": "OPENAI_API_KEY",
    "mic.env_name": "VOICE_MIC_DEVICE",
    "nodes.expected": ["planner", "voice_order_node", "web_ui", "system_check", "manual_control"],
    "confirm.keys": ["workspace_clear", "estop_released", "items_on_shelf"],
    "confirm.labels": ["작업 공간에 사람 · 장애물 없음", "비상정지 해제", "선반에 물건 놓음"],
    "confirm.reset_on_pack_done": True,
    "pack.status_topic": "/pack/_action/status",
}

HINTS = {
    "robot": "로봇 bringup (roboton): ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100",
    "camera": "RealSense 실행 (realsense) 또는 bringup camera:=true. 토픽이 /camera/camera/... 면 이름 확인",
    "joint_states": "로봇 bringup 확인 (joint_state_broadcaster)",
    "db": "DB 노드 실행 (지금은 mock: ros2 launch integration_mock mock_all.launch.py)",
    "planner": "계획 노드 실행: ros2 launch packing_planner planner.launch.py",
    "voice": "음성 노드 실행: ros2 run voice_processing voice_order",
    "llm": "OPENAI_API_KEY 를 환경변수나 voice_processing/resource/.env 에 넣기 (값은 화면에 표시하지 않음)",
    "mic": "USB 마이크 연결 확인 (arecord -l), 필요하면 VOICE_MIC_DEVICE 지정",
}


class SystemCheck(Node):
    def __init__(self):
        super().__init__("system_check")
        for name, value in DEFAULTS.items():
            if isinstance(value, list):
                self.declare_parameter(name, value, STRS)
            else:
                self.declare_parameter(name, value)
        p = self.p
        self.confirms = ConfirmState(p("confirm.keys"), p("confirm.labels"))
        self.rates = {}          # key -> (topic, RateCounter, subscription)
        self.cam_size = None
        self.cam_info_sub = None
        self.cam_info_topic = None
        self.prev_levels = {}
        self.events = deque(maxlen=30)
        self.seen_goals = set()
        self.pack_sub = None
        self.pack_topic = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, "/system/health", latched)
        self.create_subscription(String, "/system/confirm", self.on_confirm, 10)
        if psutil:
            psutil.cpu_percent(None)   # 첫 호출은 0 이라 미리 한 번
        self.period = float(p("period_s"))
        self.timer = self.create_timer(self.period, self.tick)
        self.event("info", f"시작 (profile={p('profile')})")

    def p(self, name):
        return self.get_parameter(name).value

    def event(self, kind, text):
        self.events.appendleft({"t": time.strftime("%H:%M:%S"), "kind": kind, "text": text})
        if kind in ("error", "reset"):   # rclpy: 한 호출 자리에서 로그 수준을 바꾸면 ValueError → 수준별로 다른 줄
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

    # ---------- 받기 ----------
    def on_confirm(self, msg):
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if d.get("reset"):
            self.confirms.reset()
            self.event("reset", "사람 확인 초기화 (수동)")
        elif "key" in d and self.confirms.set(d["key"], d.get("checked", False)):
            self.event("info", f"사람 확인 {'체크' if d.get('checked') else '해제'}: {d['key']}")

    def on_pack_status(self, msg):
        for st in msg.status_list:
            gid = bytes(st.goal_info.goal_id.uuid).hex()
            if st.status in TERMINAL_STATUS and gid not in self.seen_goals:
                self.seen_goals.add(gid)
                name = {4: "성공", 5: "취소", 6: "실패"}[st.status]
                if self.p("confirm.reset_on_pack_done") and self.confirms.reset():
                    self.event("reset", f"적재 {name} → 사람 확인 초기화 (다음 주문 전에 다시 확인)")
                else:
                    self.event("info", f"적재 {name}")
        if len(self.seen_goals) > 500:
            self.seen_goals.clear()

    # ---------- 구독 관리 (파라미터로 토픽 이름이 바뀌면 다시 만든다) ----------
    def topic_type(self, topic):
        for name, types in self.get_topic_names_and_types():
            if name == topic and types:
                return types[0]
        return None

    def ensure_rate(self, key, topic):
        cur = self.rates.get(key)
        if cur and cur[0] == topic and cur[2] is not None:
            return cur[1]
        if cur and cur[2] is not None:
            self.destroy_subscription(cur[2])
        counter = RateCounter()
        type_name = self.topic_type(topic)
        sub = None
        if type_name:
            from rosidl_runtime_py.utilities import get_message
            sub = self.create_subscription(get_message(type_name), topic, lambda _m, c=counter: c.tick(),
                                           BEST_EFFORT, raw=True)   # raw: 영상도 역직렬화 안 함
        self.rates[key] = (topic, counter, sub)
        return counter if sub else None

    def ensure_cam_info(self, topic):
        if self.cam_info_topic == topic and self.cam_info_sub is not None:
            return
        if self.cam_info_sub is not None:
            self.destroy_subscription(self.cam_info_sub)
            self.cam_info_sub = None
        if self.topic_type(topic):
            from sensor_msgs.msg import CameraInfo
            self.cam_info_sub = self.create_subscription(
                CameraInfo, topic, lambda m: setattr(self, "cam_size", (m.width, m.height)), BEST_EFFORT)
            self.cam_info_topic = topic

    def ensure_pack_sub(self, topic):
        if self.pack_topic == topic and self.pack_sub is not None:
            return
        if self.pack_sub is not None:
            self.destroy_subscription(self.pack_sub)
            self.pack_sub = None
        if self.topic_type(topic):
            from action_msgs.msg import GoalStatusArray
            self.pack_sub = self.create_subscription(GoalStatusArray, topic, self.on_pack_status, 10)
            self.pack_topic = topic

    def hz(self, key, topic):
        counter = self.ensure_rate(key, topic)
        return None if counter is None else counter.take_hz()

    # ---------- 점검 ----------
    def run_checks(self):
        p = self.p
        req = set(p("required_checks"))
        # 서비스 이름 목록에는 클라이언트만 있는 서비스도 나온다 → 서버가 실제로 있는 것만 센다
        services = {n for n, _ in self.get_service_names_and_types() if self.count_services(n) > 0}
        graph = [(n, ns) for n, ns in self.get_node_names_and_namespaces() if not n.startswith("_")]  # _ = 숨은 노드 (ros2cli 등)
        nodes = {(ns.rstrip("/") + "/" + n) for n, ns in graph}
        node_short = {n for n, _ in graph}
        checks = []

        checks.append(check_names("robot", "로봇 연결", services, p("robot.services"), "서비스",
                                  HINTS["robot"], "robot" in req))

        self.ensure_cam_info(p("camera.info_topic"))
        color_hz = self.hz("camera_color", p("camera.color_topic"))
        depth_hz = self.hz("camera_depth", p("camera.depth_topic"))
        size = f"{self.cam_size[0]}x{self.cam_size[1]}" if self.cam_size else ""
        cam = check_rate("camera", "카메라", color_hz, p("camera.min_hz"), p("camera.color_topic"),
                         HINTS["camera"], "camera" in req, extra=size)
        if cam["level"] == "ok" and not depth_hz:
            cam = make_check("camera", "카메라", True, cam["detail"] + " · 깊이 없음",
                             "align_depth.enable:=true 확인", "camera" in req, warn=True)
        checks.append(cam)

        js_hz = self.hz("joint_states", p("joint_states.topic"))
        checks.append(check_rate("joint_states", "관절값", js_hz, p("joint_states.min_hz"),
                                 p("joint_states.topic"), HINTS["joint_states"], "joint_states" in req))
        checks.append(check_names("db", "DB", services, p("db.services"), "서비스", HINTS["db"], "db" in req))
        checks.append(check_names("planner", "계획", node_short, p("planner.nodes"), "노드",
                                  HINTS["planner"], "planner" in req))
        checks.append(check_names("voice", "음성", services, p("voice.services"), "서비스",
                                  HINTS["voice"], "voice" in req))

        ok, where = env_key_present(p("llm.env_name"), self.env_files())
        checks.append(make_check("llm", "LLM 키", ok, f"{p('llm.env_name')} 있음 ({where})" if ok
                                 else f"{p('llm.env_name')} 없음", HINTS["llm"], "llm" in req))
        checks.append(self.check_mic("mic" in req))

        metrics = {"hz": {"camera_color": color_hz, "camera_depth": depth_hz, "joint_states": js_hz}}
        if psutil:
            metrics["cpu_percent"] = psutil.cpu_percent(None)
            metrics["mem_percent"] = psutil.virtual_memory().percent
        expected = p("nodes.expected")
        node_status = [{"name": n, "running": ("/" + n.lstrip("/")) in nodes or n.lstrip("/") in node_short}
                       for n in expected]
        return checks, metrics, node_status, sorted(nodes)

    def env_files(self):
        files = []
        try:
            from ament_index_python.packages import get_package_share_directory
            files.append(os.path.join(get_package_share_directory("voice_processing"), "resource", ".env"))
        except Exception:  # noqa: BLE001  음성 패키지가 없는 PC
            pass
        return files

    def check_mic(self, required):
        try:
            import sounddevice as sd
        except Exception:  # noqa: BLE001
            return make_check("mic", "마이크", False, "sounddevice 없음 (확인 불가)", HINTS["mic"], required)
        override = os.environ.get(self.p("mic.env_name"))
        try:
            devs = [d for d in sd.query_devices() if d["max_input_channels"] > 0]
        except Exception as e:  # noqa: BLE001
            return make_check("mic", "마이크", False, f"장치 목록 실패: {e}", HINTS["mic"], required)
        if not devs:
            return make_check("mic", "마이크", False, "입력 장치 없음", HINTS["mic"], required)
        usb = [d["name"] for d in devs if "usb" in d["name"].lower()]
        detail = f"입력 장치 {len(devs)}개" + (f" · USB: {usb[0]}" if usb else "") + \
                 (f" · 지정 {override}" if override else "")
        return make_check("mic", "마이크", True, detail, HINTS["mic"], required, warn=not usb and not override)

    def tick(self):
        p = self.p
        if abs(float(p("period_s")) - self.period) > 1e-6 and float(p("period_s")) > 0.1:
            self.period = float(p("period_s"))
            self.timer.cancel()
            self.timer = self.create_timer(self.period, self.tick)
        self.confirms.set_items(p("confirm.keys"), p("confirm.labels"))
        self.ensure_pack_sub(p("pack.status_topic"))

        checks, metrics, node_status, all_nodes = self.run_checks()
        new_errors = []
        for c in checks:
            prev = self.prev_levels.get(c["key"])
            if c["level"] == "error" and prev not in (None, "error"):
                new_errors.append(c)
            if prev is not None and prev != c["level"]:
                self.event("error" if c["level"] == "error" else "info",
                           f"{c['label']}: {prev} → {c['level']} ({c['detail']})")
            self.prev_levels[c["key"]] = c["level"]
        if new_errors and self.confirms.reset():
            self.event("reset", "점검 오류 발생 → 사람 확인 초기화")

        confirms = self.confirms.as_list()
        ready, reasons = compute_ready(checks, confirms)
        health = {
            "stamp": time.strftime("%Y-%m-%d %H:%M:%S"),
            "profile": p("profile"),
            "ready": ready,
            "reasons": reasons,
            "checks": checks,
            "confirms": confirms,
            "nodes": node_status,
            "all_nodes": all_nodes,
            "metrics": metrics,
            "events": list(self.events),
        }
        self.pub.publish(String(data=json.dumps(health, ensure_ascii=False)))


def main():
    rclpy.init()
    node = SystemCheck()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C · launch 종료(SIGTERM)
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

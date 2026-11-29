"""조작 명령 노드: /voice/command 를 받아 로봇을 멈추고 · 홈으로 보내고 · 직접 교시 모드로 바꾼다.

  ros2 run manual_control manual_control --ros-args --params-file <share>/manual_control/config/manual_control.yaml
  (통합 launch: ros2 launch cobot2_bringup system.launch.py)

명령 (std_msgs/String, 음성 노드와 웹 UI 개발자 모드가 보낸다)
  stop   → 로봇 move_stop(DR_QSTOP) + 진행 중인 /pack 전부 취소          (다른 명령보다 먼저, 바로 실행)
  cancel → 진행 중인 /pack 전부 취소
  home   → 자동 모드(set_robot_mode 1) → move_joint(home_posj, 비동기)     (적재 중이면 거부)
  teach  → move_stop → 수동 모드(set_robot_mode 0) = 직접 교시. 끝나면 "홈으로"
결과
  /alert                 {"kind": "manual", "text", "order_id": null, "code"}  (UI 에 표시)
  /manual_control/state  {"mode", "last_command", "last_result", "ok", "at", "packing", "robot"} (latched)

두산 서비스는 DSR_ROBOT2 를 쓰지 않고 dsr_msgs2 서비스를 직접 부른다 (기다리다 멈추지 않게 timeout).
참고: ws/src/test/다각도촬영/multiview_capture.py 의 Dsr.go_home · direct_teach · move_stop
"""
import json
import queue
import threading
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from manual_control.logic import ACTIVE_STATUS, plan_command

try:
    from dsr_msgs2.srv import MoveJoint, MoveStop, SetRobotMode
except ImportError:          # ~/cobot2_ws 를 source 안 함 → 로봇 동작 없이 /pack 취소만
    MoveJoint = MoveStop = SetRobotMode = None

DR_QSTOP = 1
ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS = 0, 1
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ManualControl(Node):
    def __init__(self):
        super().__init__("manual_control")
        d = self.declare_parameter
        d("robot_ns", "dsr01")
        d("command_topic", "/voice/command")
        d("pack_action", "/pack")
        d("home_posj", [0.0, 0.0, 90.0, 0.0, 90.0, 0.0],
          ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE_ARRAY))
        d("home_vel", 20.0)
        d("home_acc", 20.0)
        d("refuse_home_while_packing", True)
        d("service_timeout_s", 2.0)
        self.cb = ReentrantCallbackGroup()
        self.mode = "auto"
        self.active_goals = set()
        self.state = {"mode": self.mode, "last_command": None, "last_result": "시작", "ok": True,
                      "at": time.strftime("%H:%M:%S"), "packing": False, "robot": MoveStop is not None}
        self.jobs = queue.Queue()

        ns = "/" + self.p("robot_ns").strip("/")
        if MoveStop is not None:
            self.stop_cli = self.create_client(MoveStop, f"{ns}/dsr_controller2/motion/move_stop", callback_group=self.cb)
            self.mode_cli = self.create_client(SetRobotMode, f"{ns}/dsr_controller2/system/set_robot_mode",
                                               callback_group=self.cb)
            self.movej_cli = self.create_client(MoveJoint, f"{ns}/dsr_controller2/motion/move_joint",
                                                callback_group=self.cb)
        pack = self.p("pack_action").rstrip("/")
        self.cancel_cli = self.create_client(CancelGoal, f"{pack}/_action/cancel_goal", callback_group=self.cb)
        self.alert_pub = self.create_publisher(String, "/alert", 10)
        self.state_pub = self.create_publisher(String, "/manual_control/state", LATCHED)
        self.create_subscription(String, self.p("command_topic"), self.on_command, 10, callback_group=self.cb)
        self.create_subscription(GoalStatusArray, f"{pack}/_action/status", self.on_pack_status, 10,
                                 callback_group=self.cb)
        threading.Thread(target=self.worker, daemon=True).start()
        if MoveStop is None:
            self.get_logger().warning("dsr_msgs2 없음 (~/cobot2_ws source 안 함) → 로봇 동작 없이 /pack 취소만 합니다")
        self.publish_state()
        self.get_logger().info(f"준비: {self.p('command_topic')} (stop / cancel / home / teach)")

    def p(self, name):
        return self.get_parameter(name).value

    # ---------- 받기 ----------
    def on_pack_status(self, msg):
        self.active_goals = {bytes(s.goal_info.goal_id.uuid).hex() for s in msg.status_list
                             if s.status in ACTIVE_STATUS}
        packing = bool(self.active_goals)
        if packing != self.state["packing"]:
            self.state["packing"] = packing
            self.publish_state()

    def on_command(self, msg):
        cmd = msg.data.strip().lower()
        if cmd == "stop":
            self.run("stop")          # 멈춤은 줄 서지 않고 바로 (홈 이동 중이어도)
        elif cmd in ("cancel", "home", "teach"):
            self.jobs.put(cmd)
        else:
            self.get_logger().info(f"모르는 명령 무시: {cmd!r}")

    def worker(self):
        while rclpy.ok():
            try:
                cmd = self.jobs.get(timeout=0.5)
            except queue.Empty:
                continue
            self.run(cmd)

    # ---------- 실행 ----------
    def run(self, cmd):
        steps, refuse = plan_command(cmd, bool(self.active_goals), self.p("refuse_home_while_packing"))
        if refuse:
            return self.report(cmd, False, refuse, "refused")
        notes, ok = [], True
        for step in steps:
            good, note = getattr(self, "step_" + step)()
            notes.append(note)
            if not good and step in ("set_auto", "set_manual", "move_home"):
                ok = False
                break               # 모드 전환이 안 되면 다음 단계(이동)를 하지 않는다
            ok = ok and good
        if ok:
            self.mode = {"teach": "teach", "home": "auto"}.get(cmd, self.mode)
        text = {"stop": "멈춤", "cancel": "취소", "home": "홈 이동", "teach": "직접 교시"}[cmd]
        self.report(cmd, ok, f"{text}: " + " · ".join(n for n in notes if n), "done" if ok else "failed")

    def call(self, cli, req, what):
        if cli is None:
            return None, f"{what}: 서비스 없음"
        if not cli.wait_for_service(timeout_sec=0.5):
            return None, f"{what}: {cli.srv_name} 없음 (로봇 bringup 확인)"
        done = threading.Event()
        fut = cli.call_async(req)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(float(self.p("service_timeout_s"))):
            return None, f"{what}: 응답 없음"
        return fut.result(), ""

    def _robot(self):
        return MoveStop is not None

    def step_move_stop(self):
        if not self._robot():
            return False, "로봇 없음 (dsr_msgs2 없음)"
        req = MoveStop.Request()
        req.stop_mode = DR_QSTOP
        res, why = self.call(self.stop_cli, req, "move_stop")
        if res is None:
            return False, why
        return bool(res.success), "로봇 멈춤" if res.success else "move_stop 실패"

    def step_wait(self):
        time.sleep(0.5)
        return True, ""

    def _set_mode(self, mode, label):
        if not self._robot():
            return False, "로봇 없음 (dsr_msgs2 없음)"
        req = SetRobotMode.Request()
        req.robot_mode = mode
        res, why = self.call(self.mode_cli, req, "set_robot_mode")
        if res is None:
            return False, why
        return bool(res.success), f"{label} 모드" if res.success else f"{label} 모드 전환 실패 (팬던트 확인)"

    def step_set_auto(self):
        return self._set_mode(ROBOT_MODE_AUTONOMOUS, "자동")

    def step_set_manual(self):
        good, note = self._set_mode(ROBOT_MODE_MANUAL, "수동")
        if good:
            note += " → 손목 콕핏 버튼을 누른 채 손으로 움직이세요. 끝나면 '홈으로'"
        return good, note

    def step_move_home(self):
        if not self._robot():
            return False, "로봇 없음 (dsr_msgs2 없음)"
        req = MoveJoint.Request()
        req.pos = [float(v) for v in self.p("home_posj")]
        req.vel, req.acc = float(self.p("home_vel")), float(self.p("home_acc"))
        req.time, req.radius, req.mode, req.blend_type = 0.0, 0.0, 0, 0
        req.sync_type = 1             # 비동기: 바로 돌아와서 이동 중에도 "멈춰" 를 받을 수 있게
        res, why = self.call(self.movej_cli, req, "move_joint")
        if res is None:
            return False, why
        return bool(res.success), f"홈 {list(req.pos)} 로 이동 시작" if res.success else "홈 이동 명령 실패"

    def step_cancel_pack(self):
        if not self.active_goals:
            return True, "진행 중인 적재 없음"
        req = CancelGoal.Request()     # goal_id 0 · stamp 0 = 모든 goal 취소
        res, why = self.call(self.cancel_cli, req, "/pack 취소")
        if res is None:
            return False, why
        n = len(res.goals_canceling)
        if res.return_code != 0 and n == 0:
            # 계획 노드도 /voice/command stop · cancel 을 받아 먼저 취소하므로, 이미 취소 중이면 여기서는 0건이 정상
            return True, "적재 취소 요청 (계획 노드가 이미 취소 중)"
        return res.return_code == 0, f"적재 {n}건 취소 요청" if res.return_code == 0 else f"적재 취소 거부 (code {res.return_code})"

    # ---------- 알리기 ----------
    def report(self, cmd, ok, text, code):
        # rclpy 는 한 호출 자리에서 로그 수준을 바꾸면 ValueError → 수준별로 다른 줄
        if ok:
            self.get_logger().info(text)
        else:
            self.get_logger().warning(text)
        self.alert_pub.publish(String(data=json.dumps(
            {"kind": "manual", "text": text, "order_id": None, "code": f"{cmd}_{code}"}, ensure_ascii=False)))
        self.state.update({"mode": self.mode, "last_command": cmd, "last_result": text, "ok": ok,
                           "at": time.strftime("%H:%M:%S")})
        self.publish_state()

    def publish_state(self):
        self.state_pub.publish(String(data=json.dumps(self.state, ensure_ascii=False)))


def main():
    rclpy.init()
    node = ManualControl()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

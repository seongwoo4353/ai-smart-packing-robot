"""MuJoCo 가상 로봇 노드 (2026-12-01). 실제 로봇 · 그리퍼 · RealSense 자리를 대신한다.

  두산 서비스 (/dsr01/dsr_controller2/...)  인지 노드가 쓰는 자세 읽기 · 이동 · 역기구학
  카메라 (/camera/camera/...)               손목 RGB + 같은 시점 깊이 (640 x 480)
  /pack                                     제어 파트 pack_server 코드(GoalRunner · 단계 · 안전 검사)를 그대로, 로봇만 가상
  /plan/preview                             계획이 고른 상자를 자리에 놓는다 (사람이 상자를 놓는 동작 대신)
  /sim/spawn (String JSON)                  {"items": {"P002": 1, "P003": 1}, "seed": 3} 또는 {"poses": [["P002", 600, -150, 80]]}
                                            또는 {"remove": ["P006"]} (작업대에서 그 상품만 치움, 2026-12-03)
  /sim/state (String JSON, latched)         실제 물건 자리 · 상자 안에 있는지 (CV 판정과 비교용. 계획 · 인지는 쓰지 않음)
실제 로봇에는 연결하지 않는다.
"""
from __future__ import annotations

import json
import math
import os
import random
import threading
import time

os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np                                                                        # noqa: E402
import rclpy                                                                              # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup                                  # noqa: E402
from rclpy.executors import MultiThreadedExecutor                                         # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, JointState                                 # noqa: E402
from std_msgs.msg import Float64MultiArray, String                                        # noqa: E402

from .scene import CAMERA, POOL, TABLE_Z, TCP_M                                           # noqa: E402
from .world import Stopped, World                                                         # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# 물건을 놓는 범위: 로봇이 닿고 관찰 자세에서 다 보이는 곳
AREA_X, AREA_Y, GAP_MM, EDGE_PX = (400, 690), (-290, -30), 15, 20     # GAP 42 -> 15 mm (2026-12-02: 5개짜리도 놓이게)


def shared(package):
    """패키지 자료 폴더. 빌드 전(소스 실행)이면 소스 폴더."""
    src = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", package))
    if os.path.isdir(os.path.join(src, "config")):
        return src
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory(package)


class SimRobot:
    """robot_control.robot.DoosanRobot 과 같은 이름의 메서드. 실패하면 MotionError."""

    def __init__(self, world, cfg, log):
        self.w, self.cfg, self._log = world, cfg, log
        self.pick_assist = os.environ.get("SIM_PICK_ASSIST", "off") == "on"
        if self.pick_assist:
            log("[시뮬] 집기 도움 켬: 집는 동안 옆 물건은 그리퍼와 닿지 않음 (학습용, 평가 · 실제 로봇은 끔)")
        m = cfg["motion"]
        self.vel_j, self.home_j = float(m["movej_vel_deg_s"]), cfg["robot"]["home_j"]

    def _assist(self, stage):
        """집기 도움 (SIM_PICK_ASSIST=on, 학습에서만): 내려가 잡고 드는 동안 옆 물건은 그리퍼와 닿지 않음."""
        if not self.pick_assist:
            return
        if stage == "grasp" and self.w.ghosted is None:
            x, y = self.current_posx()[:2]
            key = self.w.call(self.w.pick_target, (x, y))
            if key:
                self.w.call(self.w.ghost_except, key)
        elif stage not in ("pre_grasp", "grasp", "lift") and self.w.ghosted is not None:
            # 그리퍼가 옆 물건 위로 올라간 뒤에만 끈다 (다시 내려놓기 · retreat 중에 겹친 채 켜면 물건이 튕겨 나감, 2026-12-02)
            z = self.current_posx()[2]
            if z > self.w.call(self.w.neighbor_top, self.w.ghosted) + 10.0:
                self.w.call(self.w.unghost)

    def _do(self, stage, fn, *a):
        from robot_control.robot import MotionError
        self._assist(stage)
        if self.w.faults.abort(stage):
            raise MotionError("ABORTED", stage, "정지 (시뮬 고장 주입)")
        try:
            return self.w.call(fn, *a)
        except Stopped:
            raise MotionError("ABORTED", stage, "정지") from None

    def move_home(self):
        self.move_joints_to(self.home_j, "home")

    def move_joints_to(self, posj, stage):
        self._do(stage, self.w.move_joints, list(posj), self.vel_j)

    def _ik(self, target, stage):
        from robot_control.robot import MotionError
        from robot_control.transforms import posx_to_matrix
        q = self.w.ik_best(posx_to_matrix(self.w.faults.shift(target)), self.w.joints())
        if q is None or (stage != "home" and self.w.faults.ik(stage)):
            raise MotionError("IK_FAILED", stage, f"역기구학으로 갈 수 없는 자세 {[round(float(v), 1) for v in target]}")
        return q

    def move_joint_to(self, target, stage):
        self._do(stage, self.w.move_joints, self._ik(target, stage), self.vel_j)

    def move_line_to(self, target, vel_mm_s, stage, inject=True):
        from robot_control.robot import MotionError
        from robot_control.transforms import posx_to_matrix
        goal = posx_to_matrix(self.w.faults.shift(target))
        ok = self._do(stage, self.w.move_line, goal, vel_mm_s) if inject else self._move_quiet(stage, goal, vel_mm_s)
        if not ok:
            raise MotionError("IK_FAILED", stage, "직선 이동 중 갈 수 없는 자세")

    def lower_until_contact(self, start, vel_mm_s, stage):
        """놓는 자리까지 내려가며 쥔 물건이 다른 것에 닿으면 멈춘다."""
        self.move_line_to(start, vel_mm_s, stage)
        x, y, z, *r = start
        down = float(self.cfg["place_force"]["start_above_mm"])
        for k in range(1, int(down) + 1):                # 1mm 씩: 고장 주입은 한 번만 (위의 move_line_to)
            self.move_line_to([x, y, z - k, *r], vel_mm_s, stage, inject=False)
            if self.w.call(self._held_touches):
                break
        return self.current_posx()[2]

    def _move_quiet(self, stage, goal, vel_mm_s):
        from robot_control.robot import MotionError
        try:
            return self.w.call(self.w.move_line, goal, vel_mm_s)
        except Stopped:
            raise MotionError("ABORTED", stage, "정지") from None

    def _held_touches(self):
        body = {self.w.item_body[k] for k in self.w.held()}
        for c in self.w.data.contact[:self.w.data.ncon]:
            b = {int(self.w.model.geom_bodyid[c.geom1]), int(self.w.model.geom_bodyid[c.geom2])}
            if b & body and not b & set(self.w.fingers):
                return True
        return False

    def push_until_contact(self, start, move, vel_mm_s, stage):
        """시뮬 밀기 (2026-12-02): 힘 센서가 없어 예상 거리만큼 위치로 민다 (닿음 판정 없음). 민 거리를 돌려준다."""
        self.move_line_to(start, vel_mm_s, stage)
        goal = list(start)
        goal[move.direction.index] += move.direction.sign * move.expect_mm
        self.move_line_to(goal, vel_mm_s, stage)
        return float(move.expect_mm)

    def current_posx(self):
        from robot_control.transforms import matrix_to_posx
        return [float(v) for v in matrix_to_posx(self.w.call(self.w.tcp))]

    def tool_force(self):
        return [0.0] * 6

    def current_solution_space(self):
        return 2

    def ik_ok_for_solution(self, target, sol):
        from robot_control.transforms import posx_to_matrix
        return self.w.ik_best(posx_to_matrix(target), self.w.joints()) is not None

    def check_reachable(self, task):
        from robot_control.dsr_safe import SafetyError
        for stage, posx in task.ordered_poses():
            if not self.ik_ok_for_solution(posx, 2):
                raise SafetyError("IK_FAILED", stage, f"{task.item_id}: 역기구학으로 갈 수 없는 자세 {posx}")

    def prepare(self):
        pass

    def stop(self):
        self.w.stop_flag.set()


class SimGripper:
    check_strict = True            # 시뮬은 닫은 폭을 정확히 안다 → 빈손이면 집기 실패

    def __init__(self, world):
        self.w = world

    def setup(self):
        pass

    def open(self, width_mm):
        self.w.faults.new_offset()                     # 고장 주입: 집기 · 놓기마다 손끝 위치 오차
        self.w.call(self.w.open, float(width_mm))

    def grip(self, width_mm, force_n):
        return float(self.w.call(self.w.close, float(width_mm)))


def random_poses(world, items, seed, observe, hand_eye):
    """겹치지 않고, 로봇이 닿고, 관찰 자세에서 다 보이는 자리 (layout.py)."""
    from .layout import random_poses as place
    return place(world.products, items, seed, observe, hand_eye)


class SimNode:
    def __init__(self):
        from robot_control.config import load_config
        self.node = rclpy.create_node("mujoco_sim")
        n = self.node
        for k, v in (("config_path", ""), ("assets", ""), ("seed_file", ""), ("speed", 2.0), ("view", True), ("grasp", "assist"),
                     ("items", "P002:1,P003:1"), ("seed", 1), ("robot_ns", "dsr01")):
            n.declare_parameter(k, v)
        share = shared("mujoco_sim")
        self.cfg = load_config(self.p("config_path") or os.path.join(share, "config", "robot_sim.yaml"))
        seed_file = self.p("seed_file") or os.path.join(shared("packing_planner"), "config", "mongo_seed.json")
        self.world = World(self.p("assets") or os.path.join(share, "assets"), seed_file, self.cfg["vision"]["T_gripper2camera"],
                           self.cfg["robot"]["home_j"], self.p("speed"), self.p("grasp"), n.get_logger().info)
        from .faults import Faults
        self.world.faults = Faults(log=n.get_logger().warn)
        from .layout import GAP_MM
        # 이 시뮬이 실제로 쓰는 설정 (루프가 기록 · 평가 비교에 씀, 2026-12-02: 루프 쪽 환경으로 기록하면 틀렸음)
        self.settings = {"cv": os.environ.get("SIM_CV", "?"), "faults": os.environ.get("SIM_FAULTS", "off"),
                         "assist": os.environ.get("SIM_PICK_ASSIST", "off"), "gap": f"{GAP_MM:g}"}
        n.get_logger().info(f"[시뮬 고장 주입] SIM_FAULTS={os.environ.get('SIM_FAULTS', 'off')} {self.world.faults.r if self.world.faults.on else '(없음)'}")
        self.plan, self.box_pose = None, None
        cb = ReentrantCallbackGroup()
        self._services(cb)
        s, v = self.cfg["camera_scan"], self.cfg["vision"]
        self.color = n.create_publisher(Image, s["color_topic"], qos_profile_sensor_data)
        self.depth = n.create_publisher(Image, v["depth_topic"], qos_profile_sensor_data)
        self.info = n.create_publisher(CameraInfo, v["info_topic"], qos_profile_sensor_data)
        self.labels = n.create_publisher(Image, "/sim/labels", qos_profile_sensor_data)
        self.js = n.create_publisher(JointState, f"/{self.p('robot_ns')}/joint_states", 10)
        self.state = n.create_publisher(String, "/sim/state", LATCHED)
        self.world.frame_hook = self.publish_frame
        from packing_interfaces.msg import PackingPlan
        n.create_subscription(PackingPlan, "/plan/preview", self.on_plan, LATCHED, callback_group=cb)
        n.create_subscription(String, "/sim/spawn", self.on_spawn, 10, callback_group=cb)
        self._spawned, self._seq = 0, 0

    def p(self, k):
        return self.node.get_parameter(k).value

    # ------------------------------------------------ 두산 서비스
    def _services(self, cb):
        from dsr_msgs2.srv import (Fkin, GetCurrentPosj, GetCurrentPosx, GetCurrentSolutionSpace, GetToolForce, Ikin, MoveJoint,
                                   MoveJointx, MoveLine, MoveStop)
        from robot_control.transforms import matrix_to_posx, posx_to_matrix
        w, ns = self.world, f"/{self.p('robot_ns')}/dsr_controller2/"

        def safe(fn):
            def wrapped(req, res):
                try:
                    out = fn(req, res)
                    res.success = out is not False
                except Exception as e:
                    self.node.get_logger().warn(f"두산 서비스 실패: {type(e).__name__}: {e}")
                    res.success = False
                return res
            return wrapped

        def posx(_q, r):
            r.task_pos_info = [Float64MultiArray(data=[*[float(v) for v in matrix_to_posx(w.call(w.tcp))], 2.0])]

        def posj(_q, r):
            r.pos = [float(v) for v in w.call(w.joints)]

        def sol(_q, r):
            r.sol_space = 2

        def movej(q, _r):
            w.call(w.move_joints, list(q.pos), q.vel)

        def movejx(q, _r):
            g = w.ik_best(posx_to_matrix(list(q.pos)), w.joints())
            if g is None:
                return False
            w.call(w.move_joints, g, q.vel)

        def movel(q, _r):
            return w.call(w.move_line, posx_to_matrix(list(q.pos)), q.vel[0])

        def ikin(q, r):
            g = w.ik_best(posx_to_matrix(list(q.pos)), w.joints())
            if g is None:
                return False
            r.conv_posj = [float(v) for v in g]

        def fkin(q, r):
            r.conv_posx = [float(v) for v in matrix_to_posx(w.fk(list(q.pos)))]

        def force(_q, r):
            r.tool_force = [0.0] * 6

        def stop(_q, _r):
            w.stop_flag.set()
        for typ, name, fn in ((GetCurrentPosx, "aux_control/get_current_posx", posx), (GetCurrentPosj, "aux_control/get_current_posj", posj),
                              (GetCurrentSolutionSpace, "aux_control/get_current_solution_space", sol),
                              (GetToolForce, "aux_control/get_tool_force", force), (MoveJoint, "motion/move_joint", movej),
                              (MoveJointx, "motion/move_jointx", movejx), (MoveLine, "motion/move_line", movel),
                              (Ikin, "motion/ikin", ikin), (Fkin, "motion/fkin", fkin), (MoveStop, "motion/move_stop", stop)):
            self.node.create_service(typ, ns + name, safe(fn), callback_group=cb)

    # ------------------------------------------------ 카메라 (물리 스레드에서 불림)
    def publish_frame(self):
        rgb, depth = self.world.render()
        stamp = self.node.get_clock().now().to_msg()
        w, h, f = CAMERA
        for pub, arr, enc in ((self.color, rgb, "rgb8"), (self.depth, depth, "16UC1")):
            m = Image(height=h, width=w, encoding=enc, is_bigendian=0, step=w * arr.itemsize * (3 if enc == "rgb8" else 1))
            m.header.stamp, m.header.frame_id = stamp, "camera_color_optical_frame"
            m.data = arr.tobytes()
            pub.publish(m)
        if self.labels.get_subscription_count():
            lab = self.world.labels()
            m = Image(height=h, width=w, encoding="mono8", is_bigendian=0, step=w)
            m.header.stamp, m.data = stamp, lab.tobytes()
            self.labels.publish(m)
        c = CameraInfo(height=h, width=w, k=[f, 0.0, w / 2, 0.0, f, h / 2, 0.0, 0.0, 1.0])
        c.header.stamp, c.header.frame_id = stamp, "camera_color_optical_frame"
        self.info.publish(c)
        j = JointState(name=[f"joint_{i}" for i in range(1, 7)], position=[float(v) for v in np.radians(self.world.joints())])
        j.header.stamp = stamp
        self.js.publish(j)
        self._seq += 1
        if self._seq % 5 == 0:
            self.publish_state()

    def publish_state(self):
        w, items = self.world, []
        for k in w.items:
            pos, r = w.item_pose(k)
            if pos[0] > 1500:
                continue
            row = {"key": k, "product_id": k.split("_")[0], "base_mm": [round(float(v), 1) for v in pos], "in_box": False,
                   "up_axis": "xyz"[int(np.abs(r[2]).argmax())], "tilt_deg": round(math.degrees(math.acos(min(1.0, float(np.abs(r[2]).max())))), 1)}
            if w.box_on and self.box_pose:
                (x, y, z), yaw, inner = self.box_pose
                d = pos - [x, y, z]
                b = [math.cos(yaw) * d[0] + math.sin(yaw) * d[1], -math.sin(yaw) * d[0] + math.cos(yaw) * d[1], d[2]]
                row["box_mm"] = [round(float(v), 1) for v in b]
                row["in_box"] = bool(0 < b[0] < inner[0] and 0 < b[1] < inner[1] and -5 < b[2] < inner[2])
            items.append(row)
        self.state.publish(String(data=json.dumps({"spawn": self._spawned, "box": w.box_on, "held": w.held(), "items": items,
                                                   "faults": w.faults.events, "settings": self.settings})))

    # ------------------------------------------------ 장면
    def on_plan(self, msg):
        if not msg.items:
            return
        self.world.plan_picks = [(it.pick_pose.pose.position.x * 1000, it.pick_pose.pose.position.y * 1000, it.product_id)
                                 for it in msg.items]                # 집기 도움이 집는 물건을 계획에서 고름 (2026-12-02)
        o, q, i = msg.box_pose.position, msg.box_pose.orientation, msg.box_inner_mm
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.box_pose = ((o.x * 1000, o.y * 1000, o.z * 1000), yaw, (i.x, i.y, i.z))
        self.world.call(self.world.put_box, msg.box_id, *self.world.faults.box([o.x, o.y, o.z], yaw))   # 고장 주입: 상자 자리 오차

    def on_spawn(self, msg):
        try:
            d = json.loads(msg.data or "{}")
            if d.get("remove"):                                # YOLO 가 못 본 물건만 치우기 (나머지 자리는 그대로)
                gone = self.world.call(self.world.remove, set(d["remove"]))
                self._spawned += 1
                self.node.get_logger().info(f"[시뮬] 작업대에서 치움 {gone}")
                self.world.call(self.publish_state)
                return
            poses = d.get("poses") or random_poses(self.world, d.get("items") or self.default_items(), d.get("seed"),
                                                   self.cfg["camera_scan"]["observe_posx"], self.cfg["vision"]["T_gripper2camera"])
            self.world.call(self.world.spawn, [tuple(p) for p in poses])
            self.world.faults.new_scene()
            self._spawned += 1
            self.node.get_logger().info(f"[시뮬] 물건 놓음 {poses}")
            self.world.call(self.publish_state)
        except Exception as e:
            self.node.get_logger().error(f"[시뮬] 물건 놓기 실패: {type(e).__name__}: {e}")

    def default_items(self):
        return {k: int(v) for k, v in (x.split(":") for x in self.p("items").split(",") if x)}


def main(args=None):
    rclpy.init(args=args)
    sim = SimNode()
    from robot_control.pack_server import GoalRunner, PackServer
    pack = rclpy.create_node("pack_server")                     # 계획이 dry_run 을 읽는 이름
    pack.declare_parameter("dry_run", False)
    cfg = sim.cfg
    cfg["gripper"]["grip_check_mode"] = "strict"
    cfg["finger_push"] = {"mode": "off", "short_mm": 0.0}
    log = pack.get_logger().info
    robot = SimRobot(sim.world, cfg, log)
    server = PackServer(pack, cfg, GoalRunner(cfg, robot, SimGripper(sim.world), None, log), robot)   # noqa: F841
    ex = MultiThreadedExecutor(num_threads=8)
    ex.add_node(sim.node)
    ex.add_node(pack)
    threading.Thread(target=ex.spin, daemon=True).start()

    def first():
        time.sleep(1.0)
        sim.on_spawn(String(data=json.dumps({"seed": int(sim.p("seed"))})))
        log("MuJoCo 가상 로봇 준비됨 (실제 로봇 아님). /pack 액션 서버 준비")
    threading.Thread(target=first, daemon=True).start()
    try:
        sim.world.run(view=bool(sim.p("view")))
    except KeyboardInterrupt:
        pass
    os._exit(0)                                                 # 화면 · GL 정리 중 멈추지 않게


if __name__ == "__main__":
    main()

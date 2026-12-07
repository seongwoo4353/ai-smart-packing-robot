"""pack_ros 노드 (S6 최소판): /order → 지휘(Conductor) → 두산 speedl → /alert.

지금 되는 것 (world:=mirror): 팔은 두산(에뮬레이터 · 실물)이 speedl 로 움직이고, 물건 · 손목 카메라 · 그리퍼는 가상(pack_sim).
  받음  /order (String JSON, order_id 만 씀 — 물건은 가상 상황 scenario 의 주문) · /voice/command (stop · cancel)
  보냄  /alert (기존 형식 {"kind","text","order_id","code"}) · /<ns>/dsr_controller2/speedl_stream
  읽음  /<ns>/dsr_controller2/aux_control/get_current_posx (50 Hz → 찍은 순간 자세 기록)
안전   armed:=false (기본) 이면 speedl 을 보내지 않음. 감시 0.1 s · 속도 상한 · 작업 공간 (robot_io.SpeedlGuard).
world:=real   실물: 손목 D435i 컬러 · 깊이 → 검출(robot_control.detector) → BASE 물건, 그리퍼 RG2 (robot_control.gripper),
              상품 · 상자 = packing_planner 시드, /order items 를 그대로 주문으로 (real.py). [실물 확인 전]

ros2 run pack_ros node --ros-args -p world:=mirror -p armed:=true -p dx:=450.0 -p dy:=-300.0
ros2 run pack_ros node --ros-args -p world:=real -p armed:=true -p model_path:=<.pth>
"""
from __future__ import annotations

import json
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from pack_core.orchestrator.conductor import Conductor, ConductorConfig

from .robot_io import GuardConfig, PoseBuffer, RosRobot, SpeedlGuard
from .ros_world import Cancelled, MirrorWorld, shifted


class PackNode(Node):
    def __init__(self):
        super().__init__("pack_ros")
        p = lambda k, v: self.declare_parameter(k, v).value  # noqa: E731
        self.ns = p("robot_ns", "/dsr01")
        self.armed = bool(p("armed", False))
        self.world = p("world", "mirror")
        self.scenario = p("scenario", "normal")
        self.dx, self.dy, self.table_z = float(p("dx", 450.0)), float(p("dy", -50.0)), float(p("table_z", 34.5))
        self.box_at = (float(p("box_x", 330.0)), float(p("box_y", 80.0)), float(p("box_yaw", 0.0)))  # 상자 원점 [확인 필요]
        self.pickup = tuple(float(v) for v in p("pickup", [450.0, 700.0, -300.0, 0.0]))  # 실물 물건 구역 x0 x1 y0 y1 [확인 필요]
        cb = ReentrantCallbackGroup()
        from dsr_msgs2.msg import SpeedlStream
        from dsr_msgs2.srv import GetCurrentPosx
        self._SpeedlStream = SpeedlStream
        self.speedl_pub = self.create_publisher(SpeedlStream, f"{self.ns}/dsr_controller2/speedl_stream", 10)
        self.posx_cli = self.create_client(GetCurrentPosx, f"{self.ns}/dsr_controller2/aux_control/get_current_posx",
                                           callback_group=cb)
        self.alert_pub = self.create_publisher(String, "/alert", 10)
        self.create_subscription(String, "/order", self.on_order, 10, callback_group=cb)
        self.create_subscription(String, "/voice/command", self.on_command, 10, callback_group=cb)
        self.poses = PoseBuffer()
        self.guard = SpeedlGuard(GuardConfig(box=(100.0, 900.0, -500.0, 500.0, self.table_z + 3.0, 700.0)),
                                 self._send, armed=self.armed)   # 바닥 = 작업대 + 3 mm (젤리 12 mm 집기 TCP ≈ 작업대 + 5)
        self.robot = RosRobot(self.poses, self.guard, gripper=None)
        if self.world == "real":
            self._setup_real(p("config", ""), p("model_path", ""))
        self.cancel = threading.Event()
        self.busy = threading.Lock()
        self._req = GetCurrentPosx.Request()
        self._pending = False
        self.create_timer(0.02, self._tick, callback_group=cb)
        self.get_logger().info(f"pack_ros 준비 (world={self.world}, scenario={self.scenario}, armed={self.armed}"
                               f"{'' if self.armed else ' → speedl 안 보냄 (dry_run)'})")

    # ------------------------------------------------------------ 실물 (world:=real)
    def _setup_real(self, config_path: str, model_path: str):
        import os

        from packing_planner.ontology import load_product_seed, seed_paths
        from robot_control.camera_scan import ScanConfig
        from robot_control.config import load_config
        from robot_control.detector import detect, load_model
        from robot_control.gripper import make_gripper
        from robot_control.robot import DoosanRobot, RobotSettings, create_dsr_node
        from robot_control.vision_refine import CameraIntrinsics, VisionConfig
        from robot_control.wrist_camera import color_to_bgr, image_to_array
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        from .real import RealObserver, boxes_from_seed, catalog_from_seed

        log = self.get_logger().info
        cfg = load_config(config_path or None)
        vcfg, scfg = VisionConfig.from_config(cfg), ScanConfig.from_config(cfg)
        self.products = load_product_seed(*seed_paths())
        self.catalog = catalog_from_seed(self.products)
        with open(seed_paths()[0], encoding="utf-8") as f:
            import json as _j
            self.boxes = boxes_from_seed(_j.load(f))
        self.table_z = vcfg.table_z_mm
        model = load_model(os.path.expanduser(model_path or cfg["camera_scan"]["model_path"]), log)
        self.observer = RealObserver(self.poses, lambda bgr: detect(model, bgr, scfg.conf_min), vcfg.tcp_to_camera,
                                     vcfg, scfg, dims_of=lambda n: self.catalog[n].dims if n in self.catalog else None)
        self.guard.cfg.box = (100.0, 900.0, -500.0, 500.0, self.table_z + 3.0, 700.0)
        self._color, self._ci, self._wh = None, None, None

        def on_info(m):
            self._ci, self._wh = CameraIntrinsics.from_k(m.k), (int(m.width), int(m.height))

        def on_color(m):
            self._color = m

        def on_depth(m):
            if self._color is not None and self._ci is not None:
                self.observer.on_frame(time.monotonic(), color_to_bgr(self._color), image_to_array(m), self._ci)

        v = cfg["vision"]
        self.create_subscription(CameraInfo, v["info_topic"], on_info, qos_profile_sensor_data)
        self.create_subscription(Image, cfg["camera_scan"]["color_topic"], on_color, qos_profile_sensor_data)
        self.create_subscription(Image, v["depth_topic"], on_depth, qos_profile_sensor_data)
        dsr_node = create_dsr_node("pack_ros_dsr", self.ns.strip("/"))
        gripper = make_gripper(cfg, DoosanRobot(dsr_node, RobotSettings.from_config(cfg), log).gripper_functions(), log)
        gripper.setup()
        self.robot.gripper = gripper
        log(f"실물 준비: 상품 {len(self.catalog)}종 · 상자 {[b.box_id for b in self.boxes]} · 작업대 {self.table_z} mm")

    def _real_world(self, order_json: str):
        from .observe import pack_intrinsics
        from .real import order_names
        from .ros_world import RosWorld
        if self._ci is None:
            raise RuntimeError("camera_info 를 아직 못 받음 (RealSense 가 켜져 있는지)")
        oid, names = order_names(order_json, self.products)
        fld = RosWorld(self.robot, self.observer, self.table_z, pack_intrinsics(self._ci, *self._wh), cancel=self.cancel)
        return fld, self.catalog, self.boxes, self.box_at, self.pickup, names

    # ------------------------------------------------------------ 로봇
    def _send(self, v, acc, t):
        self.speedl_pub.publish(self._SpeedlStream(vel=[float(x) for x in v], acc=[float(a) for a in acc], time=float(t)))

    def _tick(self):
        self.guard.tick()
        if self._pending or not self.posx_cli.service_is_ready():
            return
        self._pending = True
        t0 = time.monotonic()
        fut = self.posx_cli.call_async(self._req)

        def done(f, t0=t0):
            self._pending = False
            try:
                r = f.result()
                if r.success:
                    pos = list(r.task_pos_info[0].data)[:6]
                    self.poses.add((t0 + time.monotonic()) / 2.0, pos)    # 요청 · 응답 가운데 시각
            except Exception as e:      # 서비스 오류는 다음 틱에 다시
                self.get_logger().warn(f"get_current_posx 실패: {e}", throttle_duration_sec=5.0)
        fut.add_done_callback(done)

    # ------------------------------------------------------------ 주문
    def alert(self, order_id: str, code: str, text: str, kind: str):
        msg = {"kind": kind, "text": text, "order_id": order_id, "code": code}
        self.get_logger().info(f"/alert {msg}")
        self.alert_pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))

    def on_command(self, msg: String):
        if msg.data.strip().lower() in ("stop", "cancel", "정지", "취소"):
            self.cancel.set()
            self.guard.stop()
            self.get_logger().warn("정지 명령 → speedl 0, 주문 멈춤")

    def on_order(self, msg: String):
        try:
            oid = str(json.loads(msg.data).get("order_id", ""))
        except (json.JSONDecodeError, AttributeError):
            oid = ""
        if not self.busy.acquire(blocking=False):
            self.alert(oid, "ORDER_BUSY", "지금 다른 주문을 처리 중입니다.", "order_busy")
            return
        threading.Thread(target=self._run, args=(oid, msg.data), daemon=True).start()

    def _run(self, oid: str, order_json: str):
        try:
            if self.poses.latest() is None:
                raise RuntimeError("로봇 자세를 못 읽음 (두산 드라이버 · 에뮬레이터가 떠 있는지)")
            self.cancel.clear()
            self.guard.resume()
            if self.world == "real":
                fld, catalog, boxes, box_at, pickup, order = self._real_world(order_json)
            else:
                from pack_sim.scenarios import build
                sc = shifted(build(self.scenario), self.dx, self.dy, self.table_z, box_at=self.box_at)
                fld = MirrorWorld(sc.world, self.robot, cancel=self.cancel)
                catalog, boxes, box_at, pickup, order = sc.catalog, sc.boxes, sc.box_at, sc.pickup, sc.order
            c = Conductor(fld, catalog, boxes, box_at, ConductorConfig(pickup=pickup, t_max=600.0),
                          on_step=lambda s, d: self.get_logger().info(f"[{s}] {d}") if s != "skill" or d.get("seg") else None)
            r = c.run(order)
            self.guard.command([0.0, 0.0, 0.0, 0.0], 0.1)
            if r.success:
                self.alert(oid, "ORDER_DONE", f"주문 완료 ({len(r.placed)}개, {r.t:.0f}초)", "order_done")
            else:
                self.alert(oid, "PLAN_FAILED", f"주문 멈춤: {r.reason}", "plan_failed")
        except Cancelled:
            self.alert(oid, "ORDER_CANCELLED", "사용자 정지로 주문을 멈췄습니다.", "cancelled")
        except Exception as e:
            self.guard.stop()
            self.alert(oid, "PLAN_FAILED", f"{type(e).__name__}: {e}", "plan_failed")
        finally:
            self.busy.release()


def main():
    rclpy.init()
    node = PackNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.guard.stop()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

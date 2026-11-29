"""② 인지 노드 (2026-11-29 통합): 손목 RealSense + YOLO(v6) 로 작업대 물건을 찾아 /perception/objects 로 돌려준다.

  ros2 run perception perception_node                                   # 기본: 관찰 자세로 이동 후 촬영
  ros2 run perception perception_node --ros-args -p observe:=false      # 로봇을 움직이지 않음 (이미 관찰 자세일 때)
  ros2 service call /perception/objects packing_interfaces/srv/PerceptionObjects "{order_id: test}"

통신
  Server  : /perception/objects   packing_interfaces/srv/PerceptionObjects  (계획이 부름)
  Publish : /perception/inventory std_msgs/String (latched)  {"빼빼로": 1, ...} → 음성 노드 수량 확인
  Sub     : RealSense 컬러 · 깊이 · camera_info (robot.yaml vision · camera_scan 토픽, /camera/camera/...)
  Client  : 두산 /dsr01/dsr_controller2/motion/move_joint · move_jointx · aux_control/get_current_posx ·
            aux_control/get_current_solution_space

측정 계산은 제어 파트가 실물로 확인한 robot_control.camera_scan 을 그대로 쓴다 (11-28 실물: 오레오 · 빼빼로 인식, 작업대 높이 확인).
설정(관찰 자세 · Hand-Eye · z 보정 · 상품 크기 · YOLO 모델 경로)도 robot_control/config/robot.yaml 하나를 같이 읽는다.
YOLO(ultralytics)는 시스템 파이썬에 없으면 요청 때 실패 이유를 돌려준다 (pip install ultralytics, 모델 ~/yolo_models/v6/best.pt).
[확인 필요: 인지 · 제어] 실물에서 아직 실행하지 않았다.
"""
from __future__ import annotations

import datetime as dt
import json
import os
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from packing_interfaces.msg import SceneObject
from packing_interfaces.srv import PerceptionObjects

from perception.scene import inventory, scene_from_scan

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class PerceptionError(Exception):
    pass


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("perception")
        cb = ReentrantCallbackGroup()
        for name, value in (("config_path", ""), ("model_path", ""), ("robot_ns", "dsr01"), ("frame_id", "shelf"),
                            ("observe", True), ("home_posj", [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]),
                            ("move_vel", 30.0), ("move_acc", 30.0), ("move_timeout_s", 40.0),
                            ("frame_timeout_s", 5.0), ("publish_inventory", True), ("save_dir", "~/.ros/perception")):
            self.declare_parameter(name, value)
        from robot_control.config import load_config
        self.cfg = load_config(self.p("config_path") or None)
        if self.p("model_path"):
            self.cfg["camera_scan"]["model_path"] = self.p("model_path")
        self._lock = threading.Lock()
        self._msgs = {"color": (None, 0.0), "depth": (None, 0.0), "info": (None, 0.0)}
        v, s = self.cfg["vision"], self.cfg["camera_scan"]
        for key, typ, topic in (("color", Image, s["color_topic"]), ("depth", Image, v["depth_topic"]),
                                ("info", CameraInfo, v["info_topic"])):
            self.create_subscription(typ, topic, lambda m, k=key: self._store(k, m), qos_profile_sensor_data,
                                     callback_group=cb)
        self._topics = (s["color_topic"], v["depth_topic"], v["info_topic"])
        self.inv_pub = self.create_publisher(String, "/perception/inventory", LATCHED)
        self._dsr = self._make_dsr_clients(cb)
        self._model = None
        self.create_service(PerceptionObjects, "/perception/objects", self.on_objects, callback_group=cb)
        self.get_logger().info(f"perception 준비 (토픽 {self._topics}, 관찰 자세 이동 {self.p('observe')}, "
                               f"두산 서비스 {'있음' if self._dsr else '없음 (dsr_msgs2 없음)'})")

    def p(self, name):
        return self.get_parameter(name).value

    def _store(self, key, msg):
        self._msgs[key] = (msg, time.monotonic())

    # ------------------------------------------------------------------ 두산 서비스 (DSR_ROBOT2 대신 직접 호출)
    def _make_dsr_clients(self, cb):
        try:
            from dsr_msgs2.srv import GetCurrentPosx, GetCurrentSolutionSpace, MoveJoint, MoveJointx
        except ImportError:
            return None
        ns = "/" + self.p("robot_ns").strip("/") + "/dsr_controller2/"
        return {"posx": (GetCurrentPosx, self.create_client(GetCurrentPosx, ns + "aux_control/get_current_posx",
                                                            callback_group=cb)),
                "sol": (GetCurrentSolutionSpace, self.create_client(
                    GetCurrentSolutionSpace, ns + "aux_control/get_current_solution_space", callback_group=cb)),
                "movej": (MoveJoint, self.create_client(MoveJoint, ns + "motion/move_joint", callback_group=cb)),
                "movejx": (MoveJointx, self.create_client(MoveJointx, ns + "motion/move_jointx", callback_group=cb))}

    def _call(self, key, timeout_s, **fields):
        if not self._dsr:
            raise PerceptionError("두산 서비스 없음 (dsr_msgs2 · 로봇 bringup 확인)")
        typ, cli = self._dsr[key]
        if not cli.wait_for_service(timeout_sec=2.0):
            raise PerceptionError(f"두산 서비스 {cli.srv_name} 없음 (로봇 bringup 확인)")
        req = typ.Request()
        for k, val in fields.items():
            setattr(req, k, val)
        fut = cli.call_async(req)
        end = time.monotonic() + timeout_s
        while not fut.done():
            if time.monotonic() > end:
                raise PerceptionError(f"{cli.srv_name} {timeout_s:.0f}초 안에 응답 없음")
            time.sleep(0.02)
        res = fut.result()
        if res is None or not getattr(res, "success", False):
            raise PerceptionError(f"{cli.srv_name} 실패")
        return res

    def current_posx(self) -> list[float]:
        res = self._call("posx", 3.0, ref=0)
        if not res.task_pos_info:
            raise PerceptionError("get_current_posx 값 없음")
        return [float(v) for v in res.task_pos_info[0].data[:6]]

    def move_to_observe(self) -> None:
        """home(관절) → 관찰 자세 TCP (movejx). 제어 scan_runner.move_to_observe 와 같은 순서 · 같은 안전 검사."""
        from robot_control.dsr_safe import SafetyLimits, pose_problems
        target = [float(x) for x in self.cfg["camera_scan"]["observe_posx"]]
        problems = pose_problems(target, SafetyLimits.from_config(self.cfg))
        if problems:
            raise PerceptionError(f"관찰 자세 {target} 안전 검사: {problems[0][1]}")
        vel, acc, tmo = float(self.p("move_vel")), float(self.p("move_acc")), float(self.p("move_timeout_s"))
        self._call("movej", tmo, pos=[float(x) for x in self.p("home_posj")], vel=vel, acc=acc, time=0.0,
                   radius=0.0, mode=0, blend_type=0, sync_type=0)
        sol = int(self._call("sol", 3.0).sol_space)
        self._call("movejx", tmo, pos=target, vel=vel, acc=acc, time=0.0, radius=0.0, ref=0, mode=0,
                   blend_type=0, sol=sol, sync_type=0)

    # ------------------------------------------------------------------ 카메라
    def fresh_frame(self, after: float):
        """after 뒤에 받은 컬러 · 깊이 · 내부값 1 벌."""
        from robot_control.vision_refine import CameraIntrinsics
        from robot_control.wrist_camera import color_to_bgr, image_to_array
        end = time.monotonic() + float(self.p("frame_timeout_s"))
        while time.monotonic() < end:
            (c, tc), (d, td), (i, _) = self._msgs["color"], self._msgs["depth"], self._msgs["info"]
            if c is not None and d is not None and i is not None and tc >= after and td >= after:
                return color_to_bgr(c), image_to_array(d), CameraIntrinsics.from_k(i.k)
            time.sleep(0.02)
        raise PerceptionError(f"카메라 영상 없음 ({self.p('frame_timeout_s')}초, 토픽 {self._topics}) → RealSense 실행 확인")

    def model(self):
        if self._model is None:
            from robot_control.scan_runner import load_yolo
            self._model = load_yolo(self.cfg)
        return self._model

    def scan(self):
        """관찰 자세에서 '모든 물건이 화면 안 + N 장 연속 같은 목록' 장면을 찾아 잰다 (scan_runner 와 같은 규칙)."""
        from robot_control.camera_scan import (ScanConfig, detections_from_yolo, draw_scan, frame_ready,
                                               frame_signature, scan_items)
        from robot_control.vision_refine import VisionConfig, depth_to_mm
        s, scfg, vcfg = self.cfg["camera_scan"], ScanConfig.from_config(self.cfg), VisionConfig.from_config(self.cfg)
        model = self.model()
        if self.p("observe"):
            self.move_to_observe()
        settle = float(self.cfg["vision"].get("settle_s", 0.5))
        after = time.monotonic() + settle
        time.sleep(settle)
        tcp = self.current_posx()
        stable, last = 0, None
        for _ in range(int(s["max_frames"])):
            color, depth, intr = self.fresh_frame(after)
            after = time.monotonic()
            result = model(color, conf=scfg.conf_min, verbose=False)[0]
            dets = detections_from_yolo(result, color.shape, scfg.conf_min)
            ready = frame_ready(dets, color.shape, scfg.edge_margin_px)
            sig = frame_signature(dets)
            stable = stable + 1 if (ready and sig == last) else (1 if ready else 0)
            last = sig
            if stable >= scfg.stable_frames:
                scan = scan_items(dets, depth_to_mm(depth, vcfg.depth_unit_mm), intr, tcp, self.cfg)
                self._save(draw_scan(color, dets, scan))
                return scan, vcfg.table_z_mm
        raise PerceptionError(f"{s['max_frames']}장 안에 '모든 물건이 화면 안 · {scfg.stable_frames}장 연속 같음' 장면 없음")

    def _save(self, img) -> None:
        try:
            import cv2
            folder = os.path.expanduser(self.p("save_dir"))
            os.makedirs(folder, exist_ok=True)
            path = os.path.join(folder, f"{dt.datetime.now():%Y-%m-%d_%H%M%S}.jpg")
            cv2.imwrite(path, img)
            self.get_logger().info(f"인식 사진: {path}")
        except Exception as e:   # 사진 저장 실패해도 인식 결과는 돌려줌
            self.get_logger().warn(f"인식 사진 저장 실패: {e}")

    # ------------------------------------------------------------------ 서비스
    def on_objects(self, req, res):
        res.header.frame_id = self.p("frame_id")
        res.header.stamp = self.get_clock().now().to_msg()
        if not self._lock.acquire(timeout=1.0):
            res.success, res.message = False, "인식 중 (이전 요청 처리 중)"
            return res
        try:
            scan, table_z = self.scan()
            items = scene_from_scan(scan, table_z)
            for it in items:
                o = SceneObject()
                o.instance_id, o.class_name, o.product_id = f"{req.order_id or 'X'}-{it.instance_id}", it.class_name, it.product_id
                o.confidence, o.frame_id = float(it.confidence), self.p("frame_id")
                o.pose.position.x, o.pose.position.y, o.pose.position.z = it.position_m
                (o.pose.orientation.x, o.pose.orientation.y, o.pose.orientation.z, o.pose.orientation.w) = it.quat
                o.dimensions_m.x, o.dimensions_m.y, o.dimensions_m.z = it.dims_m
                res.objects.append(o)
            res.success = bool(items)
            res.message = f"{len(items)}개 인식" + (f", 제외 {len(scan.rejected)}개" if scan.rejected else "") \
                + ("" if items else " (작업대에 물건이 없거나 모두 제외됨)")
            for note in scan.notes + scan.rejected:
                self.get_logger().info(f"  {note}")
            if self.p("publish_inventory"):
                self.inv_pub.publish(String(data=json.dumps(inventory(items), ensure_ascii=False)))
        except Exception as e:      # VisionError · SafetyError · PerceptionError · YOLO 없음 등 → 실패 이유를 계획에
            res.success, res.message = False, f"{type(e).__name__}: {e}"
        finally:
            self._lock.release()
        text = f"/perception/objects {req.order_id or '-'} → {res.message}"
        # rclpy 는 한 호출 자리에서 로그 수준을 바꾸면 ValueError → 수준별로 다른 줄에서 부른다
        if res.success:
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)
        return res


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

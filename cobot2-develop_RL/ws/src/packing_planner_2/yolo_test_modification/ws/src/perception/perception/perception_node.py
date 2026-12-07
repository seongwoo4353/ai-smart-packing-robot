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
            /ontology/dict packing_interfaces/srv/OntologyDict (db_server) : 상품 크기 (요청마다)

측정 계산은 제어 파트가 실물로 확인한 robot_control.camera_scan 을 그대로 쓴다 (11-28 실물: 오레오 · 빼빼로 인식, 작업대 높이 확인).
설정(관찰 자세 · Hand-Eye · z 보정 · YOLO 모델 경로)은 robot_control/config/robot.yaml 을 같이 읽는다.
상품 크기는 DB(MongoDB Product, /ontology/dict) 값을 쓰고, DB 가 안 되거나 그 상품이 DB 에 없을 때만 robot.yaml items.size_mm
(2026-11-29 결정, 파라미터 db_sizes:=false 면 robot.yaml 만). 물건 자리 · 쥐는 힘은 DB 에 없어 robot.yaml 그대로.
YOLO(ultralytics)는 시스템 파이썬에 없으면 요청 때 실패 이유를 돌려준다 (pip install ultralytics, 모델 ~/yolo_models/v6/best.pt).
[확인 필요: 인지 · 제어] 실물에서 아직 실행하지 않았다.
"""
from __future__ import annotations

import datetime as dt
import json
import math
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
from std_srvs.srv import Trigger

from packing_interfaces.msg import PackingPlan, SceneObject
from packing_interfaces.srv import OntologyDict, PerceptionCheck, PerceptionObjects

from perception.scene import apply_item_sizes, db_item_sizes, edge_sides, frame_report, inventory, scene_from_scan

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def same_pose(now, target, tol_mm: float = 2.0, tol_deg: float = 1.0) -> bool:
    """아래를 보는 posx(B ≈ 180) 두 개가 같은지. B 180 에서는 A · C 가 따로 정해지지 않아 A − C 로 비교한다."""
    if any(abs(a - b) > tol_mm for a, b in zip(now[:3], target[:3])) or abs(abs(now[4]) - abs(target[4])) > tol_deg:
        return False
    d = ((now[3] - now[5]) - (target[3] - target[5]) + 180.0) % 360.0 - 180.0
    return abs(d) <= tol_deg


class PerceptionError(Exception):
    pass


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("perception")
        cb = ReentrantCallbackGroup()
        for name, value in (("config_path", ""), ("model_path", ""), ("detector_factory", ""), ("robot_ns", "dsr01"), ("frame_id", "shelf"),
                            ("observe", True),
                            # 상자 위 관찰 자세 posx (mm · deg). 비면 /perception/check 를 안 함 [확인 필요: 실물에서 자세 정하기]
                            ("box_observe_posx", [0.0]), ("box_observe_auto", False), ("reach_min_mm", 200.0), ("reach_max_mm", 715.0),   # auto: 상자 좌표로 자동 계산 (box_view.py)
                            ("home_posj", [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]),
                            ("move_vel", 30.0), ("move_acc", 30.0), ("move_timeout_s", 40.0),
                            ("frame_timeout_s", 5.0), ("publish_inventory", True), ("save_dir", "~/.ros/perception"),
                            ("publish_scene", True), ("scene_step_px", 3),
                            ("db_sizes", True), ("db_dict_service", "/ontology/dict"), ("db_timeout_s", 3.0)):
            self.declare_parameter(name, value)
        from robot_control.config import load_config
        self.cfg = load_config(self.p("config_path") or None)
        if self.p("model_path"):
            self.cfg["camera_scan"]["model_path"] = self.p("model_path")
        # robot.yaml 상품 크기 원본 (DB 가 안 될 때 되돌릴 값)
        self._yaml_items = {k: {"product_id": v.get("product_id", ""), "size_mm": list(v["size_mm"])}
                            for k, v in self.cfg["items"].items()}
        self._db_cli = self.create_client(OntologyDict, self.p("db_dict_service"), callback_group=cb)
        self._size_log = None
        self._lock = threading.Lock()
        self._msgs = {"color": (None, 0.0), "depth": (None, 0.0), "info": (None, 0.0)}
        v, s = self.cfg["vision"], self.cfg["camera_scan"]
        for key, typ, topic in (("color", Image, s["color_topic"]), ("depth", Image, v["depth_topic"]),
                                ("info", CameraInfo, v["info_topic"])):
            self.create_subscription(typ, topic, lambda m, k=key: self._store(k, m), qos_profile_sensor_data,
                                     callback_group=cb)
        self._topics = (s["color_topic"], v["depth_topic"], v["info_topic"])
        self.inv_pub = self.create_publisher(String, "/perception/inventory", LATCHED)
        # UI 3D 화면: 색 있는 포인트클라우드 + YOLO 3D 상자 + 2D 사진 (형식: perception/scene_msg.py)
        self.scene_pub = self.create_publisher(String, "/perception/scene", LATCHED)
        self._scene_seq = 0
        self._order_id = ""
        self._dsr = self._make_dsr_clients(cb)
        self._model = None
        self.create_service(PerceptionObjects, "/perception/objects", self.on_objects, callback_group=cb)
        # 적재 확인: 상자 보기 (2026-11-30 시험용). 놓을 자리는 계획 /plan/preview 에서 받는다
        self._plan = None
        self.create_subscription(PackingPlan, "/plan/preview", lambda m: setattr(self, "_plan", m), LATCHED,
                                 callback_group=cb)
        self.create_service(Trigger, "/perception/home", self.on_home, callback_group=cb)   # 실패한 에포크 뒤 home 으로
        self.create_service(PerceptionCheck, "/perception/check", self.on_check, callback_group=cb)
        self.get_logger().info(f"perception 준비 (토픽 {self._topics}, 관찰 자세 이동 {self.p('observe')}, "
                               f"두산 서비스 {'있음' if self._dsr else '없음 (dsr_msgs2 없음)'})")

    def p(self, name):
        return self.get_parameter(name).value

    def _store(self, key, msg):
        self._msgs[key] = (msg, time.monotonic())

    # ------------------------------------------------------------------ 두산 서비스 (DSR_ROBOT2 대신 직접 호출)
    def _make_dsr_clients(self, cb):
        try:
            from dsr_msgs2.srv import (Fkin, GetCurrentPosj, GetCurrentPosx, GetCurrentSolutionSpace, Ikin, MoveJoint,
                                       MoveJointx)
        except ImportError:
            return None
        ns = "/" + self.p("robot_ns").strip("/") + "/dsr_controller2/"
        return {"posx": (GetCurrentPosx, self.create_client(GetCurrentPosx, ns + "aux_control/get_current_posx",
                                                            callback_group=cb)),
                "sol": (GetCurrentSolutionSpace, self.create_client(
                    GetCurrentSolutionSpace, ns + "aux_control/get_current_solution_space", callback_group=cb)),
                "movej": (MoveJoint, self.create_client(MoveJoint, ns + "motion/move_joint", callback_group=cb)),
                "movejx": (MoveJointx, self.create_client(MoveJointx, ns + "motion/move_jointx", callback_group=cb)),
                "posj": (GetCurrentPosj, self.create_client(GetCurrentPosj, ns + "aux_control/get_current_posj",
                                                            callback_group=cb)),
                "ikin": (Ikin, self.create_client(Ikin, ns + "motion/ikin", callback_group=cb)),
                "fkin": (Fkin, self.create_client(Fkin, ns + "motion/fkin", callback_group=cb))}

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

    # ------------------------------------------------------------------ 상품 크기 (DB 우선)
    def refresh_sizes(self) -> None:
        """/ontology/dict 로 상품 크기를 받아 self.cfg items.size_mm 에 넣는다. 실패 · 없는 상품은 robot.yaml 값."""
        sizes, why = {}, ""
        if not self.p("db_sizes"):
            why = "db_sizes:=false"
        elif not self._db_cli.wait_for_service(timeout_sec=min(1.0, float(self.p("db_timeout_s")))):
            why = f"{self._db_cli.srv_name} 없음 (db_server 확인)"
        else:
            req = OntologyDict.Request()
            req.keys = sorted({v["product_id"] for v in self._yaml_items.values() if v["product_id"]})
            fut = self._db_cli.call_async(req)
            end = time.monotonic() + float(self.p("db_timeout_s"))
            while not fut.done() and time.monotonic() < end:
                time.sleep(0.02)
            res = fut.result() if fut.done() else None
            if res is None:
                why = f"{self._db_cli.srv_name} {self.p('db_timeout_s')}초 안에 응답 없음"
            elif not res.success and res.dict_json in ("", "{}"):
                why = f"DB 응답 실패: {res.message}"
            else:
                try:
                    sizes, missing = db_item_sizes(self._yaml_items, json.loads(res.dict_json or "{}"))
                    if missing:
                        why = f"DB 에 없음 {missing}"
                except ValueError as e:
                    why = f"DB 응답 JSON 오류: {e}"
        apply_item_sizes(self.cfg["items"], self._yaml_items, sizes)
        db = [k for k in self._yaml_items if k in sizes]
        line = (f"상품 크기: DB {len(db)}개 {db}"
                + (f", robot.yaml {len(self._yaml_items) - len(db)}개 ({why})" if len(db) < len(self._yaml_items) else ""))
        if line != self._size_log:        # 바뀔 때만 (요청마다 같은 줄 반복 안 함)
            self._size_log = line
            if len(db) == len(self._yaml_items):
                self.get_logger().info(line)
            else:
                self.get_logger().warn(line)

    def current_posx(self) -> list[float]:
        res = self._call("posx", 3.0, ref=0)
        if not res.task_pos_info:
            raise PerceptionError("get_current_posx 값 없음")
        return [float(v) for v in res.task_pos_info[0].data[:6]]

    def move_to_observe(self) -> None:
        self._move_to([float(x) for x in self.cfg["camera_scan"]["observe_posx"]])

    def _move_to(self, target: list[float]) -> None:
        """home(관절) → 관찰 자세 TCP (movejx). 제어 scan_runner.move_to_observe 와 같은 순서 · 같은 안전 검사."""
        from robot_control.dsr_safe import SafetyLimits, pose_problems
        problems = pose_problems(target, SafetyLimits.from_config(self.cfg))
        if problems:
            raise PerceptionError(f"관찰 자세 {target} 안전 검사: {problems[0][1]}")
        # 2026-11-30: 이미 그 자세면 움직이지 않음 (다시 인식할 때 home 을 거쳐 움직여 물건을 고치는 손과 부딪히지 않게)
        if same_pose(self.current_posx(), target):
            self.get_logger().info("이미 관찰 자세 → 움직이지 않고 촬영")
            return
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
            from .detector import load_detector
            self._model = load_detector(self.cfg, self.p("detector_factory"), self.p("model_path"))
        return self._model

    def _known_class(self, name: str) -> bool:
        from robot_control.perception_adapter import PerceptionConfig, PerceptionError, resolve_kind
        try:
            resolve_kind("", name, PerceptionConfig.from_config(self.cfg))
            return True
        except PerceptionError:
            return False

    def scan(self):
        """관찰 자세에서 '모든 물건이 화면 안 + N 장 연속 같은 목록' 장면을 찾아 잰다 (scan_runner 와 같은 규칙)."""
        from robot_control.camera_scan import (ScanConfig, draw_scan, frame_ready,
                                               frame_signature, scan_items)
        from robot_control.vision_refine import VisionConfig, depth_to_mm
        s, scfg, vcfg = self.cfg["camera_scan"], ScanConfig.from_config(self.cfg), VisionConfig.from_config(self.cfg)
        detect = self.model()
        ignored = set()
        if self.p("observe"):
            self.move_to_observe()
        settle = float(self.cfg["vision"].get("settle_s", 0.5))
        after = time.monotonic() + settle
        time.sleep(settle)
        tcp = self.current_posx()
        stable, last = 0, None
        last_frame = None          # 실패 때 남길 마지막 장면 (color, dets)
        ready_count, best_run = 0, 0
        for _ in range(int(s["max_frames"])):
            color, depth, intr = self.fresh_frame(after)
            after = time.monotonic()
            dets = detect(color, scfg.conf_min)
            # 제어 · DB 에 없는 물건은 장면 판단에서 뺀다 (가장자리에 걸려 인식 전체가 멈추지 않게, 2026-11-30)
            known = [d for d in dets if self._known_class(d.class_name)]
            ignored |= {d.class_name for d in dets} - {d.class_name for d in known}
            dets = known
            ready = frame_ready(dets, color.shape, scfg.edge_margin_px)
            sig = frame_signature(dets)
            stable = stable + 1 if (ready and sig == last) else (1 if ready else 0)
            last = sig
            last_frame = (color, dets, depth, intr)
            ready_count += int(ready)
            best_run = max(best_run, stable)
            if stable >= scfg.stable_frames:
                if ignored:
                    self.get_logger().warn(f"제어가 다루지 않는 물건은 무시: {sorted(ignored)} (그리퍼가 부딪히지 않게 치워 주세요)")
                depth_mm = depth_to_mm(depth, vcfg.depth_unit_mm)
                scan = scan_items(dets, depth_mm, intr, tcp, self.cfg)
                view = self.draw_reach(draw_scan(color, dets, scan), intr, tcp, vcfg)
                self._save(view)
                self.publish_scene(scan, color, depth_mm, intr, tcp, vcfg, view)
                return scan, vcfg.table_z_mm
        detail = ""
        if last_frame is not None:
            color, dets, depth, intr = last_frame
            detail = (f" | 마지막 장면: {frame_report(dets, color.shape, scfg.edge_margin_px)}"
                      f" | 다 보인 장면 {ready_count}/{s['max_frames']}장, 최장 연속 {best_run}장")
            if not dets:                         # "0개" 가 정말 빈 작업대인지 깊이로 확인 (2026-12-01)
                from perception.table_view import table_clear
                from robot_control.vision_refine import depth_to_base_points
                detail += " | " + table_clear(depth_to_base_points(depth_to_mm(depth, vcfg.depth_unit_mm), intr, tcp, vcfg),
                                              vcfg.table_z_mm)[1]
            self._save(self.draw_reach(self.draw_fail(color, dets, scfg.edge_margin_px), intr, tcp, vcfg), tag="실패")
        raise PerceptionError(f"{s['max_frames']}장 안에 '모든 물건이 화면 안 · {scfg.stable_frames}장 연속 같음' 장면 없음"
                              + detail)

    def draw_reach(self, view, intr, tcp, vcfg):
        """물건을 놓을 수 있는 범위(로봇에서 가까운 원 ~ 먼 원)를 화면에 그린다."""
        try:
            import cv2

            from perception.table_view import REACH_MARGIN_MM, reach_lines
            from robot_control.transforms import posx_to_matrix
            lo, hi = float(self.p("reach_min_mm")) + REACH_MARGIN_MM, float(self.p("reach_max_mm")) - REACH_MARGIN_MM
            for line in reach_lines(intr, posx_to_matrix(tcp) @ vcfg.tcp_to_camera, vcfg.table_z_mm, lo, hi,
                                    (view.shape[1], view.shape[0])):
                cv2.polylines(view, [line.reshape(-1, 1, 2)], False, (255, 0, 255), 2)
            cv2.putText(view, f"PLACE ITEMS INSIDE MAGENTA ({lo:.0f}-{hi:.0f} mm)", (10, view.shape[0] - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
        except Exception as e:                   # 그리기 실패해도 인식은 계속
            self.get_logger().warn(f"놓을 범위 못 그림: {type(e).__name__}: {e}")
        return view

    @staticmethod
    def draw_fail(color, dets, margin_px):
        """실패 장면: 다 보인 물건 = 초록, 가장자리에 걸린 물건 = 빨강 + 걸린 쪽, 허용 가장자리 = 노란 선."""
        import cv2
        view = color.copy()
        h, w = view.shape[:2]
        cv2.rectangle(view, (margin_px, margin_px), (w - margin_px, h - margin_px), (0, 255, 255), 1)
        for d in dets:
            sides = edge_sides(d.bbox, view.shape, margin_px)
            c = (0, 0, 255) if sides else (0, 200, 0)
            x1, y1, x2, y2 = (int(v) for v in d.bbox)
            cv2.rectangle(view, (x1, y1), (x2, y2), c, 2)
            label = f"{d.class_name} {d.confidence:.2f}" + (" EDGE:" + ",".join(
                {"왼쪽": "L", "오른쪽": "R", "위": "T", "아래": "B"}[x] for x in sides) if sides else "")
            cv2.putText(view, label, (x1, max(15, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2)
        if not dets:
            cv2.putText(view, "NO DETECTION", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        return view

    def publish_scene(self, scan, color, depth_mm, intr, tcp, vcfg, view) -> None:
        """/perception/scene (latched). 실패해도 인식 결과는 돌려준다."""
        if not self.p("publish_scene"):
            return
        try:
            from perception.scene_msg import colored_points, encode_scene, jpg_bytes, objects_from_scan
            pts, rgb = colored_points(depth_mm, color, intr, tcp, vcfg, step=int(self.p("scene_step_px")))
            self._scene_seq += 1
            self.scene_pub.publish(String(data=encode_scene(
                pts, rgb, objects_from_scan(scan, vcfg.table_z_mm), seq=self._scene_seq,
                table_z_mm=vcfg.table_z_mm, source="camera", order_id=self._order_id, image_jpg=jpg_bytes(view))))
        except Exception as e:
            self.get_logger().warn(f"/perception/scene 못 보냄: {type(e).__name__}: {e}")

    def _save(self, img, tag: str = "") -> None:
        try:
            import cv2
            folder = os.path.expanduser(self.p("save_dir"))
            os.makedirs(folder, exist_ok=True)
            path = os.path.join(folder, f"{dt.datetime.now():%Y-%m-%d_%H%M%S}{'_' + tag if tag else ''}.jpg")
            cv2.imwrite(path, img)
            self.get_logger().info(f"인식 사진{'(' + tag + ')' if tag else ''}: {path}")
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
            self._order_id = req.order_id
            self.refresh_sizes()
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
            lying = getattr(scan, "lying", None) or []
            res.message = f"{len(items)}개 인식" + (f", 제외 {len(scan.rejected)}개" if scan.rejected else "") \
                + (f" (누움: {','.join(lying)})" if lying else "") \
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


    def _save_box_view(self, plan, item, pts, origin, yaw, ok, tcp) -> str:
        """상자 안을 5 mm 격자 높이로 저장 (평평함 · 바닥 채움 · 3D 비교용). 실패해도 확인 결과는 돌려준다."""
        try:
            import numpy as np

            from perception.box_check import CELL_MM, box_grid, flat_check
            c, s, b = item.placement_min_corner_mm, item.placed_size_mm, plan.box_inner_mm
            grid = box_grid(pts, origin, yaw, (b.x, b.y, b.z))
            flat, info = flat_check(pts, origin, yaw, (c.x, c.y, c.z), (s.x, s.y, s.z))
            folder = os.path.expanduser(self.p("save_dir"))
            os.makedirs(folder, exist_ok=True)
            path = os.path.join(folder, f"box_{plan.order_id}_{item.instance_id}.json".replace("/", "-"))
            with open(path + ".tmp", "w", encoding="utf-8") as f:
                json.dump({"order_id": plan.order_id, "instance_id": item.instance_id, "box_id": plan.box_id,
                           "inner_mm": [b.x, b.y, b.z], "cell_mm": CELL_MM, "present": ok, "flat": flat, "flat_info": info,
                           "tcp": list(tcp), "height_mm": [[None if np.isnan(v) else round(float(v), 1) for v in row] for row in grid]},
                          f, ensure_ascii=False)
            os.replace(path + ".tmp", path)
            self.get_logger().info(f"상자 격자 저장 {path} (평평함 {flat} {info})")
            return path
        except Exception as e:
            self.get_logger().warn(f"상자 격자 저장 실패: {type(e).__name__}: {e}")
            return ""

    def _move_j(self, posj: list[float]) -> None:
        self._call("movej", float(self.p("move_timeout_s")), pos=[float(x) for x in posj], vel=float(self.p("move_vel")),
                   acc=float(self.p("move_acc")), time=0.0, radius=0.0, mode=0, blend_type=0, sync_type=0)

    def _move_to_box(self, plan, vcfg) -> list[float]:
        """관찰 자세 → 계산한 상자 촬영 자세 (관절 이동, 중간 높이 검사). 돌아갈 관절각을 돌려준다."""
        from perception.box_view import choose_joint_goal, view_poses
        from robot_control.dsr_safe import SafetyLimits, ik_round_trip_ok
        self.move_to_observe()
        if not same_pose(self.current_posx(), self.cfg["camera_scan"]["observe_posx"], tol_mm=3.0):
            raise PerceptionError("관찰 자세가 아님 → 상자 위로 가지 않음")
        color, _depth, intr = self.fresh_frame(0.0)
        o, q, b = plan.box_pose.position, plan.box_pose.orientation, plan.box_inner_mm
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        poses, why = view_poses((o.x * 1000, o.y * 1000, o.z * 1000), yaw, (b.x, b.y, b.z), vcfg,
                                SafetyLimits.from_config(self.cfg), intr, (color.shape[1], color.shape[0]))
        if not poses:
            raise PerceptionError(f"상자 {plan.box_id} 촬영 자세를 계산하지 못함: {why}")
        start = [float(v) for v in self._call("posj", 3.0).pos]
        sol = int(self._call("sol", 3.0).sol_space)

        def ikin(x):
            try:
                return [float(v) for v in self._call("ikin", 3.0, pos=[float(v) for v in x], sol_space=sol, ref=0).conv_posj]
            except PerceptionError:
                return None

        def fkin(j):
            return [float(v) for v in self._call("fkin", 3.0, pos=[float(v) for v in j], ref=0).conv_posx]
        view, goal = choose_joint_goal(poses, start, o.z * 1000 + b.z, ikin, fkin, ik_round_trip_ok)
        if view is None:
            raise PerceptionError(f"상자 {plan.box_id} 촬영 자세로 못 감: {goal}")
        self.get_logger().info(f"상자 {plan.box_id} 촬영 자세 (자동): {view.posx}, 관절 {[round(g, 1) for g in goal]}, "
                               f"카메라~바닥 {view.camera_to_floor_mm} mm")
        self._move_j(goal)
        if not same_pose(self.current_posx(), view.posx, tol_mm=3.0):
            self._move_j(start)
            raise PerceptionError(f"상자 촬영 자세에 도착하지 않음 (목표 {view.posx})")
        return start

    def on_home(self, _req, res):
        """관찰 자세에 있을 때만 home 으로 (다른 자세에서는 걸릴 수 있어 움직이지 않음)."""
        if not self._lock.acquire(timeout=1.0):
            res.success, res.message = False, "인식 중"
            return res
        try:
            if not same_pose(self.current_posx(), self.cfg["camera_scan"]["observe_posx"], tol_mm=5.0):
                res.success, res.message = False, "관찰 자세가 아니라 움직이지 않음"
            else:
                self._move_j(self.p("home_posj"))
                res.success, res.message = True, "home"
        except Exception as e:
            res.success, res.message = False, f"{type(e).__name__}: {e}"
        finally:
            self._lock.release()
        return res

    def on_check(self, req, res):
        """/perception/check placed: 상자 위로 가서 req.instance_id 의 놓을 자리에 물건이 있는지 본다."""
        res.success = res.passed = False
        if not self._lock.acquire(timeout=1.0):
            res.message = "인식 중 (이전 요청 처리 중)"
            return res
        try:
            from perception.box_check import check_placed
            from robot_control.vision_refine import VisionConfig, depth_to_base_points, depth_to_mm
            pose = [float(v) for v in self.p("box_observe_posx")]
            if req.check_type != "placed":
                raise PerceptionError(f"check_type {req.check_type!r} 는 아직 못 함 (placed 만)")
            auto = bool(self.p("box_observe_auto"))
            if len(pose) != 6 and not auto:
                raise PerceptionError("상자 관찰 자세(box_observe_posx) 없음")
            plan = self._plan
            item = next((i for i in plan.items if i.instance_id == req.instance_id), None) if plan else None
            if item is None or plan.order_id != req.order_id:
                raise PerceptionError(f"/plan/preview 에 {req.instance_id} 없음")
            vcfg = VisionConfig.from_config(self.cfg)
            back = self._move_to_box(plan, vcfg) if auto else self._move_to(pose)
            try:
                settle = float(self.cfg["vision"].get("settle_s", 0.5))
                after = time.monotonic() + settle
                time.sleep(settle)
                tcp = self.current_posx()
                color, depth, intr = self.fresh_frame(after)
            finally:
                if back:                                 # 검사한 길 그대로 관찰 자세로 되돌아감
                    self._move_j(back)
            self._save(color, tag="상자")
            pts = depth_to_base_points(depth_to_mm(depth, vcfg.depth_unit_mm), intr, tcp, vcfg)
            o, q = plan.box_pose.position, plan.box_pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            c, s = item.placement_min_corner_mm, item.placed_size_mm
            ok, res.message = check_placed(pts, (o.x * 1000, o.y * 1000, o.z * 1000), yaw, (c.x, c.y, c.z), (s.x, s.y, s.z))
            res.success, res.passed = ok is not None, bool(ok)
            res.image_path = self._save_box_view(plan, item, pts, (o.x * 1000, o.y * 1000, o.z * 1000), yaw, ok, tcp)
        except Exception as e:
            res.message = f"{type(e).__name__}: {e}"
        finally:
            self._lock.release()
        self.get_logger().info(f"/perception/check {req.instance_id} → 있음 {res.passed} ({res.message})")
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

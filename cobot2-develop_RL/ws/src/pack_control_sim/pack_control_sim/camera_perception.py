"""시험용 인지: 제어 파트 카메라 스캔으로 /perception/objects 를 준다 (2026-11-29, 계획 파트).

시연 시작 = 주문이 오면 계획이 /perception/objects 를 부름 → 이 노드가
  관찰 자세로 이동 → 손목 RealSense + YOLO 로 작업대 물건 찾기 (robot_control scan_runner.scan_with_camera)
  → home 으로 복귀 → 물건 목록(SceneObject)을 계획에 돌려줌
계획은 이 위치로 상자 · 배치를 정하고 확인 팝업 → /pack (제어) 으로 이어진다. 재계획 때도 다시 스캔한다.

robot_control 코드는 바꾸지 않고 불러 쓴다 (robot.yaml camera_scan · vision · table · items).
YOLO(ultralytics)는 ~/.venvs/yolo 에만 있어서 그 파이썬으로 실행해야 한다 (launch 가 prefix 로 붙임).

  ~/.venvs/yolo/bin/python -m pack_control_sim.camera_perception --ros-args -p show:=true

파라미터
  frame_id(shelf)   응답 좌표계 이름 (계획 plan_frame 과 같게, 선반 = 로봇 베이스)
  show(true)        OpenCV 창으로 YOLO 결과 보기   rviz(true) /robot_control/scan_* 마커
  go_home(true)     스캔 뒤 home 으로 (false 면 관찰 자세에 그대로)
  scan_pose(config) config = robot.yaml 관찰 자세로 이동 / current = 지금 자세에서 찍음 (안 움직임)
  model_path('')    YOLO 모델 (.pt). '' 이면 robot.yaml camera_scan.model_path. 2026-11-29 인지 최신 = train_v8
"""
from __future__ import annotations

import math


def db_id_map(cfg: dict) -> dict[str, str]:
    """robot.yaml perception.product_aliases 의 'P00x: 제어 product_id' → {제어 product_id: P00x}."""
    aliases = (cfg.get("perception") or {}).get("product_aliases") or {}
    return {str(v): str(k) for k, v in aliases.items() if str(k).upper().startswith("P") and str(k)[1:].isdigit()}


def items_to_objects(items, cfg: dict, frame_id: str = "shelf") -> list[dict]:
    """robot_control ItemSpec 목록 → SceneObject 값 (dict). 위치 m, 물체 중심 높이 = 작업대 + 높이 / 2.

    ItemSpec: size_mm = (긴 변, 짧은 변, 높이), center_mm = 바닥면 중심 (BASE), yaw_deg = 긴 변 방향.
    product_id 는 DB ID(P001 …)로, class_name 은 제어 이름(pepero_almond …)으로 넣는다."""
    table = float(cfg["table"]["z_mm"])
    ids = db_id_map(cfg)
    out = []
    for k, it in enumerate(items):
        L, W, H = (float(v) for v in it.size_mm)
        yaw = math.radians(float(it.yaw_deg))
        out.append({
            "instance_id": f"CAM-{k + 1}-{it.kind or it.product_id}",
            "product_id": ids.get(it.product_id, ""),
            "class_name": it.product_id,
            "confidence": 0.9,
            "frame_id": frame_id,
            "xyz_m": (it.center_mm[0] / 1000.0, it.center_mm[1] / 1000.0, (table + H / 2.0) / 1000.0),
            "quat": (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)),
            "dims_m": (L / 1000.0, W / 1000.0, H / 1000.0),
        })
    return out


def _to_msg(d: dict):
    from packing_interfaces.msg import SceneObject
    o = SceneObject()
    o.instance_id, o.product_id, o.class_name = d["instance_id"], d["product_id"], d["class_name"]
    o.confidence, o.frame_id = float(d["confidence"]), d["frame_id"]
    o.pose.position.x, o.pose.position.y, o.pose.position.z = d["xyz_m"]
    (o.pose.orientation.x, o.pose.orientation.y, o.pose.orientation.z, o.pose.orientation.w) = d["quat"]
    o.dimensions_m.x, o.dimensions_m.y, o.dimensions_m.z = d["dims_m"]
    return o


def main(args=None) -> None:
    import threading

    import rclpy
    from rclpy.executors import MultiThreadedExecutor

    from packing_interfaces.srv import PerceptionObjects
    from robot_control.config import load_config
    from robot_control.pick_test import as_switch, declare_params, make_robot
    from robot_control.robot import create_dsr_node, setup_dr_init
    from robot_control.scan_runner import scan_with_camera

    cfg = load_config()
    robot_id = cfg["robot"]["id"]
    setup_dr_init(robot_id, cfg["robot"]["model"])
    rclpy.init(args=args)
    # 두산 · 카메라 노드는 스캔이 스스로 spin 하므로 executor 에 넣지 않는다. 서비스는 따로 노드에서 받는다.
    dsr_node = create_dsr_node("camera_perception_dsr", robot_id)
    node = rclpy.create_node("camera_perception")
    log = node.get_logger().info
    declare_params(node, (("frame_id", "shelf"), ("show", True), ("rviz", True), ("go_home", True),
                          ("scan_pose", "config"), ("model_path", "")))
    p = lambda n: node.get_parameter(n).value  # noqa: E731
    if p("model_path"):
        import os
        cfg["camera_scan"]["model_path"] = os.path.expanduser(str(p("model_path")))
    log(f"YOLO 모델: {cfg['camera_scan']['model_path']}")
    lock = threading.Lock()
    robot_box = {}

    def on_request(req, res):
        with lock:                                   # 스캔은 한 번에 하나
            try:
                if "robot" not in robot_box:
                    robot_box["robot"] = make_robot(cfg, dsr_node, log)
                robot = robot_box["robot"]
                move = p("scan_pose") != "current"
                log(f"[{req.order_id or '-'}] 카메라 스캔 시작 ({'관찰 자세로 이동' if move else '지금 자세'})")
                scan = scan_with_camera(cfg, dsr_node, robot, log, go_to_observe=move,
                                        show=as_switch(p("show")) is not False,
                                        rviz=as_switch(p("rviz")) is not False, wait_key=False)
                if move and as_switch(p("go_home")) is not False:
                    robot.move_home()
                objs = items_to_objects(scan.items, cfg, p("frame_id"))
                res.objects = [_to_msg(d) for d in objs]
                res.header.frame_id = p("frame_id")
                res.header.stamp = node.get_clock().now().to_msg()
                res.success = bool(objs)
                names = [f"{d['product_id'] or d['class_name']}" for d in objs]
                res.message = (f"카메라 스캔: {len(objs)}개 {names}" + (f", 제외 {scan.rejected}" if scan.rejected else "")
                               if objs else f"카메라로 찾은 물건 없음 (제외 {scan.rejected})")
            except Exception as e:                  # 스캔 실패 → 계획은 PERCEPTION_FAILED 알림
                res.success, res.message = False, f"카메라 스캔 실패: {type(e).__name__}: {e}"
            (log if res.success else node.get_logger().error)(res.message)
            return res

    node.create_service(PerceptionObjects, "/perception/objects", on_request)
    log("camera_perception 준비: 주문이 오면 관찰 자세에서 손목 카메라로 작업대를 스캔합니다")
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        dsr_node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

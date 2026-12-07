"""두산 M0609 + ROS 2 로 계획 → /pack → 로봇 동작까지 한 번에 시험 (2026-11-28, 계획 파트).

  # 1) 가상 로봇 (두산 에뮬레이터, 도커 이미지 doosanrobot/dsr_emulator:3.0.1 필요)
  ros2 launch pack_control_sim robot_test.launch.py
  # 2) 실제 로봇 — 물건 없이 경로만 (그리퍼 기록만, 느리게)
  ros2 launch pack_control_sim robot_test.launch.py mode:=real host:=192.168.1.100 vel:=30 acc:=30
  # 3) 실제 로봇 + RG2 그리퍼 실제 동작
  ros2 launch pack_control_sim robot_test.launch.py mode:=real host:=192.168.1.100 vel:=30 acc:=30 gripper:=onrobot
  # 4) 제어 파트 /pack 서버(robot_control pack_server)로 — 가상 로봇에서 실제로 움직임
  ros2 launch pack_control_sim robot_test.launch.py control:=robot dry_run:=false tcp:=none
  # 주문 보내기 (다른 터미널, 같은 ROS_DOMAIN_ID)
  ros2 run pack_control_sim send_order --items 빼빼로:1 마이쮸:1 --box ""

띄우는 것
  robot:=true   dsr_bringup2 dsr_bringup2_rviz.launch.py (mode, host, model:=m0609) — 두산 워크스페이스(~/cobot2_ws) 를 source 해야 함
  /pack 서버       control:=sim (기본) → pack_sim_server backend:=dsr (계획 참고 구현, 세우기 · 밀어 놓기 · 도구 밀기 포함)
                   control:=robot      → robot_control pack_server (제어 파트 코드, robot.yaml 설정)
                     db_boxes(false) — 11-29 develop: robot.yaml 에 B001 이 들어가 기본은 원래 pack_server.
                       true 면 robot.yaml 에 없는 상자를 DB corners 로 더해서 띄움 (시험용,
                       pack_control_sim control_pack_server. robot_control 파일은 안 바꿈). false 면 원래 pack_server
                     dry_run(false) — 기본은 실제로 움직임. dry_run:=true 면 움직이지 않고 계획 확인 결과만
                     그리퍼: gripper(auto) — 실제 로봇이면 modbus(RG2 실제 동작), 가상이면 virtual. gripper:=log 면 기록만
                     tcp('') — 에뮬레이터는 tcp:=none (set_tcp 건너뜀), place_force · vision('' = robot.yaml)
  planner          planner.yaml + box_x · box_y · box_z (상자 내부 바닥 최소 꼭짓점, 로봇 베이스 m)
  fake_perception  perception:=fake (기본) — 실제 인지 노드가 없어서 4종 1개씩 정해진 자리에 있다고 봄
                   perception:=mongo — 대신 MongoDB 의 최근 인식 결과(observe_pick.py 가 저장)를 계획이 직접 읽음
  perception_node  perception:=real — 정식 인지 노드 (perception 패키지, develop #39). 관찰 자세 → RealSense + YOLO
  camera_perception perception:=camera — (시험용, 11-29 실물 확인) 주문이 오면 로봇이 관찰 자세로 가서 손목 RealSense + YOLO 로 작업대를 스캔
                   (제어 파트 robot_control 스캔 코드, robot.yaml camera_scan). yolo_python 으로 실행
                   realsense(true) — RealSense 드라이버(realsense2_camera rs_launch, align_depth)도 같이 띄움

인자: mode(virtual|real) host(127.0.0.1) robot(true) vel(60) acc(60) pause(0, 물건마다 쉬는 초)
      gripper(auto|log|onrobot, auto = real 이면 onrobot · virtual 이면 log) gripper_ip(192.168.1.1) force(10 N)
      box_x · box_y · box_z (기본 비움) — 비우면 상자마다 DB Box.corners 자리. 넣으면 모든 상자를 그 자리(m)에
      table_check(error|warn|off) — 시작 시 물건이 판 안 · 서로 안 겹침 · 상자 놓는 자리 밖인지
      confirm(true) — 계획 뒤 RViz(상자 · 자리 · 물건) + 확인 팝업 "작업을 수행하시겠습니까?" 네 / 아니오 후 시작
        popup(true) — false 면 팝업 없이: ros2 service call /plan/confirm packing_interfaces/srv/PlanConfirm "{order_id: '…', confirm: true}"
      box_auto(true) — false 면 계획이 상자를 고르지 않고 주문 상자 사용 (send_order --box small | medium | large)
      tcp('') tool(Tool Weight) — 실제 로봇에서 TP 에 등록된 TCP(빈 값 = GripperDA_v1) · 공구 무게 이름. none 이면 TP 설정 그대로
      control(sim|robot) dry_run(true) tcp('') place_force('') vision('') — 위 /pack 서버 참고
      box_transfer(false) — CV 가 상자를 보면 로봇이 테이프 자리(DB corners)로 옮김, per_item(true) — 물건을 하나씩 /pack
      db_source(mongo|seed|service) perception(fake|mongo|none|camera|real) realsense(true) yolo_python show(true)
      model_path(~/yolo_models/v8/best.pt) — YOLO 모델 (인지 최신 train_v8, 2026-11-29 develop #41)
        perception:=mongo  → 인지 시험 스크립트(observe_pick.py --observe)가 MongoDB 에 저장한 최근 인식 결과로 계획
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _truthy(v: str) -> bool:
    return str(v).lower() in ("true", "1", "yes", "on")


def _setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in (
        "mode", "host", "robot", "vel", "acc", "pause", "gripper", "gripper_ip", "force",
        "box_x", "box_y", "box_z", "db_source", "perception", "table_check", "confirm", "popup", "box_transfer", "per_item",
        "control", "dry_run", "tcp", "place_force", "vision", "db_boxes", "box_auto", "realsense", "yolo_python", "show", "tool", "model_path")}
    grip = a["gripper"] if a["gripper"] != "auto" else ("onrobot" if a["mode"] == "real" else "log")
    perc = {"true": "fake", "false": "none"}.get(a["perception"].lower(), a["perception"].lower())
    if perc not in ("fake", "mongo", "none", "camera", "real"):
        raise RuntimeError(f"perception 은 fake | mongo | none | camera | real: {a['perception']}")
    if a["control"] not in ("sim", "robot"):
        raise RuntimeError(f"control 은 sim | robot: {a['control']}")
    if a["mode"] not in ("virtual", "real"):
        raise RuntimeError(f"mode 는 virtual 또는 real: {a['mode']}")
    actions = [LogInfo(msg=f"[robot_test] control={a['control']} mode={a['mode']} host={a['host']} vel={a['vel']} gripper={grip} "
                           + (f"box=({a['box_x']}, {a['box_y']}, {a['box_z']})" if a["box_x"] else "box=DB corners"))]
    if a["mode"] == "real":
        actions.append(LogInfo(msg="[robot_test] 실제 로봇: 비상정지 스위치 옆에 사람, 작업 영역 비우기, 처음엔 물건 없이 느리게"))

    if _truthy(a["robot"]):
        try:
            launch_py = os.path.join(get_package_share_directory("dsr_bringup2"), "launch", "dsr_bringup2_rviz.launch.py")
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(launch_py),
                launch_arguments={"mode": a["mode"], "host": a["host"], "model": "m0609", "name": "dsr01"}.items()))
        except PackageNotFoundError:
            actions.append(LogInfo(msg="[robot_test] dsr_bringup2 없음 → source ~/cobot2_ws/install/setup.bash 후 다시"))

    if a["control"] == "robot":
        # 제어 파트 /pack 서버 (2026-11-29 develop #34). 계획은 세우기 · 밀어 놓기 · 도구 밀기 정보도 그대로 보내고,
        # 제어가 그 동작을 맞춰 움직인다 (아직 없는 동작은 제어가 UNSUPPORTED → 계획은 retry_max 까지 재계획 후 알림)
        actions.append(LogInfo(msg=f"[robot_test] robot_control pack_server dry_run={a['dry_run']} "
                                   "(상자 · 물건 설정 = robot_control/config/robot.yaml)"))
        # name 을 주지 않음: 한 프로세스에 노드가 둘(pack_server · pack_server_dsr)이라 이름을 바꾸면 둘 다 바뀜
        pkg, exe = (("pack_control_sim", "control_pack_server") if _truthy(a["db_boxes"])
                    else ("robot_control", "pack_server"))
        actions.append(Node(
            package=pkg, executable=exe, output="screen",
            # 2026-11-29: 실제로 움직이는 게 기본 (dry_run:=true 면 계획 확인만).
            #   그리퍼: robot.yaml 기본은 virtual(기록만) → 실제 로봇이면 modbus(두산 제어기 → RG2), log 면 virtual
            parameters=[{"dry_run": a["dry_run"],
                         "gripper_mode": {"onrobot": "modbus", "log": "virtual"}.get(grip, grip),
                         "place_force": a["place_force"], "tcp": a["tcp"], "vision": a["vision"]}]))
    else:
        actions.append(Node(
            package="pack_control_sim", executable="pack_sim_server", name="pack_sim_server", output="screen",
            parameters=[{"backend": "dsr", "dsr.vel": float(a["vel"]), "dsr.acc": float(a["acc"]),
                         "dsr.item_pause_s": float(a["pause"]), "gripper.mode": grip,
                         "gripper.ip": a["gripper_ip"], "gripper.force_n": float(a["force"]),
                         # 실제 로봇: TP 에 등록된 TCP · 공구 무게를 시작할 때 고름 (가상 로봇은 없어서 건너뜀)
                         "dsr.tcp": "" if a["mode"] != "real" or a["tcp"] == "none" else (a["tcp"] or "GripperDA_v1"),
                         "dsr.tool": "" if a["mode"] != "real" or a["tool"] == "none" else a["tool"]}]))
    planner_cfg = os.path.join(get_package_share_directory("packing_planner"), "config", "planner.yaml")
    actions.append(Node(
        package="packing_planner", executable="planner", name="planner", output="screen",
        parameters=[planner_cfg, {**({"box_pose.x": float(a["box_x"]), "box_pose.y": float(a["box_y"]),
                                     "box_pose.z": float(a["box_z"] or 0.0348), "box.use_db_corners": False}
                                    if a["box_x"] else {"box.use_db_corners": True}),
                                  "table.check": a["table_check"], "db.source": a["db_source"],
                                  # 작업대 실측 기준 (2026-11-28): 설정 파일 버전과 상관없이 이 값으로
                                  "motion.table_z_m": 0.0348, "motion.enforce_negative_y": False,
                                  "motion.finger_axis": "x",
                                  "gripper.approach_open_max": False,    # 벌림 = DB 쥐는 폭 + 20 (2026-11-28)
                                  "perception.source": "mongo" if perc == "mongo" else "service",
                                  # 카메라 스캔은 관찰 자세 이동 + 촬영으로 수십 초 → 넉넉히 기다림
                                  "perception.timeout_s": 120.0 if perc in ("camera", "real") else 60.0,
                                  "confirm.required": _truthy(a["confirm"]),
                                  "box_transfer.enabled": _truthy(a["box_transfer"]),
                                  "pack.per_item": _truthy(a["per_item"]),
                                  # box_auto:=false → 주문 상자(send_order --box small|medium|large = B001|B002|B003) 그대로
                                  "box.auto_select": _truthy(a["box_auto"])}]))
    if _truthy(a["confirm"]):
        # 계획 확인: 3D 시뮬레이터(RViz, 로봇 · /plan/markers · /pack_sim/markers) + 팝업 (네 / 아니오)
        rviz_cfg = os.path.join(get_package_share_directory("pack_control_sim"), "rviz", "pack_sim.rviz")
        actions.append(Node(package="rviz2", executable="rviz2", name="plan_rviz", arguments=["-d", rviz_cfg],
                            output="log"))
        if _truthy(a["popup"]):     # popup:=false 면 팝업 없이 ros2 service call /plan/confirm 으로 답함
            actions.append(Node(package="packing_planner", executable="confirm_popup", name="plan_confirm_popup",
                                output="screen"))
    if perc in ("camera", "real"):
        if _truthy(a["realsense"]):
            try:
                rs = os.path.join(get_package_share_directory("realsense2_camera"), "launch", "rs_launch.py")
                actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(rs), launch_arguments={
                    "align_depth.enable": "true", "rgb_camera.color_profile": "1280x720x30",
                    "depth_module.depth_profile": "1280x720x30"}.items()))
            except PackageNotFoundError:
                actions.append(LogInfo(msg="[robot_test] realsense2_camera 없음 → sudo apt install ros-jazzy-realsense2-camera "
                                           "또는 다른 터미널에서 RealSense 를 띄우고 realsense:=false"))
        py = os.path.expanduser(a["yolo_python"])
        if not os.path.isfile(py):
            actions.append(LogInfo(msg=f"[robot_test] ⚠ YOLO 파이썬 없음: {py} → 카메라 스캔 실패함 (yolo_python:=경로)"))
        if perc == "real":
            # 정식 인지 노드 (2026-11-29 develop #39, perception 패키지). 같은 robot_control 스캔 계산을 쓴다
            actions.append(Node(package="perception", executable="perception_node", output="screen", prefix=[py],
                                parameters=[{"model_path": os.path.expanduser(a["model_path"])}]))
        else:
            actions.append(Node(package="pack_control_sim", executable="camera_perception", output="screen",
                                prefix=[py], parameters=[{"show": _truthy(a["show"]),
                                                          "model_path": os.path.expanduser(a["model_path"])}]))
    if perc == "fake":
        actions.append(Node(package="packing_planner", executable="fake_perception", name="fake_perception",
                            output="screen"))
    return actions


def generate_launch_description():
    args = [("mode", "virtual"), ("host", "127.0.0.1"), ("robot", "true"), ("vel", "60.0"), ("acc", "60.0"),
            ("pause", "0.0"), ("gripper", "auto"), ("gripper_ip", "192.168.1.1"), ("force", "10.0"),
            ("box_x", ""), ("box_y", ""), ("box_z", ""), ("table_check", "error"), ("confirm", "true"), ("popup", "true"),
            ("box_transfer", "false"), ("per_item", "true"), ("db_source", "mongo"), ("perception", "fake"),
            ("control", "sim"), ("dry_run", "false"), ("tcp", ""), ("place_force", ""), ("vision", ""), ("db_boxes", "false"), ("box_auto", "true"),
            ("realsense", "true"), ("yolo_python", "~/.venvs/yolo/bin/python"), ("show", "true"), ("tool", "Tool Weight"),
            ("model_path", "~/yolo_models/v8/best.pt")]
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args]
                             + [OpaqueFunction(function=_setup)])

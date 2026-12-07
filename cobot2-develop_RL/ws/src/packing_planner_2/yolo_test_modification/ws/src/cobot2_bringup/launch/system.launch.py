"""통합 launch: 시스템 전체를 이 파일 하나로 띄운다. 규칙: docs/launch_운영규칙.md

  ros2 launch cobot2_bringup system.launch.py                                  # mode:=mock (기본): 가짜 인지 · DB · 제어
  ros2 launch cobot2_bringup system.launch.py mode:=sim                        # 두산 에뮬레이터 + 실제 DB + 제어 pack_server
  ros2 launch cobot2_bringup system.launch.py mode:=real host:=192.168.1.100   # 실제 로봇 (dry_run: 움직이지 않음)
  ros2 launch cobot2_bringup system.launch.py mode:=real host:=192.168.1.100 arm:=true   # 실제로 움직임
  ros2 launch cobot2_bringup system.launch.py mode:=real voice:=off control:=sim         # 스위치만 바꾸기

mode 별 기본 묶음 (cobot2_bringup/profiles.py PROFILES)
  mode  | robot   camera perception db   control confirm voice announce
  mock  | none    off    mock       mock mock    auto    off   off
  sim   | virtual off    fake       real robot   ui      off   auto
  real  | real    on     real       real robot   ui      on    auto

스위치 (빈 값 = mode 기본)
  robot(none|virtual|real) camera(off|on) perception(mock|fake|mongo|real) db(mock|real)
  control(mock|sim|robot) confirm(ui|popup|auto) voice(off|on) announce(off|auto|edge|openai|console)
  ui(off|on) check(off|on)
그 밖
  arm(false)      robot:=real 에서 true 여야 실제로 움직임 (안전 기본값)
  host(192.168.1.100) vel(30) acc(30)  로봇 주소 · 속도 (vel · acc 는 control:=sim 에만 들어감)
  repo_root("")   저장소 위치. 비우면 COBOT2_ROOT → 설치 위치에서 위로 data/ontology/packing.ttl 찾기
  port(8000) ui_host(127.0.0.1) dev_pin("") gate(true)  웹 UI
  fail_at(0)      control:=mock 실패 시험 (몇 번째 물건에서 실패)
  yolo_python(~/.venvs/yolo/bin/python)  perception:=real 을 띄울 파이썬 (ultralytics 있는 가상환경). 없으면 시스템 파이썬 + 경고
  gripper("")     제어 그리퍼 모드 virtual | digital | modbus. 비우면 robot:=real → modbus, 그 밖 → robot.yaml (virtual)
  model_path("")  검출 체크포인트. 비우면 기존 YOLO 설정 사용
  box_view_pose("") 상자 위 관찰 자세 posx "x,y,z,a,b,c" (적재 확인 때 상자 안도 봄). auto = 상자 좌표로 자동 계산
  detector_factory("")  별도 검출기 로더 module:function
  finger_push(off) 계획 tool_push(손가락 자리 없는 자리)를 '내려놓고 → 손가락 오므려 → 밀어 넣기' 로 (off | line | force)

항상 띄우는 것: planner · manual_control (+ check:=on 이면 system_check, ui:=on 이면 web_ui)
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from cobot2_bringup.profiles import CHOICES, plan_nodes, resolve, summary

ARGS = [("mode", "mock"), *[(k, "") for k in CHOICES], ("arm", "false"), ("host", "192.168.1.100"),
        ("vel", "30"), ("acc", "30"), ("repo_root", ""), ("port", "8000"), ("ui_host", "127.0.0.1"),
        ("dev_pin", ""), ("gate", "true"), ("fail_at", "0"),
        ("yolo_python", "~/.venvs/yolo/bin/python"), ("model_path", ""), ("detector_factory", ""), ("gripper", ""),
        ("finger_push", "off"), ("box_view_pose", ""), ("ppo_checkpoint", ""), ("ppo_grid_mm", "5"),
        ("ppo_execute", "false"), ("ppo_learn_dir", ""), ("ppo_greedy", "false"), ("robot_config", ""), ("sim_python", ""), ("sim_speed", "2.0"), ("sim_view", "true"),
        ("sim_grasp", "assist"), ("sim_items", "P002:1,P003:1"), ("sim_seed", "1"), ("confirm_wait", ""), ("perception_observe", ""), ("voice_auto_listen", ""),
        ("planner_python", ""), ("voice_python", "")]


def _share(pkg, *parts):
    return os.path.join(get_package_share_directory(pkg), *parts)


def _include(pkg, launch_file, args, missing_msg):
    try:
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(_share(pkg, "launch", launch_file)),
                                        launch_arguments=args.items())
    except PackageNotFoundError:
        return LogInfo(msg=missing_msg)


def _setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k, _ in ARGS}
    a["_search_from"] = get_package_share_directory("cobot2_bringup")
    s = resolve(a)
    actions = [LogInfo(msg=summary(s)),
               LogInfo(msg=f"[cobot2_bringup] UI http://{a['ui_host']}:{a['port']}  (개발자 모드 #dev)")]
    actions += [LogInfo(msg=f"[cobot2_bringup] 경고: {w}") for w in s.warnings]
    sw = s.switches

    # ---- 로봇 (두산 bringup, ~/cobot2_ws source 필요)
    if sw["robot"] not in ("none", "mujoco"):
        if sw["robot"] == "real":
            actions.append(LogInfo(msg="[cobot2_bringup] 실제 로봇: 비상정지 옆에 사람, 작업 영역 비우기, 처음엔 느리게"))
        actions.append(_include("dsr_bringup2", "dsr_bringup2_rviz.launch.py",
                                {"mode": sw["robot"], "host": a["host"] if sw["robot"] == "real" else "127.0.0.1",
                                 # port 는 꼭 넘긴다: include 는 상위 인자를 물려받아 UI port(8000)가 제어기 포트(12345)를 덮어씀
                                 "port": "12345", "model": "m0609", "name": "dsr01"},
                                "[cobot2_bringup] dsr_bringup2 없음 → source ~/cobot2_ws/install/setup.bash 후 다시"))
    # ---- 카메라 (RealSense, 토픽 /camera/camera/...)
    if sw["camera"] == "on":
        actions.append(_include("realsense2_camera", "rs_launch.py", {"align_depth.enable": "true"},
                                "[cobot2_bringup] realsense2_camera 없음 → 카메라는 따로 띄우세요"))

    # ---- 노드 (계획 · 인지 · DB · 제어 · 확인 · 음성 · 조작 · 점검 · UI)
    for n in plan_nodes(s, a):
        params = []
        if n.get("config"):
            params.append(_share(n["config"][0], n["config"][1]))
        if n["params"]:
            params.append(n["params"])
        actions.append(Node(package=n["package"], executable=n["executable"], name=n["name"], output="screen",
                            parameters=params, arguments=n.get("arguments", []),
                            additional_env=n.get("env") or None, prefix=n.get("prefix")))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS]
                             + [OpaqueFunction(function=_setup)])

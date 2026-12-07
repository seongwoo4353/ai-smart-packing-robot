"""통합 launch: 시스템 전체를 이 파일 하나로 띄운다. 규칙: docs/실행/launch_운영규칙.md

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
  ui(off|on) check(off|on) flow_ui(off|on)
  ui:=on 이면 web_ui 하나에 '흐름 · LLM 지휘' 탭(/flow, pack_ui 화면)이 같이 들어 있다 (2026-11-30 통합).
  flow_ui:=on 은 같은 화면을 flow_port 에 따로 한 번 더 띄울 때만 (기본 off)
그 밖
  arm(false)      robot:=real 에서 true 여야 실제로 움직임 (안전 기본값). true/false 가 아닌 값(오타)은 false + 경고
  host(192.168.1.100) vel(30) acc(30)  로봇 주소 · 속도 (vel · acc 는 control:=sim 에만 들어감)
  repo_root("")   저장소 위치. 비우면 COBOT2_ROOT → 설치 위치에서 위로 data/ontology/packing.ttl 찾기
  port(8000) ui_host(127.0.0.1) dev_pin("") gate(true)  웹 UI
  flow_port(8090)  flow_ui:=on 일 때 따로 띄우는 pack_ui 포트 (보통은 web_ui /flow 탭을 씀)
  fail_at(0)      control:=mock 실패 시험 (몇 번째 물건에서 실패)
  yolo_python(~/.venvs/yolo/bin/python)  perception:=real 을 띄울 파이썬 (ultralytics 있는 가상환경). 없으면 시스템 파이썬 + 경고
  gripper("")     제어 그리퍼 모드 virtual | digital | modbus. 비우면 robot:=real → modbus, 그 밖 → robot.yaml (virtual)
  model_path("")  YOLO 모델 (.pt). 비우면 robot_control robot.yaml camera_scan.model_path
  core(old)       old = 예전 구조 (planner · perception · pack_server) / new = pack_ros 한 노드 (지휘 + speedl, 12-01)
                  new 에서 robot:=real 이면 실물 카메라 · RG2, sim 이면 에뮬레이터 팔 + 가상 물건. arm:=true 아니면 speedl 안 보냄
  finger_push(off) 계획 tool_push(손가락 자리 없는 자리)를 '내려놓고 → 손가락 오므려 → 밀어 넣기' 로 (off | line | force)
  vision(auto)    집으러 내려가기 직전 손목 카메라 확인 (auto | on | off). auto = robot:=real + camera:=on 이면 on

항상 띄우는 것: planner · manual_control (+ check:=on 이면 system_check, ui:=on 이면 web_ui, flow_ui:=on 이면 pack_ui)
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
        ("dev_pin", ""), ("gate", "true"), ("fail_at", "0"), ("flow_port", "8090"),
        ("yolo_python", "~/.venvs/yolo/bin/python"), ("model_path", ""), ("gripper", ""), ("core", "old"),
        ("finger_push", "off"), ("vision", "auto")]


def _share(pkg, *parts):
    return os.path.join(get_package_share_directory(pkg), *parts)


def _share_arg(v):
    """'@share:패키지/경로' → 설치된 share 경로. 패키지가 없으면 None (그 인자는 빼고 띄움)."""
    if not isinstance(v, str) or not v.startswith("@share:"):
        return v
    pkg, rel = v[len("@share:"):].split("/", 1)
    try:
        return _share(pkg, rel)
    except PackageNotFoundError:
        return None


def _resolve_args(arguments):
    out = []
    for i, v in enumerate(arguments):
        r = _share_arg(v)
        if r is None:                      # 값이 없으면 앞의 --옵션 도 뺀다
            if out and str(out[-1]).startswith("--"):
                out.pop()
            continue
        out.append(r)
    return out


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
               LogInfo(msg=f"[cobot2_bringup] UI http://{a['ui_host']}:{a['port']}  (개발자 모드 #dev · "
                           f"흐름 · LLM 지휘 #flow · #flow-llm)")]
    if s.switches["flow_ui"] == "on":
        actions.append(LogInfo(msg=f"[cobot2_bringup] 새 구조 화면 http://{a['ui_host']}:{a['flow_port']}"))
    actions += [LogInfo(msg=f"[cobot2_bringup] 경고: {w}") for w in s.warnings]
    sw = s.switches

    # ---- 로봇 (두산 bringup, ~/cobot2_ws source 필요)
    if sw["robot"] != "none":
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
                            parameters=params, arguments=_resolve_args(n.get("arguments", [])),
                            additional_env=n.get("env") or None, prefix=n.get("prefix")))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS]
                             + [OpaqueFunction(function=_setup)])

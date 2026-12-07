"""실제로 돌릴 때 필요한 것을 한 번에: 두산 bringup + RealSense + packing_looping 노드 + 화면.

  ros2 launch packing_looping bringup.launch.py                                   # 실제 로봇, armed:=false (speedl 안 보냄)
  ros2 launch packing_looping bringup.launch.py armed:=true                       # 실제로 움직임 (비상정지 장치 손에)
  ros2 launch packing_looping bringup.launch.py robot:=virtual                    # 두산 에뮬레이터 팔 + 실제 카메라
  ros2 launch packing_looping bringup.launch.py robot:=none camera:=off           # 둘 다 이미 따로 띄웠을 때 (노드 · 화면만)

스위치
  robot(real)     real = 실제 로봇 (host) · virtual = 두산 에뮬레이터 · none = 띄우지 않음 (이미 떠 있음)
  camera(on)      on = realsense2_camera rs_launch.py (align_depth) · off = 띄우지 않음 (이미 떠 있음)
  armed(false)    true 여야 speedl 을 실제로 보냄. true/false 아닌 값(오타)은 false + 경고
  gripper("")     virtual | digital | modbus. 비우면 robot:=real → modbus, 그 밖 → virtual (에뮬레이터에 RG2 없음)
  host(192.168.1.100)  실제 로봇 주소 (cobot2_bringup 과 같은 기본값)
  ui(on)          화면 http://localhost:8100
  node_delay(5)   두산 · 카메라가 뜰 시간 (초) 뒤에 노드 시작. 노드도 두산 서비스를 20 s 까지 기다린다
  python(~/.venvs/yolo/bin/python)  노드를 띄울 python (torch · rfdetr 가 이 가상환경에만 있음)
  vision(on)      화면에 손목 카메라(검출 그림) · BASE 포인트클라우드 (노드 vision 파라미터, 제어에는 안 씀)
  voice(off)      on = 음성 주문 노드(voice_processing voice_order)도 띄우고, 노드가 /order 도 받음 (음성 주문은 계획 확인 없이 시작)
                  "포장 진행해 줘" = 작업대에 보이는 물건 전부 (docs/2026-12-02-보이는물건주문-음성-설계.md)
  speak(on)       알림을 말하는 노드 (packing_looping speaker) · tts(auto) = auto(edge → 로그) | edge | console
  model_path("") config("") look_before_order(true) policy(false)  노드 파라미터 그대로
  box_locate(true)            상자 찾기 (실물만, docs/2026-12-03-상자찾기-설계.md) — false 면 예전 상자 확인만
  recover(false) recover_llm(false)  사람 부르던 자리 → 복구 (docs/2026-12-03-LLM복구-설계.md). LLM 은 recover_llm 따로
                  model_path: .pth = RF-DETR (robot.yaml 기본), .pt = YOLO (cobot2_bringup 예시의 camera_test/best.pt)

필요한 source: /opt/ros/jazzy · ~/cobot2_ws/install (dsr_bringup2) · cobot2/ws/install (packing_looping).
없는 패키지는 건너뛰고 안내만 한다. 다른 패키지는 고치지 않고 그 launch 를 include 만 한다
(두산 인자 port 는 꼭 넘김: include 는 상위 인자를 물려받는다 — cobot2_bringup system.launch.py 와 같은 이유).
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = [("robot", "real"), ("camera", "on"), ("armed", "false"), ("gripper", ""), ("host", "192.168.1.100"),
        ("ui", "on"), ("node_delay", "5"), ("python", "~/.venvs/yolo/bin/python"), ("model_path", ""),
        ("config", ""), ("look_before_order", "true"), ("policy", "false"), ("robot_ns", "/dsr01"), ("vision", "on"),
        ("voice", "off"), ("speak", "on"), ("tts", "auto"), ("box_locate", "true"),
        ("recover", "false"), ("recover_llm", "false")]

# 음성 노드가 알아들을 물건 이름 (주문 이름 → 상품은 seed/order_json.NAME_ALIAS_DEFAULT 가 바꿈). 상품을 더하면 여기도
VOICE_ITEMS = ["오레오", "빼빼로", "마이쮸", "다이제", "초코송이", "초코비", "초코픽"]


def _include(pkg, launch_file, args, missing):
    try:
        path = os.path.join(get_package_share_directory(pkg), "launch", launch_file)
    except PackageNotFoundError:
        return LogInfo(msg=f"[packing_looping] {pkg} 없음 → {missing}")
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())


def _bool(v, name, warn):
    s = str(v).strip().lower()
    if s not in ("true", "false"):
        warn.append(f"{name}:={v!r} 은 true/false 가 아님 → false")
        return False
    return s == "true"


def plan(a: dict) -> tuple[dict, list[str]]:
    """인자 → 띄울 것 (시험에서 ROS 없이 확인). 반환: (결정, 경고)."""
    warn = []
    robot, camera = a["robot"].strip().lower(), a["camera"].strip().lower()
    if robot not in ("real", "virtual", "none"):
        raise ValueError(f"robot 은 real | virtual | none: {a['robot']!r}")
    if camera not in ("on", "off"):
        raise ValueError(f"camera 는 on | off: {a['camera']!r}")
    armed = _bool(a["armed"], "armed", warn)
    box_locate = _bool(a["box_locate"], "box_locate", warn)
    recover = _bool(a.get("recover", "false"), "recover", warn)
    recover_llm = _bool(a.get("recover_llm", "false"), "recover_llm", warn)
    gripper = a["gripper"].strip() or ("modbus" if robot == "real" else "virtual")
    if gripper not in ("virtual", "digital", "modbus"):
        raise ValueError(f"gripper 는 virtual | digital | modbus: {a['gripper']!r}")
    if robot == "virtual" and gripper != "virtual":
        warn.append(f"에뮬레이터에는 RG2 가 없음 (gripper:={gripper})")
    if armed and robot == "real":
        warn.append("armed:=true · 실제 로봇: 비상정지 장치 손에, 작업 영역 비우기, 처음엔 느리게")
    mp = os.path.expanduser(a["model_path"].strip())
    if mp and not os.path.isfile(mp):
        warn.append(f"model_path 파일 없음: {mp} → 노드 시작 실패")
    if camera == "off" and robot != "none":
        warn.append("camera:=off — 카메라를 따로 띄우지 않았다면 주문이 '카메라 영상 없음' 으로 거절됨")
    try:
        delay = max(0.0, float(a["node_delay"]))
    except ValueError:
        delay = 5.0
        warn.append(f"node_delay:={a['node_delay']!r} 숫자 아님 → 5")
    return {"robot": robot, "camera": camera, "armed": armed, "gripper": gripper, "delay": delay,
            "box_locate": box_locate, "recover": recover, "recover_llm": recover_llm,
            "ui": a["ui"].strip().lower() == "on", "python": os.path.expanduser(a["python"]),
            "vision": a["vision"].strip().lower() == "on", "model_path": os.path.expanduser(a["model_path"]),
            "voice": a["voice"].strip().lower() == "on", "speak": a["speak"].strip().lower() == "on",
            "tts": a["tts"].strip().lower() or "auto"}, warn


def _setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k, _ in ARGS}
    d, warn = plan(a)
    acts = [LogInfo(msg=f"[packing_looping] robot={d['robot']} camera={d['camera']} armed={d['armed']} "
                        f"gripper={d['gripper']} ui={'on' if d['ui'] else 'off'}")]
    acts += [LogInfo(msg=f"[packing_looping] 경고: {w}") for w in warn]

    if d["robot"] != "none":
        acts.append(_include("dsr_bringup2", "dsr_bringup2_rviz.launch.py",
                             {"mode": d["robot"], "host": a["host"] if d["robot"] == "real" else "127.0.0.1",
                              "port": "12345", "model": "m0609", "name": a["robot_ns"].strip("/")},
                             "source ~/cobot2_ws/install/setup.bash 후 다시 (또는 robot:=none 으로 따로 띄움)"))
    if d["camera"] == "on":
        acts.append(_include("realsense2_camera", "rs_launch.py", {"align_depth.enable": "true"},
                             "카메라는 따로 띄우세요 (camera:=off)"))

    prefix = d["python"] if os.path.exists(d["python"]) else None
    if prefix is None:
        acts.append(LogInfo(msg=f"[packing_looping] 경고: {d['python']} 없음 → 시스템 python (torch 없으면 시작 실패)"))
    node = Node(package="packing_looping", executable="node", name="packing_looping", output="screen", prefix=prefix,
                parameters=[{"world": "real", "armed": d["armed"], "gripper": d["gripper"], "vision": d["vision"],
                             "model_path": d["model_path"], "config": a["config"], "robot_ns": a["robot_ns"],
                             "look_before_order": a["look_before_order"].strip().lower() == "true",
                             "policy": a["policy"].strip().lower() == "true", "voice": d["voice"],
                             "box_locate": d["box_locate"], "recover": d["recover"],
                             "recover_llm": d["recover_llm"]}])
    acts.append(TimerAction(period=d["delay"], actions=[node]) if d["delay"] > 0 and d["robot"] != "none" else node)
    if d["ui"]:
        acts.append(Node(package="packing_looping", executable="ui", name="looping_ui", output="screen"))
        acts.append(LogInfo(msg="[packing_looping] 화면 http://localhost:8100"))
    if d["speak"]:
        acts.append(Node(package="packing_looping", executable="speaker", name="looping_speaker", output="screen",
                         parameters=[{"tts": d["tts"]}]))
    if d["voice"]:
        acts += _voice(d)
    return acts


def _voice(d) -> list:
    """음성 주문 노드. packing_looping 과 **같은 작업 공간**(cobot2/ws/install)의 voice_processing 을 띄운다.
    12-02 실물: ~/cobot2_ws/install 에 11-26 옛 voice_processing 이 있어, 그쪽을 나중에 source 하면 옛것(auto_listen 없음 →
    '헬로 로키' 를 듣지 않고 /voice/order 서비스를 기다림)이 떴다. 실행 파일 · 파이썬 경로를 같은 작업 공간으로 고정."""
    import json
    from ament_index_python.packages import get_package_prefix
    from launch.actions import ExecuteProcess
    params = ["-p", f"item_names:={json.dumps(VOICE_ITEMS, ensure_ascii=False)}", "-p", f"tts_backend:={d['tts']}"]
    here = os.path.dirname(get_package_prefix("packing_looping"))          # .../ws/install
    vp = os.path.join(here, "voice_processing")
    exe = os.path.join(vp, "lib", "voice_processing", "voice_order")
    site = [os.path.join(vp, "lib", x, "site-packages") for x in sorted(os.listdir(os.path.join(vp, "lib")))
            if x.startswith("python")] if os.path.isdir(os.path.join(vp, "lib")) else []
    hint = "[packing_looping] 음성 주문: '헬로 로키' → '포장 진행해 줘' (보이는 물건 전부)"
    if os.path.isfile(exe) and site:
        env = {"PYTHONPATH": os.pathsep.join(site + [os.environ.get("PYTHONPATH", "")])}
        return [ExecuteProcess(cmd=[exe, "--ros-args", "-r", "__node:=voice_order", *params], name="voice_order",
                               output="screen", additional_env=env),
                LogInfo(msg=f"{hint} · {vp}")]
    try:
        other = get_package_prefix("voice_processing")
    except PackageNotFoundError:
        return [LogInfo(msg=f"[packing_looping] voice_processing 없음 ({vp}) → 음성 주문 안 띄움 (colcon build 확인)")]
    return [LogInfo(msg=f"[packing_looping] 경고: {vp} 에 voice_processing 이 없어 {other} 것을 띄움 (옛 버전일 수 있음)"),
            Node(package="voice_processing", executable="voice_order", name="voice_order", output="screen",
                 parameters=[{"item_names": VOICE_ITEMS, "tts_backend": d["tts"]}]), LogInfo(msg=hint)]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS]
                             + [OpaqueFunction(function=_setup)])

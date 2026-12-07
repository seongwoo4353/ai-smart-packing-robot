"""통합 launch 의 '무엇을 띄울지' 계산 (ROS · launch 없이 동작, pytest 로 시험).

규칙: docs/launch_운영규칙.md
  - mode(mock | sim | real) 는 층별 스위치의 기본 묶음이고, 각 스위치는 인자로 따로 바꿀 수 있다
  - 이름 하나에 서버 하나: /pack · /perception/objects · /db/* 서버는 스위치로 하나만 고른다
  - robot:=real 이어도 arm:=true 가 없으면 제어는 dry_run (움직이지 않음)

system.launch.py 는 resolve() → plan_nodes() 결과를 launch_ros Node 로 바꾸기만 한다.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field

MODES = ("mock", "sim", "real")

# 스위치 이름 → 받을 수 있는 값
CHOICES = {
    "robot": ("none", "virtual", "real", "mujoco"),     # mujoco = 가상 로봇 · 카메라 (mujoco_sim)
    "camera": ("off", "on"),
    "perception": ("mock", "fake", "mongo", "real"),
    "db": ("mock", "real"),
    "control": ("mock", "sim", "robot"),
    "confirm": ("ui", "popup", "auto"),   # ui = 웹 화면 네/아니오, popup = tkinter 3D 창 (+ 화면도 됨), auto = 묻지 않음
    "voice": ("off", "on"),
    "announce": ("off", "auto", "edge", "openai", "console"),   # 안내 방송 (ui announcer). auto = edge-tts → openai → 로그
    "ui": ("off", "on"),
    "check": ("off", "on"),
}

# mode 별 기본 묶음 (docs/launch_운영규칙.md 3장 표)
PROFILES = {
    "mock": {"robot": "none", "camera": "off", "perception": "mock", "db": "mock", "control": "mock",
             "confirm": "auto", "voice": "off", "announce": "off", "ui": "on", "check": "on"},
    "sim": {"robot": "virtual", "camera": "off", "perception": "fake", "db": "real", "control": "robot",
            "confirm": "ui", "voice": "off", "announce": "auto", "ui": "on", "check": "on"},
    "real": {"robot": "real", "camera": "on", "perception": "real", "db": "real", "control": "robot",
             "confirm": "ui", "voice": "on", "announce": "auto", "ui": "on", "check": "on"},
}

# 실물에서 확인된 RealSense 토픽 (Jazzy realsense2_camera 기본 이름 /camera/camera/..., robot_control robot.yaml 과 같음)
CAMERA_TOPICS = {
    "camera.color_topic": "/camera/camera/color/image_raw",
    "camera.depth_topic": "/camera/camera/aligned_depth_to_color/image_raw",
    "camera.info_topic": "/camera/camera/color/camera_info",
}

REPO_MARKER = os.path.join("data", "ontology", "packing.ttl")

# 제어 pack_server 그리퍼 모드 (robot_control gripper.py). robot.yaml 은 mode: virtual(로그만) 이라
# robot:=real 이면 launch 가 modbus(두산 Modbus 로 RG2, pick_test 실물 확인 방식)로 덮어쓴다. 2026-11-29: 안 넘겨서 그리퍼가 안 열림
GRIPPER_MODES = ("virtual", "digital", "modbus")
REAL_GRIPPER = "modbus"
# 2026-11-29 개선 4: 계획 tool_push 를 손가락으로 밀어 넣기 (robot_control finger_push.py). 기본 off = 예전 그대로
FINGER_PUSH_MODES = ("off", "line", "force")


def finger_push(args: dict) -> str:
    return str(args.get("finger_push") or "off").strip().lower()


def gripper_mode(sw: dict, args: dict) -> str:
    """pack_server gripper_mode. "" = robot.yaml 값 그대로."""
    v = str(args.get("gripper") or "").strip().lower()
    if v:
        return v
    return REAL_GRIPPER if sw["robot"] == "real" else ""


# perception:=real 의 YOLO(ultralytics)는 시스템 파이썬에 없고 이 가상환경에만 있다 (--system-site-packages 로 rclpy 공유)
YOLO_PYTHON = "~/.venvs/yolo/bin/python"


def yolo_python(args: dict) -> str:
    """perception 노드를 띄울 파이썬. 파일이 없으면 "" (시스템 파이썬 그대로)."""
    path = os.path.expanduser(args.get("yolo_python") or YOLO_PYTHON)
    return path if os.path.isfile(path) else ""


def truthy(v) -> bool:
    return str(v).strip().lower() in ("true", "1", "yes", "on")


def find_repo_root(start: str = "", env: dict | None = None) -> str:
    """저장소 위치: 환경 변수 COBOT2_ROOT → start 에서 위로 올라가며 data/ontology/packing.ttl 이 있는 폴더. 없으면 ""."""
    env = os.environ if env is None else env
    if env.get("COBOT2_ROOT"):
        return os.path.abspath(os.path.expanduser(env["COBOT2_ROOT"]))
    d = os.path.abspath(start or os.getcwd())
    while True:
        if os.path.exists(os.path.join(d, REPO_MARKER)):
            return d
        parent = os.path.dirname(d)
        if parent == d:
            return ""
        d = parent


@dataclass
class Setup:
    mode: str
    switches: dict
    arm: bool
    repo_root: str
    warnings: list = field(default_factory=list)
    args: dict = field(default_factory=dict)

    @property
    def dry_run(self) -> bool:
        """제어가 실제로 움직이지 않는지. real 은 arm:=true 일 때만 움직임, virtual 은 에뮬레이터라 움직여도 됨."""
        robot = self.switches["robot"]
        if robot == "none":
            return True
        return robot == "real" and not self.arm


def resolve(args: dict) -> Setup:
    """launch 인자(문자열) → Setup. 빈 값("") 인 스위치는 mode 기본값을 쓴다."""
    mode = (args.get("mode") or "mock").lower()
    if mode not in MODES:
        raise ValueError(f"mode 는 {' | '.join(MODES)}: {mode!r}")
    sw = dict(PROFILES[mode])
    for k, choices in CHOICES.items():
        v = str(args.get(k, "") or "").lower()
        if v in ("true", "false"):                       # 예전 인자 호환 (voice:=true 등)
            v = "on" if v == "true" else "off"
        if not v:
            continue
        if v not in choices:
            raise ValueError(f"{k} 는 {' | '.join(choices)}: {v!r}")
        sw[k] = v
    warns = []
    if sw["perception"] == "real" and sw["camera"] == "off" and sw["robot"] != "mujoco":
        warns.append("perception:=real 인데 camera:=off → RealSense 를 따로 띄워야 함 (/camera/camera/...)")
    g = str(args.get("gripper") or "").strip().lower()
    if g and g not in GRIPPER_MODES:
        raise ValueError(f"gripper 는 {' | '.join(GRIPPER_MODES)}: {g!r}")
    if finger_push(args) not in FINGER_PUSH_MODES:
        raise ValueError(f"finger_push 는 {' | '.join(FINGER_PUSH_MODES)}: {finger_push(args)!r}")
    if finger_push(args) != "off" and sw["control"] != "robot":
        warns.append(f"finger_push:={finger_push(args)} 는 control:=robot (pack_server) 에서만 동작")
    if sw["robot"] == "real" and gripper_mode(sw, args) == "virtual":
        warns.append("robot:=real 인데 gripper:=virtual → 그리퍼는 움직이지 않음 (닫힌 채 집기 높이로 내려감, 충돌 위험)")
    if sw["perception"] == "real" and not yolo_python(args):
        warns.append(f"perception:=real 인데 yolo_python({args.get('yolo_python') or YOLO_PYTHON}) 없음 → 시스템 파이썬으로 띄움"
                     " (ultralytics 없으면 인지 실패)")
    if sw["perception"] == "real" and sw["robot"] == "none":
        warns.append("perception:=real 인데 robot:=none → 관찰 자세 이동 · TCP 읽기가 안 됨")
    if sw["control"] == "robot" and sw["robot"] == "none":
        warns.append("control:=robot 인데 robot:=none → 제어는 dry_run (계획 확인만)")
    if sw["control"] == "sim" and sw["robot"] == "none":
        warns.append("control:=sim, robot:=none → pack_sim_server 는 RViz 로만 보여 줌 (backend rviz)")
    if sw["robot"] == "real" and not truthy(args.get("arm", "false")):
        warns.append("robot:=real 이지만 arm:=true 가 없음 → 제어 dry_run (로봇은 움직이지 않음)")
    if sw["confirm"] == "ui" and sw["ui"] == "off":
        warns.append("confirm:=ui 인데 ui:=off → 확인할 화면이 없어 계획이 confirm_timeout_s 뒤 취소됨")
    root = args.get("repo_root") or find_repo_root(args.get("_search_from", ""))
    if not root and sw["db"] == "real":
        warns.append("저장소 위치를 못 찾음 (repo_root 인자나 COBOT2_ROOT) → db/.env · packing.ttl 경로 없음")
    return Setup(mode, sw, truthy(args.get("arm", "false")), root, warns, dict(args))


def system_check_overrides(s: Setup) -> dict:
    """system_check 파라미터를 같은 스위치에서 정한다 (운영 규칙 7장). 필수 항목 · 기다리는 노드 · 카메라 토픽."""
    sw = s.switches
    req = ["planner"]
    if sw["db"] != "off":
        req.append("db")
    if sw["robot"] not in ("none", "mujoco"):
        req += ["robot", "joint_states"]
    if sw["camera"] == "on":
        req.append("camera")
    if sw["voice"] == "on":
        req += ["voice", "llm", "mic"]
    nodes = ["planner", "system_check", "manual_control"]
    nodes += [n for n, _pkg, _exe in _part_nodes(s)]
    if sw["ui"] == "on":
        nodes.append("web_ui")
    if sw["voice"] == "on":
        nodes.append("voice_order_node")
    if sw["announce"] != "off":
        nodes.append("announcer")
    return {"profile": s.mode, "required_checks": req, "nodes.expected": sorted(set(nodes)), **CAMERA_TOPICS}


def _part_nodes(s: Setup) -> list[tuple[str, str, str]]:
    """스위치로 고른 인지 · DB · 제어 서버 (노드 이름, 패키지, 실행 파일). 이름 하나에 서버 하나."""
    sw = s.switches
    out = []
    if sw["perception"] == "mock":
        out.append(("mock_perception", "integration_mock", "mock_perception"))
    elif sw["perception"] == "fake":
        out.append(("fake_perception", "packing_planner", "fake_perception"))
    elif sw["perception"] == "real":
        out.append(("perception", "perception", "perception_node"))
    if sw["db"] == "mock":
        out.append(("mock_db", "integration_mock", "mock_db"))
    else:
        out.append(("db_server", "db_server", "db_server"))
    if sw["control"] == "mock":
        out.append(("mock_control", "integration_mock", "mock_control"))
    elif sw["control"] == "sim":
        out.append(("pack_sim_server", "pack_control_sim", "pack_sim_server"))
    elif sw["robot"] != "mujoco":                      # mujoco 는 sim_node 가 같은 제어 코드로 /pack 을 연다
        out.append(("pack_server", "robot_control", "pack_server"))
    return out


def box_view_auto(args: dict) -> bool:
    """box_view_pose:=auto : 상자 좌표로 촬영 자세를 자동 계산 (perception/box_view.py)."""
    return str(args.get("box_view_pose") or "").strip() == "auto"


def box_view_pose(args: dict) -> list[float]:
    """box_view_pose:=x,y,z,a,b,c (상자 위 관찰 자세 posx). 비면 상자 보기를 안 함."""
    text = str(args.get("box_view_pose") or "").strip()
    if not text or text == "auto":
        return []
    vals = [float(v) for v in text.replace(",", " ").split()]
    if len(vals) != 6:
        raise ValueError(f"box_view_pose 는 숫자 6개 (x,y,z,a,b,c): {text!r}")
    return vals


def planner_overrides(s: Setup) -> dict:
    """planner.yaml 위에 덮어쓸 값."""
    sw = s.switches
    p = {
        # db mock = mock_db 서비스로 / real = MongoDB 직접 읽기 (+ db_server 에 저장)
        "db.source": "service" if sw["db"] == "mock" else "mongo",
        "perception.source": "mongo" if sw["perception"] == "mongo" else "service",
        "confirm.required": sw["confirm"] != "auto",
    }
    if s.args.get("ppo_checkpoint"):
        grid = int(s.args.get("ppo_grid_mm", 5))
        if grid not in (5, 10):
            raise ValueError("ppo_grid_mm must be 5 or 10")
        execute = truthy(s.args.get("ppo_execute", False))
        if execute and sw["robot"] == "real" and (
                sw["control"] != "robot" or sw["confirm"] == "auto"):
            raise ValueError("real PPO requires the robot controller and manual confirmation")
        p.update({"phase": 2, "planner.mode": "ppo",
                  "planner.ppo_checkpoint": s.args["ppo_checkpoint"], "planner.ppo_grid_mm": grid,
                  "planner.ppo_execute": execute, "pack.per_item": True,   # 하나씩 보내고 CV 로 확인
                  "box_transfer.enabled": False})
        if s.args.get("ppo_learn_dir"):      # 실제 로봇 강화학습: 1 에포크 = 적재 1번. 안 담기면 바로 다시 움직이지 않고 실패로 배운다
            p.update({"planner.ppo_learn_dir": s.args["ppo_learn_dir"], "planner.ppo_greedy": truthy(s.args.get("ppo_greedy", False)), "pack.verify_retry_max": 3, "retry_max": 0,
                      "order.continue_leftover": False,
                      "pack.skip_failed": True})               # 집기 · 옮기기 실패한 물건은 건너뛰고 다음 물건 (2026-12-02)       # 상자에 안 들어간 물건은 다음 상자로 넘기지 않고 못 담음으로 (2026-12-02)
    if sw["perception"] == "mock":
        # mock_perception 시드 자리(12 cm 간격)는 실제 작업대 배치가 아님 → 겹침 검사는 경고만 (2026-11-29 실행에서 TABLE_LAYOUT_INVALID)
        p["table.check"] = "warn"
    if s.dry_run:
        if s.args.get("ppo_checkpoint"):
            p["pack.recheck_each"] = False   # dry: 물건이 그대로 있어 "숨은 물건"으로 다시 담으려 하는 것을 막음
        p["pack.verify"] = "off"         # 로봇이 안 움직이면 물건이 안 없어짐 → CV 적재 확인을 할 수 없음
    elif box_view_pose(s.args) or box_view_auto(s.args):
        p["pack.verify_box_view"] = True
    if sw["robot"] == "mujoco":
        p["db.source"] = "seed"              # 시뮬: 상자 자리 · 7종 크기를 시드 파일에서 (DB 접속 없이)
    if str(s.args.get("confirm_wait") or "") != "":
        p["confirm.min_wait_s"] = float(s.args["confirm_wait"])
    if s.repo_root:
        p["db.env_file"] = os.path.join(s.repo_root, "db", ".env")
    return p



def voice_tts(sw: dict) -> str:
    """음성 노드 tts_backend. 안내 방송 엔진과 같게, 안내 방송을 꺼도 대답은 소리로 (auto = edge → 로그)."""
    return "auto" if sw["announce"] == "off" else sw["announce"]

def plan_nodes(s: Setup, args: dict) -> list[dict]:
    """띄울 노드 목록: {name, package, executable, params(dict), config(설정 파일 키), arguments, env, prefix}.

    config 값은 system.launch.py 가 실제 경로로 바꾼다: ("패키지", "config/파일.yaml")."""
    sw = s.switches
    nodes = [{"name": "planner", "package": "packing_planner", "executable": "planner",
              "config": ("packing_planner", "config/planner.yaml"), "params": planner_overrides(s),
              "prefix": args.get("planner_python") or None}]
    for name, pkg, exe in _part_nodes(s):
        n = {"name": name, "package": pkg, "executable": exe, "params": {}}
        if name == "db_server" and s.repo_root:
            n["params"] = {"ontology_path": os.path.join(s.repo_root, REPO_MARKER),
                           "env_file": os.path.join(s.repo_root, "db", ".env")}
        elif name == "perception":
            if args.get("model_path"):
                n["params"] = {"model_path": args["model_path"]}
            if args.get("robot_config"):
                n["params"]["config_path"] = args["robot_config"]
            if sw["robot"] == "mujoco":
                n["params"].update(db_sizes=False, save_dir=os.path.join(s.repo_root or ".", "demo", "runs", "camera"))
            if box_view_auto(args):
                n["params"]["box_observe_auto"] = True
            if box_view_pose(args):
                n["params"]["box_observe_posx"] = box_view_pose(args)
            if args.get("detector_factory"):
                n["params"]["detector_factory"] = args["detector_factory"]
            if args.get("perception_observe", "") != "":
                n["params"]["observe"] = truthy(args["perception_observe"])
            if yolo_python(args):
                n["prefix"] = yolo_python(args)
        elif name == "mock_control":
            n["params"] = {"fail_at": int(args.get("fail_at") or 0)}
        elif name == "pack_sim_server":
            n["params"] = {"backend": "dsr" if sw["robot"] != "none" else "rviz",
                           "dsr.vel": float(args.get("vel") or 30), "dsr.acc": float(args.get("acc") or 30)}
        elif name == "pack_server":
            n["params"] = {"dry_run": s.dry_run,
                           **({"gripper_mode": gripper_mode(sw, args)} if gripper_mode(sw, args) else {}),
                           **({"finger_push": finger_push(args)} if finger_push(args) != "off" else {}),
                           # 에뮬레이터는 set_tcp 를 건너뜀 (robot_test.launch.py 와 같음)
                           **({"tcp": "none"} if sw["robot"] == "virtual" else {})}
        nodes.append(n)
    if sw["robot"] == "mujoco":
        nodes.append({"name": "mujoco_sim", "package": "mujoco_sim", "executable": "sim_node", "prefix": args.get("sim_python") or None,
                      "params": {"config_path": args.get("robot_config") or "", "speed": float(args.get("sim_speed") or 2.0),
                                 "view": truthy(args.get("sim_view", "true")), "grasp": args.get("sim_grasp") or "assist",
                                 "items": args.get("sim_items") or "P002:1,P003:1", "seed": int(args.get("sim_seed") or 1)}})
    if sw["confirm"] == "popup":
        nodes.append({"name": "plan_confirm_popup", "package": "packing_planner", "executable": "confirm_popup",
                      "params": {}})
    if sw["voice"] == "on":
        # 2026-11-29 개선 2: "네, 말씀하세요." 도 소리로. 엔진은 안내 방송과 같게 (announce:=off 여도 음성 대답은 auto)
        voice_params = {"tts_backend": voice_tts(sw)}
        if args.get("voice_auto_listen", "") != "":
            listen = truthy(args["voice_auto_listen"])
            voice_params.update(auto_listen=listen, use_wakeword=listen)
        nodes.append({"name": "voice_order_node", "package": "voice_processing", "executable": "voice_order",
                      "prefix": args.get("voice_python") or None, "params": voice_params})
    if sw["announce"] != "off":
        nodes.append({"name": "announcer", "package": "ui", "executable": "announcer",
                      "params": {"tts": sw["announce"], "confirm_required": sw["confirm"] != "auto"}})
    nodes.append({"name": "manual_control", "package": "manual_control", "executable": "manual_control",
                  "config": ("manual_control", "config/manual_control.yaml"), "params": {}})
    if sw["check"] == "on":
        cfg = "config/mock.yaml" if s.mode == "mock" else "config/real.yaml"
        nodes.append({"name": "system_check", "package": "system_check", "executable": "system_check",
                      "config": ("system_check", cfg), "params": system_check_overrides(s)})
    if sw["ui"] == "on":
        ui_args = ["--host", args.get("ui_host") or "127.0.0.1", "--port", str(args.get("port") or 8000)]
        if not truthy(args.get("gate", "true")):
            ui_args.append("--no-gate")
        env = {"UI_DEV_PIN": args["dev_pin"]} if args.get("dev_pin") else {}
        nodes.append({"name": "web_ui", "package": "ui", "executable": "web_ui", "params": {},
                      "arguments": ui_args, "env": env})
    return nodes


def summary(s: Setup) -> str:
    sw = s.switches
    return (f"[cobot2_bringup] mode={s.mode} " + " ".join(f"{k}={v}" for k, v in sw.items())
            + f" gripper={gripper_mode(sw, s.args) or 'robot.yaml'}"
            + f" dry_run={s.dry_run} repo_root={s.repo_root or '-'}")

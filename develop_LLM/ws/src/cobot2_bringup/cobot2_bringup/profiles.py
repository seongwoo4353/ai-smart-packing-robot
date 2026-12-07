"""통합 launch 의 '무엇을 띄울지' 계산 (ROS · launch 없이 동작, pytest 로 시험).

규칙: docs/실행/launch_운영규칙.md
  - mode(mock | sim | real) 는 층별 스위치의 기본 묶음이고, 각 스위치는 인자로 따로 바꿀 수 있다
  - 이름 하나에 서버 하나: /pack · /perception/objects · /db/* 서버는 스위치로 하나만 고른다
  - robot:=real 이어도 arm:=true 가 없으면 제어는 dry_run (움직이지 않음)

system.launch.py 는 resolve() → plan_nodes() 결과를 launch_ros Node 로 바꾸기만 한다.
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass, field

MODES = ("mock", "sim", "real")

# 스위치 이름 → 받을 수 있는 값
CHOICES = {
    "robot": ("none", "virtual", "real"),
    "camera": ("off", "on"),
    "perception": ("mock", "fake", "mongo", "real"),
    "db": ("mock", "real"),
    "control": ("mock", "sim", "robot"),
    "confirm": ("ui", "popup", "auto"),   # ui = 웹 화면 네/아니오, popup = tkinter 3D 창 (+ 화면도 됨), auto = 묻지 않음
    "voice": ("off", "on"),
    "announce": ("off", "auto", "edge", "openai", "console"),   # 안내 방송 (ui announcer). auto = edge-tts → openai → 로그
    "ui": ("off", "on"),
    "check": ("off", "on"),
    "flow_ui": ("off", "on"),             # pack_ui 를 따로 한 번 더 띄움 (포트 flow_port). 2026-11-30 부터 같은 화면이
                                          # web_ui 의 '흐름 · LLM 지휘' 탭(/flow)에 들어 있어 기본 off
}

# mode 별 기본 묶음 (docs/실행/launch_운영규칙.md 3장 표)
PROFILES = {
    "mock": {"robot": "none", "camera": "off", "perception": "mock", "db": "mock", "control": "mock",
             "confirm": "auto", "voice": "off", "announce": "off", "ui": "on", "check": "on",
             "flow_ui": "off"},
    "sim": {"robot": "virtual", "camera": "off", "perception": "fake", "db": "real", "control": "robot",
            "confirm": "ui", "voice": "off", "announce": "auto", "ui": "on", "check": "on",
            "flow_ui": "off"},
    "real": {"robot": "real", "camera": "on", "perception": "real", "db": "real", "control": "robot",
             "confirm": "ui", "voice": "on", "announce": "auto", "ui": "on", "check": "on",
             "flow_ui": "off"},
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


# 2026-11-30: 집으러 내려가기 직전 손목 카메라 확인 (robot_control vision_refine · pick_test.execute_pick).
#   물건 위 촬영 자세 → 깊이 1장 → 물건이 그 자리에 있는지 · 위치 · 각도 보정. 물건이 없으면 VISION_FAILED
#   → 계획이 GRASP_FAILED 로 받아 다시 인식. auto = 실물 로봇 + 카메라 켜짐이면 on (손목 카메라가 기본 눈)
VISION_MODES = ("auto", "on", "off")


def vision_mode(args: dict) -> str:
    return str(args.get("vision") or "auto").strip().lower()


def vision_on(sw: dict, args: dict) -> bool:
    v = vision_mode(args)
    if v == "auto":
        return sw["robot"] == "real" and sw["camera"] == "on"
    return v == "on"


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


FLOW_PORT = 8090
ROBOT_YAML = "@share:robot_control/config/robot.yaml"   # system.launch.py 가 설치 경로로 바꿈


def _has_module(name: str) -> bool:
    import importlib.util
    return importlib.util.find_spec(name) is not None


TRUE_WORDS = ("true", "1", "yes", "on")
FALSE_WORDS = ("false", "0", "no", "off", "")


def truthy(v) -> bool:
    return str(v).strip().lower() in TRUE_WORDS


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
    if sw["perception"] == "real" and sw["camera"] == "off":
        warns.append("perception:=real 인데 camera:=off → RealSense 를 따로 띄워야 함 (/camera/camera/...)")
    g = str(args.get("gripper") or "").strip().lower()
    if g and g not in GRIPPER_MODES:
        raise ValueError(f"gripper 는 {' | '.join(GRIPPER_MODES)}: {g!r}")
    if vision_mode(args) not in VISION_MODES:
        raise ValueError(f"vision 은 {' | '.join(VISION_MODES)}: {vision_mode(args)!r}")
    if vision_on(sw, args) and sw["camera"] == "off":
        warns.append("vision:=on 인데 camera:=off → 손목 카메라 토픽이 없으면 집을 때마다 VISION_FAILED")
    if vision_on(sw, args) and sw["control"] != "robot":
        warns.append("vision:=on 은 control:=robot (pack_server) 에서만 동작")
    if sw["robot"] == "real" and sw["control"] == "robot" and not vision_on(sw, args):
        warns.append("실물인데 vision:=off → 내려가기 전 손목 카메라 확인 없음 (치운 물건을 모름, 잡힘 감지만 남음)")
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
    arm_word = str(args.get("arm", "false")).strip().lower()
    if arm_word not in TRUE_WORDS + FALSE_WORDS:
        warns.append(f"arm:={args.get('arm')} 는 true/false 가 아님 → false 로 봄 (로봇 움직이지 않음). 오타인지 확인")
    if sw["robot"] == "real" and not truthy(args.get("arm", "false")):
        warns.append("robot:=real 이지만 arm:=true 가 없음 → 제어 dry_run (로봇은 움직이지 않음)")
    if sw["confirm"] == "ui" and sw["ui"] == "off":
        warns.append("confirm:=ui 인데 ui:=off → 확인할 화면이 없어 계획이 confirm_timeout_s 뒤 취소됨")
    if (sw["flow_ui"] == "on" or sw["ui"] == "on") and not _has_module("fastapi"):
        warns.append("fastapi 없음 → web_ui · pack_ui 가 안 뜸 (sudo apt install python3-fastapi python3-uvicorn)")
    if sw["flow_ui"] == "on" and sw["ui"] == "on":
        warns.append("flow_ui:=on → 같은 흐름 화면이 web_ui '흐름 · LLM 지휘' 탭(/flow)에도 있음. 따로 띄울 이유가 없으면 끄기")
    if sw["flow_ui"] == "on" and str(args.get("flow_port") or FLOW_PORT) == str(args.get("port") or 8000):
        raise ValueError(f"flow_port 와 port 가 같음: {args.get('port')} (기존 ui 와 새 화면은 다른 포트)")
    root = args.get("repo_root") or find_repo_root(args.get("_search_from", ""))
    if not root and sw["db"] == "real":
        warns.append("저장소 위치를 못 찾음 (repo_root 인자나 COBOT2_ROOT) → db/.env · packing.ttl 경로 없음")
    if sw["perception"] == "real":
        w = model_warning(args, root)
        if w:
            warns.append(w)
    return Setup(mode, sw, truthy(args.get("arm", "false")), root, warns, dict(args))


def model_warning(args: dict, root: str) -> str:
    """perception:=real YOLO 모델 파일이 없으면 경고 (2026-11-30: model_path 를 안 넘겨 robot.yaml 기본
    ~/yolo_models/v6/best.pt 를 찾다가 주문마다 VISION_FAILED). 모델이 어디서 오는지 같이 알려 준다."""
    given = str(args.get("model_path") or "").strip()
    path, where = given, "model_path:="
    if not given:
        where = "model_path 안 줌 → robot.yaml camera_scan.model_path"
        path = _robot_yaml_model_path(root)
        if not path:
            return ""
    full = os.path.expanduser(path)
    if os.path.isfile(full):
        return ""
    return f"YOLO 모델 파일 없음: {full} ({where}) → 인식이 매번 실패. model_path:=<best.pt 전체 경로> 로 실행"


def _robot_yaml_model_path(root: str) -> str:
    if not root:
        return ""
    f = os.path.join(root, "ws", "src", "robot_control", "config", "robot.yaml")
    try:
        import yaml
        with open(f, encoding="utf-8") as fh:
            return str(((yaml.safe_load(fh) or {}).get("camera_scan") or {}).get("model_path") or "")
    except (OSError, ImportError, Exception):  # noqa: BLE001 — 경고용이라 못 읽으면 조용히 넘김
        return ""


def system_check_overrides(s: Setup) -> dict:
    """system_check 파라미터를 같은 스위치에서 정한다 (운영 규칙 7장). 필수 항목 · 기다리는 노드 · 카메라 토픽."""
    sw = s.switches
    req = ["planner"]
    if sw["db"] != "off":
        req.append("db")
    if sw["robot"] != "none":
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
    if sw["flow_ui"] == "on":
        nodes.append("pack_ui")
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
    else:
        out.append(("pack_server", "robot_control", "pack_server"))
    return out


def planner_overrides(s: Setup) -> dict:
    """planner.yaml 위에 덮어쓸 값."""
    sw = s.switches
    p = {
        # db mock = mock_db 서비스로 / real = MongoDB 직접 읽기 (+ db_server 에 저장)
        "db.source": "service" if sw["db"] == "mock" else "mongo",
        "perception.source": "mongo" if sw["perception"] == "mongo" else "service",
        "confirm.required": sw["confirm"] != "auto",
    }
    if sw["perception"] == "mock":
        # mock_perception 시드 자리(12 cm 간격)는 실제 작업대 배치가 아님 → 겹침 검사는 경고만 (2026-11-29 실행에서 TABLE_LAYOUT_INVALID)
        p["table.check"] = "warn"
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
              "config": ("packing_planner", "config/planner.yaml"), "params": planner_overrides(s)}]
    for name, pkg, exe in _part_nodes(s):
        n = {"name": name, "package": pkg, "executable": exe, "params": {}}
        if name == "db_server" and s.repo_root:
            n["params"] = {"ontology_path": os.path.join(s.repo_root, REPO_MARKER),
                           "env_file": os.path.join(s.repo_root, "db", ".env")}
        elif name == "perception":
            if args.get("model_path"):
                n["params"] = {"model_path": args["model_path"]}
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
                           "vision": "true" if vision_on(sw, args) else "false",
                           # 에뮬레이터는 set_tcp 를 건너뜀 (robot_test.launch.py 와 같음)
                           **({"tcp": "none"} if sw["robot"] == "virtual" else {})}
        nodes.append(n)
    if sw["confirm"] == "popup":
        nodes.append({"name": "plan_confirm_popup", "package": "packing_planner", "executable": "confirm_popup",
                      "params": {}})
    if sw["voice"] == "on":
        # 2026-11-29 개선 2: "네, 말씀하세요." 도 소리로. 엔진은 안내 방송과 같게 (announce:=off 여도 음성 대답은 auto)
        nodes.append({"name": "voice_order_node", "package": "voice_processing", "executable": "voice_order",
                      "params": {"tts_backend": voice_tts(sw)}})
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
        ui_args += flow_args(s, args)          # 흐름 · LLM 지휘 탭 (pack_ui 를 /flow 에, 같은 프로세스)
        ui_args += ["--run", run_info(s, args)]   # 화면 머리의 모드 표시 · 개발자 '실행 설정' (2026-11-30 UI 개선)
        env = {"UI_DEV_PIN": args["dev_pin"]} if args.get("dev_pin") else {}
        nodes.append({"name": "web_ui", "package": "ui", "executable": "web_ui", "params": {},
                      "arguments": ui_args, "env": env})
    if sw["flow_ui"] == "on":
        nodes.append(flow_ui_node(s, args))
    if args.get("core") == "new":
        nodes = [n for n in nodes if n["name"] not in OLD_CORE] + [pack_ros_node(s, args)]
    return nodes


# core:=new (12-01 새 구조 S6): 계획 · 인지 · 제어 서버 대신 pack_ros 한 노드 (지휘 + speedl). DB · UI · 음성은 그대로
OLD_CORE = {"planner", "perception", "fake_perception", "mock_perception", "pack_server", "pack_sim_server",
            "mock_control", "plan_confirm_popup"}


def pack_ros_node(s: Setup, args: dict) -> dict:
    """robot:=real → 실물 카메라 · RG2 (world real), 그 밖 → 에뮬레이터 팔 + 가상 물건 (world mirror). arm 없으면 보내지 않음."""
    real = s.switches["robot"] == "real"
    params = {"world": "real" if real else "mirror", "armed": not s.dry_run}
    if args.get("model_path"):
        params["model_path"] = args["model_path"]
    n = {"name": "pack_ros", "package": "pack_ros", "executable": "node", "params": params}
    if real and yolo_python(args):
        n["prefix"] = yolo_python(args)        # 검출 모델(rfdetr)이 있는 가상환경 파이썬
    return n


def run_info(s: Setup, args: dict) -> str:
    """web_ui 에 넘길 실행 정보 JSON: 모드 · 층별 스위치 · 경고 · 로봇 주소 (화면은 이것으로 MOCK/SIM/REAL 과
    '이 모드에서 안 씀' 을 정한다). 비밀값(dev_pin 등)은 넣지 않는다."""
    return json.dumps({"mode": s.mode, "switches": s.switches, "arm": s.arm, "dry_run": s.dry_run,
                       "host": args.get("host") or "", "model_path": args.get("model_path") or "",
                       "vel": str(args.get("vel") or 30),
                       "vision": vision_on(s.switches, args), "gripper": gripper_mode(s.switches, args) or "robot.yaml",
                       "warnings": list(s.warnings)}, ensure_ascii=False)


def flow_args(s: Setup, args: dict) -> list[str]:
    """pack_ui 실물 시작값 판단(pack_core.profile)에 넘길 launch 값. web_ui(/flow) 와 따로 띄우는 pack_ui 가 같이 씀.

    robot · arm · vel · model_path 를 넘기는 이유: '실물인지 · 움직이는지 · 속도 인자가 실물에 들어가는지 ·
    모델 파일이 있는지' 를 보고 제안값을 고친다 (그냥 넣지 않음)."""
    a = ["--robot", s.switches["robot"], "--arm", "true" if s.arm else "false",
         "--vel", str(args.get("vel") or 30), "--robot-yaml", ROBOT_YAML]
    if args.get("model_path"):
        a += ["--model-path", args["model_path"]]
    if s.repo_root:
        a += ["--repo-root", s.repo_root]
    return a


def flow_ui_node(s: Setup, args: dict) -> dict:
    """새 구조 화면. 실물 시작값 판단(pack_core.profile)에 launch 인자 · robot.yaml 을 그대로 넘긴다.

    robot · arm · vel · model_path 를 넘기는 이유: pack_ui 가 '실물인지 · 움직이는지 · 속도 인자가 실물에 들어가는지 ·
    모델 파일이 있는지' 를 보고 제안값을 고친다 (그냥 넣지 않음). 화면은 ros 토픽(지금 시스템 + /pack/flow)을 보여 줌."""
    a = ["--host", args.get("ui_host") or "127.0.0.1", "--port", str(args.get("flow_port") or FLOW_PORT),
         "--source", "ros", *flow_args(s, args)]
    env = {"UI_DEV_PIN": args["dev_pin"]} if args.get("dev_pin") else {}
    return {"name": "pack_ui", "package": "pack_ui", "executable": "server", "params": {}, "arguments": a,
            "env": env}


def summary(s: Setup) -> str:
    sw = s.switches
    return (f"[cobot2_bringup] mode={s.mode} " + " ".join(f"{k}={v}" for k, v in sw.items())
            + f" gripper={gripper_mode(sw, s.args) or 'robot.yaml'}"
            + f" vision={'on' if vision_on(sw, s.args) else 'off'}"
            + f" dry_run={s.dry_run} repo_root={s.repo_root or '-'}")

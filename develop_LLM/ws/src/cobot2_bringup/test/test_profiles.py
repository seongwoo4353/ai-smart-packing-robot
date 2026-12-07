"""통합 launch 규칙 시험 (docs/실행/launch_운영규칙.md). ROS 없이 profiles.py 만, 마지막 시험은 launch 를 실제로 펼쳐 본다."""
import json
import os

import pytest

from cobot2_bringup.profiles import PROFILES, find_repo_root, plan_nodes, resolve, summary, system_check_overrides

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
SERVERS = {   # 이름 하나에 서버 하나: 같은 이름을 내는 노드들
    "/pack": {"mock_control", "pack_sim_server", "pack_server"},
    "/perception/objects": {"mock_perception", "fake_perception", "perception"},
    "/db": {"mock_db", "db_server"},
}


def names(mode, **kw):
    s = resolve({"mode": mode, "repo_root": REPO, **kw})
    return s, [n["name"] for n in plan_nodes(s, {})]


@pytest.mark.parametrize("mode", list(PROFILES))
def test_one_server_per_name(mode):
    _, ns = names(mode)
    for name, providers in SERVERS.items():
        assert len([n for n in ns if n in providers]) == 1, (mode, name, ns)
    assert len(ns) == len(set(ns))


def test_mock_uses_fakes_and_service_db():
    s, ns = names("mock")
    assert {"mock_perception", "mock_db", "mock_control", "planner", "web_ui", "system_check"} <= set(ns)
    assert "plan_confirm_popup" not in ns and "voice_order_node" not in ns
    planner = plan_nodes(s, {})[0]
    assert planner["params"]["db.source"] == "service" and planner["params"]["confirm.required"] is False


def test_real_uses_db_server_robot_control_popup_and_voice():
    s, ns = names("real")
    assert {"db_server", "pack_server", "perception", "voice_order_node", "web_ui"} <= set(ns)
    assert "fake_perception" not in ns
    assert "plan_confirm_popup" not in ns                       # 기본 confirm:=ui (웹 화면에서 네/아니오)
    nodes = {n["name"]: n for n in plan_nodes(s, {})}
    assert nodes["planner"]["params"]["db.source"] == "mongo" and nodes["planner"]["params"]["confirm.required"] is True
    assert nodes["planner"]["params"]["db.env_file"] == os.path.join(REPO, "db", ".env")
    assert nodes["db_server"]["params"]["ontology_path"].endswith("data/ontology/packing.ttl")


def test_real_robot_does_not_move_without_arm():
    s, _ = names("real")
    assert s.dry_run is True and any("arm:=true" in w for w in s.warnings)
    s2, _ = names("real", arm="true")
    assert s2.dry_run is False
    pack = next(n for n in plan_nodes(s2, {}) if n["name"] == "pack_server")
    assert pack["params"]["dry_run"] is False


def test_sim_moves_emulator_and_skips_tcp():
    s, _ = names("sim")
    pack = next(n for n in plan_nodes(s, {}) if n["name"] == "pack_server")
    assert pack["params"] == {"dry_run": False, "tcp": "none", "vision": "false"}


def test_switch_overrides_mode_default():
    s, ns = names("real", control="sim", voice="off", db="mock")
    assert "pack_sim_server" in ns and "pack_server" not in ns and "voice_order_node" not in ns and "mock_db" in ns
    with pytest.raises(ValueError):
        resolve({"mode": "real", "control": "banana"})
    with pytest.raises(ValueError):
        resolve({"mode": "demo"})


def test_old_true_false_args_still_work():
    assert resolve({"mode": "mock", "voice": "true"}).switches["voice"] == "on"


def test_system_check_follows_switches():
    mock = system_check_overrides(resolve({"mode": "mock", "repo_root": REPO}))
    assert set(mock["required_checks"]) == {"planner", "db"}
    assert "mock_db" in mock["nodes.expected"] and "web_ui" in mock["nodes.expected"]
    real = system_check_overrides(resolve({"mode": "real", "repo_root": REPO}))
    assert {"robot", "joint_states", "camera", "voice", "llm", "mic"} <= set(real["required_checks"])
    assert real["camera.color_topic"] == "/camera/camera/color/image_raw"    # robot_control robot.yaml 과 같음
    no_cam = system_check_overrides(resolve({"mode": "real", "camera": "off", "voice": "off"}))
    assert "camera" not in no_cam["required_checks"] and "voice" not in no_cam["required_checks"]


def test_repo_root_from_env_or_marker(tmp_path):
    assert find_repo_root(os.path.dirname(__file__), env={}) == REPO
    assert find_repo_root("/", env={"COBOT2_ROOT": str(tmp_path)}) == str(tmp_path)
    assert find_repo_root(str(tmp_path), env={}) == ""


@pytest.mark.parametrize("mode", list(PROFILES))
def test_launch_file_expands(mode):
    """system.launch.py 의 _setup 을 실제로 돌린다 (설치된 패키지 share 가 있어야 함, 없으면 건너뜀)."""
    pytest.importorskip("launch_ros")
    import importlib.util
    from ament_index_python.packages import PackageNotFoundError
    from launch import LaunchContext
    from launch_ros.actions import Node
    path = os.path.join(os.path.dirname(__file__), "..", "launch", "system.launch.py")
    spec = importlib.util.spec_from_file_location("system_launch", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ctx = LaunchContext()
    for k, v in mod.ARGS:
        ctx.launch_configurations[k] = v
    ctx.launch_configurations.update({"mode": mode, "repo_root": REPO})
    try:
        actions = mod._setup(ctx)
    except PackageNotFoundError as e:
        pytest.skip(f"설치 안 된 패키지: {e}")
    nodes = [a for a in actions if isinstance(a, Node)]
    assert {n.node_executable for n in nodes} >= {"planner", "manual_control", "web_ui"}


def test_confirm_popup_and_ui_off_warning():
    _, ns = names("real", confirm="popup")
    assert "plan_confirm_popup" in ns
    s = resolve({"mode": "real", "confirm": "ui", "ui": "off", "repo_root": REPO})
    assert any("ui:=off" in w for w in s.warnings)


def test_voice_node_speaks_with_announce_engine():
    """2026-11-29 개선 2: 음성 노드 대답("네, 말씀하세요.")도 TTS — 안내 방송 엔진과 같게, 꺼져 있으면 auto."""
    def voice(**kw):
        s = resolve({"mode": "real", "repo_root": REPO, **kw})
        return [n for n in plan_nodes(s, {}) if n["name"] == "voice_order_node"][0]["params"]
    assert voice() == {"tts_backend": "auto"}
    assert voice(announce="edge") == {"tts_backend": "edge"}
    assert voice(announce="console") == {"tts_backend": "console"}
    assert voice(announce="off") == {"tts_backend": "auto"}


def test_announcer_switch():
    off = plan_nodes(resolve({"mode": "mock"}), {})
    assert "announcer" not in [n["name"] for n in off]
    s = resolve({"mode": "sim"})
    a = [n for n in plan_nodes(s, {}) if n["name"] == "announcer"][0]
    assert a["package"] == "ui" and a["params"] == {"tts": "auto", "confirm_required": True}
    assert "announcer" in system_check_overrides(s)["nodes.expected"]
    a = [n for n in plan_nodes(resolve({"mode": "mock", "announce": "console"}), {}) if n["name"] == "announcer"][0]
    assert a["params"] == {"tts": "console", "confirm_required": False}


def test_mock_perception_table_check_warn_only():
    from cobot2_bringup.profiles import planner_overrides
    assert planner_overrides(resolve({"mode": "mock"}))["table.check"] == "warn"
    assert "table.check" not in planner_overrides(resolve({"mode": "sim"}))     # fake = 작업대 실측 자리 → error 유지



def test_real_perception_uses_yolo_python_and_model_path(tmp_path):
    py = tmp_path / "python"
    py.write_text("")
    s = resolve({"mode": "real", "repo_root": REPO})
    args = {"yolo_python": str(py), "model_path": "~/m/best.pt"}
    p = [n for n in plan_nodes(s, args) if n["name"] == "perception"][0]
    assert p["prefix"] == str(py) and p["params"] == {"model_path": "~/m/best.pt"}
    # 가상환경이 없으면 시스템 파이썬 그대로 + 경고, model_path 가 비면 robot.yaml 기본값
    s = resolve({"mode": "real", "repo_root": REPO, "yolo_python": str(tmp_path / "none")})
    p = [n for n in plan_nodes(s, {"yolo_python": str(tmp_path / "none")}) if n["name"] == "perception"][0]
    assert "prefix" not in p and p["params"] == {}
    assert any("yolo_python" in w for w in s.warnings)
    # 다른 인지(mock · fake)는 손대지 않음
    m = [n for n in plan_nodes(resolve({"mode": "mock"}), args) if n["name"] == "mock_perception"][0]
    assert "prefix" not in m


def test_finger_push_switch_goes_to_pack_server():
    """2026-11-29 개선 4: finger_push:=line | force → pack_server 파라미터, 기본은 안 넘김 (off)."""
    def ps(args):
        s = resolve({"mode": "real", "repo_root": REPO, **args})
        return s, [n for n in plan_nodes(s, args) if n["name"] == "pack_server"][0]["params"]
    assert "finger_push" not in ps({})[1]
    assert ps({"finger_push": "line"})[1]["finger_push"] == "line"
    assert ps({"finger_push": "FORCE"})[1]["finger_push"] == "force"
    with pytest.raises(ValueError):
        resolve({"mode": "real", "repo_root": REPO, "finger_push": "maybe"})
    s = resolve({"mode": "real", "repo_root": REPO, "control": "sim", "finger_push": "line"})
    assert any("finger_push" in w for w in s.warnings)


def test_real_robot_uses_real_gripper_unless_overridden():
    def ps(mode, args):
        s = resolve({"mode": mode, "repo_root": REPO, **args})
        return s, [n for n in plan_nodes(s, args) if n["name"] == "pack_server"][0]["params"]
    s, p = ps("real", {})
    assert p["gripper_mode"] == "modbus"                       # 실물: 실제 RG2 (robot.yaml mode: virtual 을 덮어씀)
    s, p = ps("real", {"gripper": "digital"})
    assert p["gripper_mode"] == "digital"
    s, p = ps("real", {"gripper": "virtual"})
    assert p["gripper_mode"] == "virtual" and any("gripper" in w for w in s.warnings)
    s, p = ps("sim", {})
    assert "gripper_mode" not in p                             # 에뮬레이터: robot.yaml 그대로 (virtual)
    with pytest.raises(ValueError):
        resolve({"mode": "real", "gripper": "onrobot"})



def test_real_robot_checks_with_wrist_camera_before_grasp():
    """2026-11-30: 치운 물건을 모르고 빈손으로 놓음 → 실물은 내려가기 전 손목 카메라 확인이 기본."""
    def ps(mode, args):
        s = resolve({"mode": mode, "repo_root": REPO, **args})
        return s, [n for n in plan_nodes(s, args) if n["name"] == "pack_server"][0]["params"]
    s, p = ps("real", {})
    assert p["vision"] == "true" and "vision=on" in summary(s)
    s, p = ps("real", {"vision": "off"})
    assert p["vision"] == "false" and any("vision:=off" in w for w in s.warnings)
    s, p = ps("real", {"camera": "off"})
    assert p["vision"] == "false"                              # auto: 카메라 없으면 끔
    s, p = ps("sim", {})
    assert p["vision"] == "false"
    s, p = ps("sim", {"vision": "on"})
    assert p["vision"] == "true"
    with pytest.raises(ValueError):
        resolve({"mode": "real", "vision": "maybe"})

def _opts(a):
    out, i = {}, 0
    while i < len(a):
        if i + 1 < len(a) and not str(a[i + 1]).startswith("--"):
            out[a[i]] = a[i + 1]
            i += 2
        else:
            out[a[i]] = True
            i += 1
    return out


def test_web_ui_hosts_flow_tab_with_real_launch_args():
    """2026-11-30 통합: web_ui 하나에 흐름 · LLM 지휘 탭(/flow). 실물 시작값 판단 인자를 web_ui 에 넘기고, pack_ui 는 따로 안 띄움."""
    args = {"mode": "mock", "repo_root": REPO, "host": "192.168.1.100", "arm": "true",
            "model_path": "/m/best.pt", "dev_pin": "1234"}
    s = resolve(args)
    ns = plan_nodes(s, args)
    assert "pack_ui" not in [x["name"] for x in ns]
    ui = [x for x in ns if x["name"] == "web_ui"][0]
    opt = _opts(ui["arguments"])
    assert opt["--port"] == "8000" and opt["--robot"] == "none" and opt["--model-path"] == "/m/best.pt"
    assert opt["--arm"] == "true"                     # 판단은 pack_core.profile 이 robot 과 같이 봄 (none → 움직이지 않음)
    assert opt["--robot-yaml"].startswith("@share:robot_control/") and opt["--repo-root"] == REPO
    assert ui["env"] == {"UI_DEV_PIN": "1234"}
    run = json.loads(opt["--run"])                    # 화면 모드 표시 · 개발자 '실행 설정'
    assert run["mode"] == "mock" and run["switches"]["robot"] == "none" and run["host"] == "192.168.1.100"
    assert "1234" not in opt["--run"]                 # PIN 은 넣지 않음
    for m in PROFILES:
        assert resolve({"mode": m}).switches["flow_ui"] == "off"


def test_arm_typo_warns():
    s = resolve({"mode": "mock", "arm": "flase"})
    assert not s.arm and any("arm:=flase" in w for w in s.warnings)
    assert not any("arm:=" in w for w in resolve({"mode": "mock", "arm": "false"}).warnings)


def test_flow_ui_gets_real_launch_args():
    """따로 띄우는 pack_ui (flow_ui:=on): 실물 시작값 판단에 쓸 인자(robot · arm · vel · model_path · robot.yaml · repo_root)."""
    args = {"mode": "real", "repo_root": REPO, "arm": "true", "host": "192.168.1.100",
            "model_path": "/m/best.pt", "dev_pin": "77", "flow_ui": "on"}
    s = resolve(args)
    n = [x for x in plan_nodes(s, args) if x["name"] == "pack_ui"][0]
    a = n["arguments"]
    opt = {a[i]: a[i + 1] for i in range(0, len(a) - 1, 2)}
    assert opt["--source"] == "ros" and opt["--robot"] == "real" and opt["--arm"] == "true"
    assert opt["--port"] == "8090" and opt["--host"] == "127.0.0.1" and opt["--model-path"] == "/m/best.pt"
    assert opt["--robot-yaml"].startswith("@share:robot_control/") and opt["--repo-root"] == REPO
    assert n["env"] == {"UI_DEV_PIN": "77"}
    assert "pack_ui" in system_check_overrides(s)["nodes.expected"]
    assert "pack_ui" not in [x["name"] for x in plan_nodes(resolve({**args, "flow_ui": "off"}), args)]
    with pytest.raises(ValueError):
        resolve({**args, "flow_port": "8000"})


def test_real_perception_warns_when_model_file_missing(tmp_path):
    """2026-11-30: model_path 를 안 넘겨 robot.yaml 기본(~/yolo_models/v6/best.pt)을 찾다가 주문마다 실패."""
    s = resolve({"mode": "real", "repo_root": REPO, "model_path": str(tmp_path / "none.pt")})
    assert any("YOLO 모델 파일 없음" in w for w in s.warnings)
    pt = tmp_path / "best.pt"
    pt.write_bytes(b"x")
    s = resolve({"mode": "real", "repo_root": REPO, "model_path": str(pt)})
    assert not any("YOLO 모델" in w for w in s.warnings)
    s = resolve({"mode": "mock", "repo_root": REPO})
    assert not any("YOLO 모델" in w for w in s.warnings)


def test_core_new_replaces_planner_perception_pack_server_with_pack_ros():
    s, _ = names("real", arm="true")
    nodes = {n["name"]: n for n in plan_nodes(s, {"core": "new", "model_path": "/m.pth"})}
    assert "pack_ros" in nodes
    assert not {"planner", "perception", "pack_server", "plan_confirm_popup"} & set(nodes)
    assert {"db_server", "web_ui"} <= set(nodes)
    p = nodes["pack_ros"]["params"]
    assert p["world"] == "real" and p["armed"] is True and p["model_path"] == "/m.pth"


def test_core_new_sim_mirrors_emulator_and_old_is_default():
    s, _ = names("sim")
    nodes = {n["name"]: n for n in plan_nodes(s, {"core": "new"})}
    assert nodes["pack_ros"]["params"]["world"] == "mirror"
    s2, _ = names("real")                                              # arm 없음 → 보내지 않음
    assert {n["name"]: n for n in plan_nodes(s2, {"core": "new"})}["pack_ros"]["params"]["armed"] is False
    assert "pack_ros" not in {n["name"] for n in plan_nodes(s2, {})}   # core 없으면 예전 구조

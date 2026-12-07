"""tcp_motion: /pack 작업 → TCP 경유점 (ROS 없이)."""
import math

import pytest

from packing_planner.grasp import SceneObj
from packing_planner.motion_tasks import tasks_from_plan
from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
from packing_planner.planner import PlannerConfig, create_plan
from packing_planner.sim_scene import inventory_to_scene
from pack_control_sim.tcp_motion import ControlConfig, plan_all, tcp_yaw

P = load_product_seed(*seed_paths())
B = load_box_seed(seed_paths()[0])
CFG = PlannerConfig()
BP = (CFG.box_pose.x, CFG.box_pose.y, CFG.box_pose.z, CFG.box_pose.yaw)


def _motions(inv, box="B002", ccfg=ControlConfig()):
    objs, _ = inventory_to_scene(inv, P)
    shelf = [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, 0.0, quat=o.quat) for o in objs]
    order = {}
    for o in objs:
        order[o.product_id] = order.get(o.product_id, 0) + 1
    res = create_plan(order, shelf, P, B, CFG, "simple", box)
    assert res.success, res.message
    tasks = tasks_from_plan(res, CFG.box_pose)
    return res, tasks, plan_all(tasks, BP, res.box.inner_mm, ccfg)


def test_normal_item_sequence_and_heights():
    res, tasks, ms = _motions({"마이쮸": 1}, "B001")
    names = [s.name for s in ms[0].steps]
    assert names == ["open", "pre_grasp", "grasp", "close", "lift", "pre_place", "place", "open", "retreat",
                     "close_idle"]
    mv = {s.name: s for s in ms[0].steps if s.kind == "move"}
    # 마이쮸 실측 높이 12: 파지 깊이 7.2 → 집기 z = 작업면 34 + (12 − 7.2) = 38.8mm, 놓기 z = 4.8 + 2 = 6.8mm
    assert mv["grasp"].posx[2] == pytest.approx(38.8)
    assert mv["place"].posx[2] == pytest.approx(6.8)
    assert mv["pre_grasp"].posx[2] == mv["lift"].posx[2] > mv["grasp"].posx[2]
    assert all(s.posx[4] == pytest.approx(180.0) for s in mv.values())          # 툴이 아래를 향함
    grip = [s for s in ms[0].steps if s.kind == "gripper"]
    # 2026-11-28: DB 너비 31 + 20 = 51 로 열고 → 31 로 쥠 → 놓을 때 51 → 물러난 뒤 닫음(0)
    assert [g.width_mm for g in grip] == [51.0, 31.0, 51.0, 0.0]


def test_db_packable_set_all_reachable():
    """DB 실측: 빼빼로 · 오레오 · 마이쮸 → 2호(B002), 모든 경유점 도달 범위 안."""
    res, tasks, ms = _motions({"빼빼로": 1, "오레오": 1, "마이쮸": 1}, "B002")
    assert all(not m.unreachable_step for m in ms) and len(ms) == 3
    assert all(s.posx[2] > 0 for m in ms for s in m.steps if s.kind == "move")


def test_pushed_item_sequence():
    """밀어서 눕히기 (멈춤턱): 세워 둔 오레오(높이 222)는 어느 상자에도 안 들어가서 멈춤턱에서 밀어 눕힌 뒤(높이 52) 2호에."""
    import math as m
    from dataclasses import replace
    from packing_planner.transforms import BoxPose
    up = (0.0, m.sin(-m.pi / 4), 0.0, m.cos(m.pi / 4))         # 상품 x 축(길이 222)이 위로
    shelf = [SceneObj("I1", "P002", 0.95, 0.25, -0.20, 0.034 + 0.111, 0.0, quat=up)]
    cfg = replace(CFG, box_pose=BoxPose(0.25, -0.20, 0.0, 0.0))
    r = create_plan({"P002": 1}, shelf, P, B, cfg, "simple", "B002")
    assert r.success and r.items[0].placement.tipped, r.message
    tasks = tasks_from_plan(r, cfg.box_pose)
    ms = plan_all(tasks, (0.25, -0.20, 0.0, 0.0), r.box.inner_mm)
    pep = ms[0]
    names = [s.name for s in pep.steps]
    for n in ("station_place", "push_start", "push_end", "perceive", "re_grasp", "place"):
        assert n in names
    mv = {s.name: s for s in pep.steps if s.kind == "move"}
    assert mv["push_start"].posx[2] == mv["push_end"].posx[2]                    # 수평으로 밀기
    assert mv["push_end"].posx[0] > mv["push_start"].posx[0]                     # 미는 방향 +x (station yaw 0)
    # 눕힌 오레오(높이 52)를 상자 바닥에: 놓기 z = 0 + (52 − 20) + 2 = 34
    assert mv["place"].posx[2] == pytest.approx(34.0)


def test_out_of_reach_detected():
    far = ControlConfig(reach_max_mm=300.0)
    _, _, ms = _motions({"마이쮸": 1}, "B001", far)
    assert ms[0].unreachable_step != ""


def test_finger_axis_offset():
    assert tcp_yaw(math.pi / 2, ControlConfig(finger_axis="y")) == pytest.approx(0.0)
    assert tcp_yaw(math.pi / 2, ControlConfig(finger_axis="x")) == pytest.approx(math.pi / 2)


def test_shelf_to_base_offset_moves_all_points():
    _, _, a = _motions({"마이쮸": 1}, "B001")
    _, _, b = _motions({"마이쮸": 1}, "B001", ControlConfig(shelf_to_base=(0.1, 0.0, 0.0, 0.0), reach_max_mm=900))
    pa = [s.posx for s in a[0].steps if s.kind == "move"]
    pb = [s.posx for s in b[0].steps if s.kind == "move"]
    assert all(q[0] == pytest.approx(p[0] + 100.0) and q[1] == pytest.approx(p[1]) for p, q in zip(pa, pb))


def test_pie_push_down_sequence():
    """몽쉘(DB 실측 235×202×58): 두께 58 을 쥐고 세워서(높이 202) 2-1호 자리 끝에 놓고, 상자 벽보다 높은 곳을 밀어 눕힘."""
    from dataclasses import replace
    from packing_planner.planner import plan_in_boxes
    from packing_planner.transforms import BoxPose
    cfg = replace(CFG, box_pose=BoxPose(0.30, -0.25, 0.0, 0.0))
    objs, _ = inventory_to_scene({"몽쉘": 1}, P)
    shelf = [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, 0.0, quat=o.quat) for o in objs]
    r = plan_in_boxes({"P004": 1}, shelf, P, B, cfg)
    assert r.success and r.box.box_id == "B003"
    t = tasks_from_plan(r, cfg.box_pose)[0]
    assert t.place_method == "push_down" and t.grip_axis_on_object == "height" and t.grip_width_mm == 58
    m = plan_all([t], (0.30, -0.25, 0.0, 0.0), r.box.inner_mm)[0]
    assert not m.unreachable_step
    names = [s.name for s in m.steps]
    assert names[-5:] == ["close", "push_pre", "push_start", "push_end", "push_retreat"]
    mv = {s.name: s for s in m.steps if s.kind == "move"}
    # 세운 높이 202, 파지 깊이 20 (작업대 실측 평면 높이라 1mm 안쪽 차이)
    assert mv["grasp"].posx[2] == pytest.approx(34 + 202 - 20, abs=1.0)
    assert mv["place"].posx[2] == pytest.approx(0 + 202 - 20 + 2, abs=1.0)   # 세운 채 상자 바닥에
    assert mv["push_start"].posx[2] > 100                              # 2-1호 벽 높이 100 보다 위를 민다
    assert mv["push_start"].posx[2] == mv["push_end"].posx[2]
    # 두께 58 (DB 높이) + 20 = 78 로 열고 58 을 쥠. 세워 놓을 때 벌림 78
    grips = [g.width_mm for g in m.steps if g.kind == "gripper"]
    assert grips[:3] == [78.0, 58.0, 78.0]



def test_dsr_init_not_name_mangled():
    """클래스 안에서 DR_init.__dsr__id 로 쓰면 name mangling 으로 두산 라이브러리가 못 읽는다 (2026-11-28 가상 로봇에서 발견)."""
    import pathlib
    import re
    src = (pathlib.Path(__file__).parents[1] / "pack_control_sim" / "pack_sim_server.py").read_text(encoding="utf-8")
    assert not re.search(r"DR_init\.__dsr__\w+\s*=", src)
    for k in ("__dsr__id", "__dsr__model", "__dsr__node"):
        assert f'setattr(DR_init, "{k}"' in src



def test_gripper_commands_for_onrobot():
    """gripper.mode = onrobot: 벌리기 = 그 폭, 쥐기 = 폭 − squeeze, 0 = 끝까지 닫기 (0.1mm · 0.1N 단위)."""
    from types import SimpleNamespace as NS
    from pack_control_sim.pack_sim_server import PackSimServer
    calls = []
    rg = NS(move_gripper=lambda w, f: calls.append(("move", w, f)), close_gripper=lambda f: calls.append(("close", f)))
    params = {"gripper.force_n": 20.0, "gripper.squeeze_mm": 5.0, "gripper.settle_s": 0.0}
    fake = NS(_rg=rg, get_parameter=lambda n: NS(value=params[n]), get_logger=lambda: NS(info=lambda *_: None),
              _wait_gripper=lambda: None)
    PackSimServer._gripper(fake, 110.0)
    PackSimServer._gripper(fake, 31.0, closing=True)
    PackSimServer._gripper(fake, 0.0, closing=True)
    assert calls == [("move", 1100, 200), ("move", 260, 200), ("close", 200)]


def test_robot_test_launch_parses():
    import importlib.util
    import pathlib
    p = pathlib.Path(__file__).parents[1] / "launch" / "robot_test.launch.py"
    spec = importlib.util.spec_from_file_location("robot_test_launch", p)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()
    names = {e.name for e in ld.entities if hasattr(e, "name")}
    assert {"mode", "host", "gripper", "box_x", "vel"} <= names


def test_finger_axis_x_matches_real_robot_formula():
    """2026-11-28 실물 (observe_pick.py): 아래 보는 자세에서 도구 x 방향 = (A − C) + 180°, 손가락은 도구 x 로 닫힘.
    → 손가락이 닫히는 선이 베이스 yaw d 이면 posx 의 (A − C) ≡ d − 180 (mod 180, 평행 그리퍼라 180° 대칭)."""
    import math
    from pack_control_sim.tcp_motion import ControlConfig, _move, tcp_yaw
    cfg = ControlConfig()
    assert cfg.finger_axis == "x"
    for d in (0.0, 30.0, 90.0, -45.0):
        st = _move("t", (0.4, -0.2, 0.2), tcp_yaw(math.radians(d), cfg), cfg)
        a, b, c = st.posx[3:6]
        assert abs(abs(b) - 180.0) < 1e-6
        diff = ((a - c) - (d - 180.0)) % 180.0
        assert min(diff, 180.0 - diff) < 1e-6


def test_gripper_waits_and_detects_grip():
    """onrobot: 명령 뒤 busy 비트가 꺼질 때까지 기다리고, '잡힘' 비트로 잡았는지 본다."""
    from types import SimpleNamespace as NS
    from pack_control_sim.pack_sim_server import PackSimServer
    status = iter([[1, 0], [1, 0], [0, 1]])
    calls = []
    rg = NS(move_gripper=lambda w, f: calls.append(("move", w, f)), close_gripper=lambda f: None,
            get_status=lambda: next(status, [0, 1]))
    params = {"gripper.force_n": 10.0, "gripper.squeeze_mm": 3.0, "gripper.settle_s": 0.0, "gripper.timeout_s": 2.0}
    log = NS(info=lambda *_: None, warn=lambda *_: None)
    fake = NS(_rg=rg, get_parameter=lambda n: NS(value=params[n]), get_logger=lambda: log)
    fake._wait_gripper = lambda: PackSimServer._wait_gripper(fake)
    PackSimServer._gripper(fake, 52.0, closing=True)
    assert calls == [("move", 490, 100)]                                      # 52 − 3 = 49mm, 10N
    assert PackSimServer._gripped(fake) is True
    fake._rg = NS(get_status=lambda: [0, 0])
    assert PackSimServer._gripped(fake) is False
    fake._rg = None
    assert PackSimServer._gripped(fake) is True                               # 그리퍼 없음(log) 이면 확인 생략


def test_robot_test_launch_gripper_auto():
    import pathlib
    src = (pathlib.Path(__file__).parents[1] / "launch" / "robot_test.launch.py").read_text(encoding="utf-8")
    assert '("gripper", "auto")' in src and '"onrobot" if a["mode"] == "real" else "log"' in src
    assert '("box_x", "")' in src and '"box.use_db_corners": True' in src      # 기본: 상자마다 DB corners 자리


@pytest.mark.parametrize("over", [{}, {"mode": "real", "host": "192.168.1.100", "box_x": "0.3", "box_y": "0.1",
                                       "perception": "mongo", "gripper": "log"},
                                  {"control": "robot", "dry_run": "false", "tcp": "none"},
                                  {"control": "robot", "db_boxes": "false", "box_auto": "false"},
                                  {"control": "robot", "perception": "camera", "realsense": "false"},
                                  {"control": "robot", "perception": "real", "realsense": "false"}])
def test_robot_test_launch_setup_runs(over):
    """launch 설정 함수(_setup)를 실제로 돌려 본다 (문자열 · 인자 실수 잡기)."""
    import importlib.util
    import pathlib
    from launch import LaunchContext
    p = pathlib.Path(__file__).parents[1] / "launch" / "robot_test.launch.py"
    spec = importlib.util.spec_from_file_location("robot_test_launch2", p)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ctx = LaunchContext()
    for e in mod.generate_launch_description().entities:
        if hasattr(e, "default_value") and hasattr(e, "name"):
            ctx.launch_configurations[e.name] = over.get(e.name, "".join(
                x.perform(ctx) for x in e.default_value) if e.default_value else "")
    try:
        actions = mod._setup(ctx)
    except Exception as e:                                  # 패키지가 설치 안 된 환경만 넘어감
        if "PackageNotFound" in type(e).__name__ or "package" in str(e).lower():
            pytest.skip(f"설치된 패키지 없음: {e}")
        raise
    assert actions


def test_gripper_starts_closed_and_returns_closed():
    """2026-11-28: /pack 서버는 그리퍼를 닫고 시작, 물건마다 열고 → 쥐고 → 놓은 뒤 다시 닫음."""
    import pathlib
    from types import SimpleNamespace as NS
    from pack_control_sim.pack_sim_server import PackSimServer
    src = (pathlib.Path(__file__).parents[1] / "pack_control_sim" / "pack_sim_server.py").read_text(encoding="utf-8")
    assert '"gripper.start_closed": True' in src and "self._gripper(0.0)" in src
    calls = []
    rg = NS(move_gripper=lambda w, f: calls.append(("move", w)), close_gripper=lambda f: calls.append(("close", f)))
    params = {"gripper.force_n": 10.0, "gripper.squeeze_mm": 3.0}
    fake = NS(_rg=rg, get_parameter=lambda n: NS(value=params[n]), get_logger=lambda: NS(info=lambda *_: None),
              _wait_gripper=lambda: None)
    PackSimServer._gripper(fake, 0.0)                         # 시작: 닫기
    assert calls == [("close", 100)]


def test_robot_test_launch_control_robot_uses_robot_control():
    """2026-11-29: control:=robot 이면 pack_sim_server 대신 robot_control pack_server 를 띄운다."""
    import pathlib
    src = (pathlib.Path(__file__).parents[1] / "launch" / "robot_test.launch.py").read_text(encoding="utf-8")
    assert '("robot_control", "pack_server")' in src and '("pack_control_sim", "control_pack_server")' in src
    assert '("control", "sim")' in src and '("dry_run", "false")' in src and '("db_boxes", "false")' in src


def test_control_pack_server_adds_db_boxes_b001_to_b003():
    """시험용 제어 서버: robot.yaml 에 없는 B001 만 DB corners 로 더하고, B002 · B003 실측값은 그대로."""
    pytest.importorskip("packing_planner")
    from pack_control_sim.control_pack_server import add_missing_boxes, db_boxes_for_robot_yaml
    db = db_boxes_for_robot_yaml()
    assert {"B001", "B002", "B003"} <= set(db)
    b1 = db["B001"]
    assert b1["inner_mm"] == [211.0, 180.0, 90.0]
    assert b1["inner_corner_mm"] == pytest.approx([457.1, 138.3], abs=0.2) and b1["yaw_deg"] == pytest.approx(-0.57, abs=0.05)
    assert b1["wall_top_z_mm"] == pytest.approx(b1["floor_z_mm"] + 90.0)
    cfg = {"box": {"id": "B003", "inner_corner_mm": [333.65, 74.22]},
           "other_boxes": {"B002": {"inner_corner_mm": [412.83, 144.68]}}}
    out = add_missing_boxes(cfg, db, log=lambda *_: None)
    assert set(out["other_boxes"]) == {"B001", "B002"}
    assert out["other_boxes"]["B002"] == {"inner_corner_mm": [412.83, 144.68]}     # 실측값 그대로
    assert cfg["other_boxes"] == {"B002": {"inner_corner_mm": [412.83, 144.68]}}   # 원본 dict 안 바뀜


def test_camera_perception_items_to_scene_objects():
    """시험용 카메라 인지: 제어 스캔 결과(ItemSpec) → SceneObject 값. DB ID 로 바꾸고, 높이 = 작업대 + h/2."""
    import math
    from types import SimpleNamespace as NS
    from pack_control_sim.camera_perception import db_id_map, items_to_objects
    cfg = {"table": {"z_mm": 34.5},
           "perception": {"product_aliases": {"P001": "pepero_almond", "P003": "jelly_red", "oreo": "OREO_original"}}}
    assert db_id_map(cfg) == {"pepero_almond": "P001", "jelly_red": "P003"}
    items = [NS(product_id="pepero_almond", kind="pepero", size_mm=(160.0, 85.0, 25.0), center_mm=(653.4, -184.6), yaw_deg=90.0),
             NS(product_id="OREO_original", kind="oreo", size_mm=(220.0, 50.0, 50.0), center_mm=(684.3, -101.0), yaw_deg=0.0)]
    o = items_to_objects(items, cfg)
    assert [d["product_id"] for d in o] == ["P001", ""] and o[1]["class_name"] == "OREO_original"
    assert o[0]["xyz_m"] == pytest.approx((0.6534, -0.1846, (34.5 + 12.5) / 1000))
    assert o[0]["quat"] == pytest.approx((0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)))
    assert o[0]["dims_m"] == pytest.approx((0.160, 0.085, 0.025)) and o[0]["frame_id"] == "shelf"
    assert len({d["instance_id"] for d in o}) == 2


def test_rg2_modbus_works_with_any_pymodbus_unit_keyword():
    """2026-11-29: pymodbus 3.16 은 장치 인자가 device_id → 버전마다 다른 이름을 자동으로 맞춘다."""
    from types import SimpleNamespace as NS
    from pack_control_sim.rg2_modbus import RG2
    calls = []

    class Fake:
        def connect(self):
            return True

        def read_holding_registers(self, address, count=1, device_id=None):
            calls.append(("r", address, device_id))
            return NS(isError=lambda: False, registers=[1056 if address == 267 else 0b10])

        def write_registers(self, address, values, device_id=None):
            calls.append(("w", address, tuple(values), device_id))
            return NS(isError=lambda: False)

    rg = RG2(client=Fake())
    assert rg.get_width() == 105.6
    assert rg.get_status()[:2] == [0, 1]                       # 움직이는 중 아님 · 잡힘
    rg.move_gripper(1500, 900)                                  # 한도로 자름
    rg.close_gripper(100)
    assert calls[-2] == ("w", 0, (400, 1100, 16), 65) and calls[-1] == ("w", 0, (100, 0, 16), 65)


def test_reach_is_horizontal_like_planner():
    """algorithm_modification ③ (2026-11-30): 높이가 거리 검사에 들어가지 않는다."""
    assert ControlConfig().reach_max_mm == 715.0
    for b in ("B001", "B002", "B003"):
        assert not any(mp.unreachable_step for mp in _motions({"마이쮸": 1}, b)[2]), b

"""키 큰 물건을 상자로 옮길 때 거점 대신 벽보다 높이 들기 (2026-12-02). ROS 없이 돈다."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_control.config import load_config                                        # noqa: E402
from robot_control.motion_steps import MOVE_HUB, MotionConfig, pick_place_steps      # noqa: E402
from robot_control.pack_plan import carry_height                                     # noqa: E402
from robot_control.pack_plan import BoxFrame                                         # noqa: E402
from robot_control.task import PickPlaceTask                                         # noqa: E402

SIM = Path(__file__).resolve().parents[2] / "mujoco_sim/config/robot_sim.yaml"
REAL = Path(__file__).resolve().parents[1] / "config/robot.yaml"
WALL_TOP = 34.5 + 150 + 5            # 2호 상자 벽 윗면 (작업대 + 내부 높이 + 바닥)
BOX = (BoxFrame((390.0, 105.0), 39.5, 0.0, WALL_TOP, "test"), (260.0, 170.0))      # 놓을 곳 (520, 190) 이 안에 있는 2호


def task(item_h, grasp_depth, pick_xy=(560.0, -200.0)):
    table = 34.5
    grasp_z = table + item_h - grasp_depth
    down = [180.0, 0.0, 180.0]
    return PickPlaceTask("I1", "P007", poses={
        "pre_grasp": [*pick_xy, table + item_h + 40, *down], "grasp": [*pick_xy, grasp_z, *down],
        "lift": [*pick_xy, table + item_h + 40, *down], "pre_place": [520.0, 190.0, WALL_TOP + 40 + item_h - grasp_depth, *down],
        "place": [520.0, 190.0, 39.5 + item_h - grasp_depth, *down], "retreat": [520.0, 190.0, WALL_TOP + 40, *down]},
        open_width_mm=80, grip_width_mm=65, pick_hub="table_hub", place_hub="box_hub")


def test_tall_item_is_carried_above_the_wall_instead_of_through_the_hub():
    cfg = load_config(str(SIM))
    t = task(121.0, 60.0)
    carry, up, entry, note = carry_height(t, cfg, WALL_TOP, BOX, 65.0)
    hang = t.poses["grasp"][2] - 34.5
    assert carry is not None and carry - hang >= WALL_TOP + 30 and t.poses["lift"][2] <= up <= carry and "거점 대신" in note
    u = entry[1] - BOX[0].corner_mm[1]
    assert -(65 / 2 + 20) - 2 < u < 0                                                # 상자 벽(y=105) 바로 바깥, 물건 반 폭 + 20 mm
    steps = pick_place_steps(t, MotionConfig.from_config(cfg), carry, up, entry)
    hubs = [s for s in steps if s.kind == MOVE_HUB]
    assert [s.label for s in hubs] == ["ⓐ 집는 거점 (table_hub)", "ⓒ 놓는 거점 (box_hub)"]   # 들고 있을 때는 거점을 안 지남
    names = [s.label for s in steps]
    assert names.index("ⓑ 상자 벽보다 높이 들기") < names.index("ⓑ 상자 벽 바로 바깥 (넘는 높이)") < names.index("ⓑ 높이를 지키며 놓을 곳 위로") < names.index("⑤ 놓을 곳 위 접근점 (pre_place)")


def test_low_item_keeps_the_hub_and_real_robot_is_off_by_default():
    cfg = load_config(str(SIM))
    assert carry_height(task(25.0, 15.0), cfg, WALL_TOP)[0] is None                   # 빼빼로: 거점으로 넘어도 벽보다 높음
    assert carry_height(task(121.0, 60.0), load_config(str(REAL)), WALL_TOP) == (None, None, None, "")


def test_far_pick_rises_within_the_arm_limit():
    cfg = load_config(str(SIM))
    carry, up, entry, _ = carry_height(task(121.0, 60.0, pick_xy=(680.0, -150.0)), cfg, WALL_TOP, BOX, 65.0)
    assert carry is not None and up < carry                                           # 먼 곳은 한도까지만 들고, 다가가며 더 오름
    assert abs(entry[0] - 520.0) < 1 and entry[1] < 105                               # 벽 바깥, 놓을 곳에서 벽에 수직 (로봇에 가까운 쪽)

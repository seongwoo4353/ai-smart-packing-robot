"""잡기 폭이 안 맞으면 다른 변으로 다시 집기 (2026-12-02, C). ROS 없이 돈다."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from robot_control.config import load_config                       # noqa: E402
from robot_control.pack_plan import plan_goal                      # noqa: E402
from robot_control.pack_server import GoalRunner                   # noqa: E402
from test_pack import packing_item, plan_msg                       # noqa: E402

SIM = Path(__file__).resolve().parents[2] / "mujoco_sim/config/robot_sim.yaml"


def diget(seq=1, iid="diget_1", center=(130.0, 85.0, 0.0)):
    return packing_item(seq, iid, "Diget", (0.60, -0.20), center, (70.0, 70.0, 106.0), grip_axis_on_object="width",
                        grip_axis_in_box="x", grip_width=70.0)


def goal(items, inner=(260.0, 170.0, 150.0)):
    cfg = load_config(str(SIM))
    return plan_goal(plan_msg(items, inner=inner), cfg), cfg


def test_alternate_grasp_uses_the_other_side():
    g, _ = goal([diget()])
    pick = g.picks[0]
    assert pick.alt is not None
    assert pick.alt.task.grip_width_mm == 70.0 and pick.alt.task.poses["grasp"][3] != pick.task.poses["grasp"][3]   # 손목 90° 다름


def test_no_alternate_when_fingers_would_hit_the_wall():
    g, _ = goal([diget(center=(130.0, 40.0, 0.0))])                    # 상자 y 벽 가까이: y 로 닫으면 손가락이 벽에 닿음
    assert g.picks[0].alt is None and any("다른 변 쥐기 없음" in w for w in g.warnings)


class Robot:
    def __init__(self):
        self.moves = []

    def move_joints_to(self, posj, stage):
        self.moves.append(stage)

    def move_joint_to(self, posx, stage):
        self.moves.append(stage)

    def move_line_to(self, posx, vel, stage, **_):
        self.moves.append(stage)

    def lower_until_contact(self, start, vel, stage):
        self.moves.append(stage)
        return start[2]

    def current_posx(self):
        return [500.0, 0.0, 300.0, 0.0, 180.0, 0.0]

    def check_reachable(self, task):
        pass

    def prepare(self):
        pass

    def move_home(self):
        self.moves.append("home")

    def tool_force(self):
        return [0.0] * 6

    def stop(self):
        pass


class Gripper:
    check_strict = True

    def __init__(self, widths):
        self.widths, self.opened = list(widths), 0

    def open(self, width):
        self.opened += 1

    def grip(self, width, force):
        return self.widths.pop(0)


def test_runner_retries_with_the_other_side_once():
    g, cfg = goal([diget()])
    gripper = Gripper([0.0, 69.0])                                      # 처음엔 빈손, 다른 변으로는 잡힘
    runner = GoalRunner(cfg, Robot(), gripper, None, log=lambda *_: None)
    out = runner.run(g, lambda: False, lambda *a: None)
    assert out.result["success"] and out.result["completed_count"] == 1, out.result


def test_runner_fails_when_both_sides_fail():
    g, cfg = goal([diget()])
    runner = GoalRunner(cfg, Robot(), Gripper([0.0, 0.0]), None, log=lambda *_: None)
    out = runner.run(g, lambda: False, lambda *a: None)
    assert not out.result["success"] and out.result["reason_code"] == "GRASP_FAILED"

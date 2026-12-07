"""실패 · 취소 뒤 home (2026-12-02): 실패면 늘, 취소는 pack.home_after_cancel 이 true 일 때만. ROS 없이 돈다."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_control.config import load_config            # noqa: E402
from robot_control.pack_server import PackServer        # noqa: E402

SIM_CFG = Path(__file__).resolve().parents[2] / "mujoco_sim/config/robot_sim.yaml"


class Log:
    def info(self, *_):
        pass

    error = warn = info


class Robot:
    def __init__(self):
        self.moves = []

    def current_posx(self):
        return [500.0, 0.0, 200.0, 0.0, 180.0, 0.0]

    def move_line_to(self, target, vel, stage):
        self.moves.append(("lift", stage))

    def move_home(self):
        self.moves.append(("home", "home"))


def server(home_after_cancel):
    s = object.__new__(PackServer)
    s._cfg = load_config(str(SIM_CFG))
    s._cfg["pack"]["home_after_cancel"] = home_after_cancel
    s._robot, s._log = Robot(), Log()
    return s


def test_failure_lifts_then_goes_home():
    s = server(False)
    s._go_home(False, failed=True)
    assert s._robot.moves[-1] == ("home", "home") and ("lift", "home") in s._robot.moves


def test_cancel_goes_home_only_when_allowed():
    s = server(False)
    s._go_home(True)
    assert s._robot.moves == []                                     # 실제 로봇 기본: 사람이 멈췄으면 움직이지 않음
    s = server(True)
    s._go_home(True)
    assert s._robot.moves[-1] == ("home", "home")                   # 시뮬: 위로 든 뒤 home

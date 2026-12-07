"""MuJoCo 가상 로봇 시험 (창 없이). mujoco 가 있는 파이썬으로 실행."""
import os
import sys
import threading
import time

import pytest

os.environ.setdefault("MUJOCO_GL", "egl")
pytest.importorskip("mujoco")
import numpy as np                                                                   # noqa: E402
import yaml                                                                          # noqa: E402

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path[:0] = [os.path.join(SRC, p) for p in ("mujoco_sim", "robot_control")]
from mujoco_sim.world import World, rad_to_width, width_to_rad                        # noqa: E402
from robot_control.transforms import posx_to_matrix, tool_down_posx                   # noqa: E402

CFG = yaml.safe_load(open(os.path.join(SRC, "mujoco_sim/config/robot_sim.yaml"), encoding="utf-8"))


@pytest.fixture(scope="module")
def world():
    w = World(os.path.join(SRC, "mujoco_sim/assets"), os.path.join(SRC, "packing_planner/config/mongo_seed.json"),
              CFG["vision"]["T_gripper2camera"], CFG["robot"]["home_j"], speed=1000, log=lambda *_: None)
    threading.Thread(target=w.run, daemon=True).start()
    time.sleep(.3)
    yield w
    w.running = False
    time.sleep(.3)


def test_home_matches_the_real_robot(world):
    assert np.abs(world.fk(CFG["robot"]["home_j"])[:3, 3] - [367.41, 3.06, 219.28]).max() < 5


def test_observe_pose_is_reached(world):
    goal = posx_to_matrix(CFG["camera_scan"]["observe_posx"])
    world.call(world.move_joints, world.ik_best(goal, world.joints()), 60)
    assert np.abs(world.call(world.tcp)[:3, 3] - goal[:3, 3]).max() < 1.0


def test_gripper_width_table():
    assert all(abs(rad_to_width(width_to_rad(w)) - w) < .5 for w in (5, 30, 52, 88, 100))


@pytest.mark.parametrize("pid, width, z", [("P002", 52, 60), ("P004", 70, 110), ("P005", 86, 25), ("P003", 31, 40)])
def test_picks_up_products(world, pid, width, z):
    """z 는 손끝 명령 높이. RG2 는 벌릴수록 손끝이 올라가 넓은 물건은 더 내려간다 (제어는 자동으로 보정)."""
    world.call(world.spawn, [(pid, 560, -150, 90)])
    up, down = (posx_to_matrix(tool_down_posx(560, -150, h, 0)) for h in (200, z))
    world.call(world.open, width + 15)
    world.call(world.move_joints, world.ik_best(up, world.joints()), 60)
    assert world.call(world.move_line, down, 100)
    closed = world.call(world.close, width)
    assert abs(closed - width) < 9 and world.held() == [f"{pid}_0"]
    assert world.call(world.move_line, up, 100)
    assert world.item_pose(f"{pid}_0")[0][2] > 120
    world.call(world.open, width + 15)


def test_empty_grip_is_detected(world):
    world.call(world.spawn, [("P002", 450, -250, 90)])
    world.call(world.open, 60)
    assert world.call(world.close, 52) < 48 or not world.held()
    assert world.held() == []


def test_pick_assist_ghosts_only_other_items(world):
    """집기 도움: 집는 물건만 그리퍼와 닿고, 다른 물건은 그리퍼와 안 닿지만 작업대 · 서로와는 닿는다 (2026-12-02)."""
    m = world.model
    keys = list(world.item_geoms)
    a, b = keys[0], keys[1]
    g_a, g_b, finger = world.item_geoms[a][0], world.item_geoms[b][0], world.gripper_geoms[0]

    def touch(g1, g2):
        return bool(m.geom_contype[g1] & m.geom_conaffinity[g2]) or bool(m.geom_contype[g2] & m.geom_conaffinity[g1])
    table = next(g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name == "world" and m.geom_contype[g])
    assert touch(finger, g_a) and touch(finger, g_b) and touch(g_a, table)
    world.ghost_except(a)
    assert touch(finger, g_a) and not touch(finger, g_b) and touch(g_b, table) and touch(g_a, g_b)
    world.unghost()
    assert touch(finger, g_b) and world.ghosted is None


def test_neighbor_top_ignores_target_and_parked_items(world):
    """집기 도움을 끌 높이: 집는 물건을 뺀 작업대 위 물건 중 가장 높은 윗면 (2026-12-02)."""
    world.call(world.spawn, [("P007", 560.0, -200.0, 0.0), ("P003", 620.0, -120.0, 0.0)])   # 물리 스레드에서
    target = next(k for k in world.items if k.startswith("P007"))
    top = world.call(world.neighbor_top, target)
    assert 34.5 + 12 - 3 < top < 34.5 + 12 + 5                    # 마이쮸(12 mm)만 남음, 키 큰 초코픽은 빠짐

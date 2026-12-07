"""S6 RosWorld · MirrorWorld (ROS 없이): 에뮬레이터 자리에 가짜 팔을 두고 지휘가 주문 1건을 끝까지 하는지."""
import threading

import numpy as np
import pytest

pytest.importorskip("pack_sim")

from pack_core.orchestrator.conductor import Conductor, ConductorConfig  # noqa: E402
from pack_ros.ros_world import Cancelled, MirrorWorld, RosWorld, TickClock, shifted  # noqa: E402
from pack_sim.scenarios import build  # noqa: E402


class FakeArm:
    """에뮬레이터 흉내: speedl 을 받아 한 틱 늦게 움직임 (가속 제한 없음), time 지나면 멈춤."""

    def __init__(self, tcp, yaw=0.0):
        self.p, self._yaw = np.asarray(tcp, float), yaw
        self.cmd, self.until, self.t, self.pending = np.zeros(4), 0.0, 0.0, None

    def tcp(self):
        return self.p.copy()

    def yaw(self):
        return self._yaw

    def speedl(self, v, t):
        self.pending = (np.asarray(v, float), t)

    def step(self, dt):
        v = self.cmd if self.t < self.until else np.zeros(4)
        self.p = self.p + v[:3] * dt
        self._yaw += v[3] * dt
        self.t += dt
        if self.pending is not None:
            self.cmd, self.until = self.pending[0], self.t + self.pending[1]
            self.pending = None


def test_shifted_scenario_moves_objects_box_and_pickup():
    sc = shifted(build("normal"), dx=500.0, dy=-100.0, table_z=35.0)
    xs = [o.x for o in sc.world.truth.objects]
    assert min(xs) >= 450.0 and sc.world.truth.table_z == 35.0
    assert sc.box_at[0] == pytest.approx(950.0)
    assert sc.pickup[0] == pytest.approx(350.0)
    assert shifted(build("normal"), 500.0, -100.0, 35.0, box_at=(330.0, 80.0, 0.0)).box_at == (330.0, 80.0, 0.0)


def test_mirror_world_order_with_fake_emulator_arm():
    sc = build("normal")
    arm = FakeArm((0.0, 0.0, sc.world.truth.table_z + 300.0))
    f = MirrorWorld(sc.world, arm, clock=TickClock(arm.step))
    c = Conductor(f, sc.catalog, sc.boxes, sc.box_at, ConductorConfig())
    r = c.run(sc.order)
    assert r.success, r.reason
    assert set(r.placed) == {"OREO#1", "POCKY#1", "JELLY#1"}
    assert np.allclose(f.robot.tcp(), arm.tcp())        # 손 위치는 팔(에뮬레이터)이 정함


def test_mirror_robot_forwards_speedl_to_arm():
    sc = build("normal")
    arm = FakeArm((0.0, 0.0, 300.0))
    f = MirrorWorld(sc.world, arm, clock=TickClock(arm.step))
    f.robot.speedl(np.array([10.0, 0.0, 0.0, 0.0]), 0.1)
    f.advance(0.02)
    f.advance(0.02)
    assert arm.tcp()[0] > 0.0


def test_ros_world_observe_passes_none_and_cancel_stops():
    cancel = threading.Event()
    frames = iter([None, ([], np.zeros((2, 2)), np.eye(4))])
    w = RosWorld(robot=object(), observer=lambda: next(frames), table_z=35.0, intr=None,
                 clock=TickClock(), cancel=cancel)
    assert w.observe() is None
    assert w.observe()[0] == []
    w.advance(0.02)
    assert w.now() == pytest.approx(0.02)
    cancel.set()
    with pytest.raises(Cancelled):
        w.advance(0.02)

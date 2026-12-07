"""S6 로봇 입출력 (ROS 없이): speedl 감시 · 상한 · 작업 공간 자르기 · dry_run · 찍은 순간 자세 보간."""
import math

import numpy as np
import pytest

from packing_looping.ros.robot_io import GuardConfig, PoseBuffer, RosRobot, SpeedlGuard


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def make(armed=True, **kw):
    sent, clk = [], Clock()
    g = SpeedlGuard(GuardConfig(**kw), send=lambda v, a, t: sent.append((list(v), list(a), t)), now=clk, armed=armed)
    return g, sent, clk


def test_command_sends_six_axis_speedl_with_time():
    g, sent, _ = make()
    g.command([10.0, -5.0, 2.0, math.radians(30.0)], 0.1, tcp=(400.0, 0.0, 200.0))
    v, a, t = sent[-1]
    assert v[:3] == [10.0, -5.0, 2.0] and v[3:5] == [0.0, 0.0] and v[5] == pytest.approx(30.0)
    assert t == pytest.approx(0.1) and len(a) == 2


def test_watchdog_sends_zero_once_after_stale():
    g, sent, clk = make()
    g.command([50.0, 0, 0, 0], 0.1, tcp=(400.0, 0.0, 200.0))
    clk.t = 0.05
    g.tick()
    assert len(sent) == 1                     # 아직 신선함
    clk.t = 0.15
    g.tick()
    g.tick()
    assert len(sent) == 2 and sent[-1][0] == [0.0] * 6   # 끊김 → 0 한 번만
    assert g.stale


def test_speed_limits_clip_linear_norm_and_yaw_rate():
    g, sent, _ = make(v_max=100.0, w_max_deg=20.0)
    g.command([300.0, 400.0, 0.0, math.radians(90.0)], 0.1, tcp=(400.0, 0.0, 200.0))
    v = sent[-1][0]
    assert math.hypot(v[0], v[1]) == pytest.approx(100.0)
    assert v[0] / v[1] == pytest.approx(0.75)        # 방향은 그대로
    assert v[5] == pytest.approx(20.0)


def test_floor_and_box_block_outward_motion_only():
    g, sent, _ = make(box=(0.0, 800.0, -400.0, 400.0, 40.0, 600.0))
    g.command([0.0, 0.0, -30.0, 0.0], 0.1, tcp=(400.0, 0.0, 40.0))       # 바닥에서 더 내려감 → 0
    assert sent[-1][0][2] == 0.0
    g.command([0.0, 0.0, 30.0, 0.0], 0.1, tcp=(400.0, 0.0, 40.0))        # 올라가는 것은 됨
    assert sent[-1][0][2] == 30.0
    g.command([40.0, 0.0, 0.0, 0.0], 0.1, tcp=(800.0, 0.0, 200.0))       # x 끝에서 바깥 → 0
    assert sent[-1][0][0] == 0.0
    g.command([-40.0, 0.0, 0.0, 0.0], 0.1, tcp=(800.0, 0.0, 200.0))      # 안쪽은 됨
    assert sent[-1][0][0] == -40.0


def test_dry_run_never_sends():
    g, sent, clk = make(armed=False)
    v = g.command([10.0, 0, 0, 0], 0.1, tcp=(400.0, 0.0, 200.0))
    assert v[0] == 10.0                                  # 계산은 하지만
    clk.t = 1.0
    g.tick()
    assert sent == [] and g.n_sent == 0                  # 보내지는 않는다


def test_stop_latches_zero_until_resume():
    g, sent, _ = make()
    g.stop()
    assert sent[-1][0] == [0.0] * 6
    g.command([10.0, 0, 0, 0], 0.1, tcp=(400.0, 0.0, 200.0))
    assert sent[-1][0] == [0.0] * 6                    # 멈춤 중에는 0
    g.resume()
    g.command([10.0, 0, 0, 0], 0.1, tcp=(400.0, 0.0, 200.0))
    assert sent[-1][0][0] == 10.0


def test_pose_buffer_interpolates_and_limits_extrapolation():
    pb = PoseBuffer()
    pb.add(1.00, [0.0, 0.0, 100.0, 170.0, 180.0, 0.0])
    pb.add(1.10, [10.0, 0.0, 100.0, -170.0, 180.0, 0.0])    # A 가 ±180 를 넘음
    p = pb.at(1.05)
    assert p[0] == pytest.approx(5.0) and abs(p[3]) == pytest.approx(180.0)
    assert pb.at(1.12)[0] == pytest.approx(12.0)            # 조금은 외삽
    assert pb.at(2.0) is None                                # 너무 멀면 없음
    assert pb.latest()[0] == 10.0


def test_ros_robot_tcp_yaw_speedl_and_gripper():
    pb = PoseBuffer()
    pb.add(0.0, [400.0, 10.0, 200.0, 120.0, 180.0, 30.0])
    g, sent, _ = make()

    class Grip:
        def __init__(self):
            self.calls = []

        def open(self, w):
            self.calls.append(("open", w))

        def grip(self, w, f):
            self.calls.append(("grip", w, f))
            return 30.5

        def grip_detected(self):
            return True

    gr = Grip()
    r = RosRobot(pb, g, gr)                                  # 손끝 보정 없음 (finger_closed 0), 닫힘 방향 0°
    assert np.allclose(r.tcp(), [400.0, 10.0, 200.0])
    assert r.yaw() == pytest.approx(0.0)                    # (A − C) + 0 − 90 = 0 → 손가락은 BASE 90° 로 닫힘
    r.speedl(np.array([1.0, 2.0, 3.0, 0.0]), 0.1)
    assert sent[-1][0][:3] == [1.0, 2.0, 3.0]
    r.gripper_open(70.0)
    ok, w = r.gripper_close()
    assert ok and w == 30.5 and gr.calls == [("open", 70.0), ("grip", 0.0, 10.0)]
    r.close()


def test_floor_is_fingertip_when_tip_given():
    g, sent, _ = make(box=(0.0, 800.0, -400.0, 400.0, 37.5, 600.0))
    g.command([0.0, 0.0, -10.0, 0.0], 0.1, tcp=(600.0, 0.0, 34.5), tip_z=42.3)   # 손끝은 아직 바닥 위 → 내려감
    assert sent[-1][0][2] == -10.0
    g.command([0.0, 0.0, -10.0, 0.0], 0.1, tcp=(600.0, 0.0, 30.0), tip_z=37.5)   # 손끝이 바닥 → 0
    assert sent[-1][0][2] == 0.0

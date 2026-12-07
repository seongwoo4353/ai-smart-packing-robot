"""화면 수동 조작: 홈 · 직접교시 허용 규칙과 홈 이동 (docs/2026-12-02-화면3탭-설계.md)."""
from packing_looping.ros.manual import manual_gate

HOME = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]


def test_gate_blocks_during_order_and_holding():
    assert manual_gate("home", "READY", False, False) == (True, "")
    assert manual_gate("home", "DONE", False, False)[0]
    assert not manual_gate("home", "EXECUTE", False, False)[0]
    assert not manual_gate("teach_on", "PAUSED", False, False)[0]                 # 일시 정지 중 교시 안 함
    assert not manual_gate("home", "READY", True, False)[0]                       # 들고 있음
    assert not manual_gate("jump", "READY", False, False)[0]


def test_teach_blocks_motion_and_orders():
    assert not manual_gate("home", "READY", False, True)[0]                       # 교시 중 홈 거부
    assert not manual_gate("teach_on", "READY", False, True)[0]
    assert manual_gate("teach_off", "EXECUTE", False, True)[0]                    # 끄기는 늘 됨
    assert not manual_gate("teach_off", "READY", False, False)[0]
    assert not manual_gate("home", "READY", False, False, busy="home")[0]


class FakeJointMover:
    def __init__(self):
        self.joints, self.fin, self.cancels = [], None, []

    def start(self, posx, fin):
        self.fin = fin
        return True

    def start_joint(self, posj, fin):
        self.joints.append(list(posj))
        self.fin = fin
        return True

    def cancel(self, why):
        self.cancels.append(why)


def _motion(z):
    from packing_looping.adapters import PackingPlanner, Product, SkillMotion, TrackerPerception as TP
    from packing_looping.fakes import KinSim
    sim = KinSim({}, tcp=(500.0, 0.0, z))
    m = SkillMotion(sim, 0.0, PackingPlanner({"cup": Product((60, 50, 40), 100)}, [], (0, 0, 0)), TP((-500, 500, -500, 500)))
    m.mover = FakeJointMover()
    return sim, m


def test_home_goes_straight_when_high():
    sim, m = _motion(300.0)
    got = []
    m.go_joint(HOME, lambda ok, why: got.append((ok, why)))
    assert m.mover.joints == [HOME]
    m.mover.fin(True, "도착")
    assert got == [(True, "도착")]


def test_home_rises_first_when_low():
    sim, m = _motion(30.0)
    got = []
    m.go_joint(HOME, lambda ok, why: got.append((ok, why)))
    assert m.mover.joints == []                                                   # 낮으면 movej 를 바로 안 부름
    t = 0.0
    while not m.mover.joints and t < 10.0:
        m.idle(t, 0.02)
        sim.p += sim.v[:3] * 0.02
        t += 0.02
    assert m.mover.joints == [HOME] and sim.p[2] >= 60.0
    assert abs(sim.p[0] - 500.0) < 5.0                                            # 수직으로


def test_open_allowed_while_holding_after_order_ends():
    """12-04 실물: 든 채 취소 → 다음 주문이 '물체를 든 중' 으로 상자를 못 봄 → 화면 '그리퍼 열기'."""
    assert manual_gate("open", "CANCELLED", True, False) == (True, "")
    assert manual_gate("open", "EXECUTE", True, False)[0] is False      # 주문 중엔 안 됨
    assert manual_gate("open", "DONE", False, True)[0] is False         # 교시 중엔 안 됨
    assert "그리퍼 열기" in manual_gate("home", "CANCELLED", True, False)[1]

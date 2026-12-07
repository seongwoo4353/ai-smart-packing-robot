"""S4 스킬 실행기 시험 (가짜 운동학 로봇): 구간 속도 · 끝 감속 · 방향 고침 · 커밋 · 계획 버전 갈아타기 (케이스 9)."""
import math

import numpy as np

from pack_core.motion.skills import SkillConfig, SkillExecutor
from pack_core.planning.bin_packing import Box, GripperSpec, Item, PackingConfig
from pack_core.planning.plan import Skill, make_plan, pack


class Kin:
    """명령 속도를 그대로 따르는 로봇 (speedl 감시 없음)."""
    def __init__(self, p=(0.0, 0.0, 250.0)):
        self.p, self.y, self.v, self.cmds = np.array(p, float), 0.0, np.zeros(4), []

    def tcp(self):
        return self.p.copy()

    def yaw(self):
        return self.y

    def speedl(self, v, t):
        self.v = np.asarray(v, float)
        self.cmds.append(self.v.copy())

    def gripper_close(self):
        return True, 50.0

    def gripper_open(self, w):
        pass

    def step(self, dt):
        self.p += self.v[:3] * dt
        self.y += self.v[3] * dt


def plan_for(items, version=1):
    r = pack(items, [Box("L", (340.0, 250.0, 210.0))], GripperSpec(), PackingConfig())
    return make_plan(r, version, (450.0, -100.0, 0.0), GripperSpec())


ITEMS = [Item("A#1", "A", (66.0, 52.0, 50.0), weight_g=100), Item("B#1", "B", (80.0, 60.0, 40.0), weight_g=100)]


def run(ex, rb, t_end, dt=0.02, target=None, t0=0.0):
    t = t0
    while t < t_end and ex.busy:
        ex.tick(t, dt)
        rb.step(dt)
        t += dt
    return t


def test_transit_speed_and_end_decel():
    rb = Kin()
    ex = SkillExecutor(rb, 0.0)
    ex.queue = [Skill("look", "x", {"xy": (300.0, 0.0), "h": 250.0})]
    run(ex, rb, 10.0)
    sp = [float(np.linalg.norm(v[:3])) for v in rb.cmds]
    assert max(sp) <= SkillConfig().speeds.look + 1e-6
    assert sp[len(sp) // 2] > 140.0                   # 가운데는 구간 설정 속도 그대로 (멈췄다 가지 않음)
    assert np.hypot(*(rb.p[:2] - (300.0, 0.0))) < 1.5


def test_pick_follows_moving_target_then_commits():
    rb = Kin()
    ex = SkillExecutor(rb, 0.0)
    pos = {"x": 200.0}
    ex.target = lambda tid: (pos["x"], 0.0, 50.0, 0.0, 0.0)
    ex.plan = plan_for(ITEMS)
    ex.queue = [Skill("pick", "A#1", {"track": "T1"})]
    t = 0.0
    while ex.busy and t < 20.0:
        if ex.seg == "DESCEND":
            pos["x"] = 215.0                           # 하강 중 목표가 15 mm 밀림 → 방향 고침
        if ex.seg == "COMMIT":
            pos["x"] = 260.0                           # 커밋 뒤 움직임은 무시 (끝까지)
        ex.tick(t, 0.02)
        rb.step(0.02)
        t += 0.02
    assert ex.outcomes[-1].result == "ok"
    segs = [s for _, k, s in ex.log if k == "pick"]
    assert segs[:5] == ["TRANSIT", "DESCEND", "COMMIT", "CLOSE", "LIFT"]
    assert ex.held == "A#1"


def test_target_lost_aborts_to_wait_pose():
    rb = Kin()
    ex = SkillExecutor(rb, 0.0)
    seen = {"ok": True}
    ex.target = lambda tid: (200.0, 0.0, 50.0, 0.0) if seen["ok"] else None
    ex.queue = [Skill("pick", "A#1", {"track": "T1"})]
    t = 0.0
    while ex.busy and t < 20.0:
        if t > 0.6:
            seen["ok"] = False
        ex.tick(t, 0.02)
        rb.step(0.02)
        t += 0.02
    oc = ex.outcomes[-1]
    assert oc.result == "ABORTED" and oc.data["why"] == "TARGET_GONE"
    assert rb.p[2] >= 249.0                            # 대기 자세 = 위


def test_case9_version_switch_at_skill_boundary_or_now():
    rb = Kin()
    ex = SkillExecutor(rb, 0.0)
    ex.target = lambda tid: (100.0, 0.0, 50.0, 0.0)
    p1 = plan_for(ITEMS, 1)
    ex.load(p1)
    ex.tick(0.0, 0.02)                                 # 첫 스킬 시작
    first = ex.cur
    p2 = plan_for(ITEMS, 2)
    assert ex.offer(p2, list(p2.skills)) == "keep"    # 지금 스킬이 새 계획에도 그대로 → 끝까지
    assert ex.plan is p1 and ex.cur is first
    run(ex, rb, 30.0, t0=0.02)
    assert ex.plan is p2 and any("v2" in m for _, k, m in ex.log if k == "plan")
    # 지금 스킬이 새 계획에 없으면 바로 대기 자세
    ex2 = SkillExecutor(Kin(), 0.0)
    ex2.target = ex.target
    ex2.load(p1)
    ex2.tick(0.0, 0.02)
    other = [it for it in ITEMS if it.instance_id != ex2.cur.item]
    p3 = plan_for(other, 3)
    assert ex2.offer(p3, list(p3.skills)) == "now" and ex2.seg == "WAIT"


def test_scale_lidar_ui_multiplies_speed():
    rb = Kin()
    ex = SkillExecutor(rb, 0.0)
    ex.scale = 0.5
    ex.queue = [Skill("look", "x", {"xy": (300.0, 0.0), "h": 250.0})]
    run(ex, rb, 1.0)
    assert max(float(np.linalg.norm(v[:3])) for v in rb.cmds) <= 75.0 + 1e-6


class LagKin(Kin):
    """명령이 lag 틱 늦게 들어오는 로봇 (실물 · 에뮬레이터 지연 흉내)."""
    def __init__(self, lag=3, **kw):
        super().__init__(**kw)
        self.q = [np.zeros(4)] * lag

    def speedl(self, v, t):
        self.cmds.append(np.asarray(v, float))
        self.q.append(np.asarray(v, float))

    def step(self, dt):
        self.v = self.q.pop(0) if len(self.q) > 1 else self.q[0]
        super().step(dt)


def test_yaw_converges_with_command_delay():
    """yaw 를 dy/dt 로 바로 맞추면 지연이 있을 때 넘치며 영원히 흔들림 → 비례 이득 + 허용 오차로 끝나야 함."""
    rb = LagKin(lag=3, p=(300.0, 0.0, 250.0))
    ex = SkillExecutor(rb, 0.0)
    ex.queue = [Skill("look", "x", {"xy": (300.0, 0.0), "h": 250.0, "yaw": math.radians(60.0)})]
    ex.goal = np.array([300.0, 0.0, 250.0])
    t = 0.0
    done_at = None
    while t < 6.0:
        v, ok = ex._goto(0.02, 100.0, math.radians(60.0))
        rb.speedl(v, 0.1)
        rb.step(0.02)
        t += 0.02
        if ok:
            done_at = t
            break
    assert done_at is not None and done_at < 3.0
    assert abs(rb.y - math.radians(60.0)) < math.radians(1.0)

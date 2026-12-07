"""S4 스킬 실행기 시험 (가짜 운동학 로봇): 구간 속도 · 끝 감속 · 방향 고침 · 커밋 · 계획 버전 갈아타기 (케이스 9)."""
import math

import numpy as np

from packing_looping.motion.skills import SkillConfig, SkillExecutor
from packing_looping.planning.bin_packing import Box, GripperSpec, Item, PackingConfig
from packing_looping.planning.plan import Skill, make_plan, pack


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


def test_goal_change_while_moving_does_not_orbit():
    """12-02 실물: 달리는 중 목표가 옆으로 바뀌면(물건 옮김 · 높이 상한에 경로 꺾임) 방향 회전 한도 때문에 회전 반경이
    남은 거리보다 커져 목표 주위를 원으로 돌았다 (5 s 주기, 대기 자세까지 끝없이). 벡터 = 남은 차이 × 비례 이득이면
    늘 목표를 향하고 가까울수록 작아져 지나치지 않음 → 도착해야 함. 명령 지연 5 틱 + 속도 다듬기 (실물 경로)."""
    from packing_looping.motion.vector import ShapedRobot, VelocityShaper
    rb = LagKin(lag=5, p=(500.0, 0.0, 250.0))
    rb.q = [np.array([150.0, 0.0, 0.0, 0.0])] * 5                    # 이미 +x 로 150 mm/s
    sh = VelocityShaper()
    sh.v = np.array([150.0, 0.0, 0.0, 0.0])
    out = ShapedRobot(rb, sh)
    ex = SkillExecutor(out, 0.0)
    ex.dir = np.array([1.0, 0.0, 0.0])
    ex.goal = np.array([560.0, -60.0, 250.0])
    t, done_at, far = 0.0, None, 0.0
    while t < 8.0:
        v, ok = ex._goto(0.02, 150.0)
        out.speedl(v, 0.1)
        rb.step(0.02)
        t += 0.02
        if t > 2.0:
            far = max(far, float(np.linalg.norm(ex.goal - rb.p)))
        if ok:
            done_at = t
            break
    assert done_at is not None and done_at < 4.0
    assert far < 30.0                                                    # 2 s 뒤에는 목표 근처 (원으로 멀어지지 않음)


def test_wait_pose_times_out_instead_of_moving_forever():
    """12-02 실물: 중단 뒤 대기 자세(위로 빼기)도 못 맞추면 끝없이 움직였음 → wait_timeout_s 뒤 WAIT_TIMEOUT 으로 끝냄."""
    class Stuck(Kin):
        def step(self, dt):                                       # 명령을 받아도 움직이지 않음 (막힘 흉내)
            pass
    rb = Stuck((300.0, 0.0, 100.0))                               # 대기 높이(250) 아래에서 막힘 → 도착 못 함
    ex = SkillExecutor(rb, 0.0, SkillConfig(wait_timeout_s=2.0))
    ex.queue = [Skill("look", "x", {"xy": (300.0, 0.0), "h": 250.0})]
    ex.tick(0.0, 0.02)
    ex._abort("시험")
    run(ex, rb, 5.0, t0=0.02)
    assert ex.outcomes and ex.outcomes[-1].result == "ABORTED"
    assert ex.outcomes[-1].data.get("why") == "WAIT_TIMEOUT"
    assert np.allclose(rb.v, 0.0)                                 # 끝난 뒤 0


# ---------------------------------------------------------------- 12-02 실물: 바닥 한계로 COMMIT 이 끝나지 않음 (마이쮸 10 mm)
class FloorKin(Kin):
    """z 가 floor 아래로 못 내려가는 로봇 (안전 바닥에 걸림)."""
    def __init__(self, floor, **kw):
        super().__init__(**kw)
        self.floor = floor

    def step(self, dt):
        super().step(dt)
        self.p[2] = max(self.p[2], self.floor)


def _pick_on_floor(floor):
    rb = FloorKin(floor)
    ex = SkillExecutor(rb, 0.0)
    ex.target = lambda tid: (200.0, 0.0, 10.0, 0.0, 0.0)          # 높이 10 mm → 목표 손끝 4 mm
    ex.plan = plan_for(ITEMS)
    ex.queue = [Skill("pick", "A#1", {"track": "T1"})]
    run(ex, rb, 40.0)
    return ex


def test_commit_stall_near_goal_grasps_there():
    ex = _pick_on_floor(6.0)                                        # 2 mm 위에서 막힘
    assert ex.outcomes[-1].result == "ok" and ex.held == "A#1"


def test_commit_stall_far_from_goal_aborts():
    ex = _pick_on_floor(12.0)                                       # 8 mm 위에서 막힘
    assert ex.outcomes[-1].result == "ABORTED" and ex.outcomes[-1].data["why"] == "COMMIT_STALL" and ex.held is None


# ---------------------------------------------------------------- 12-04 실물: 놓기 하강이 목표 3.8 mm 위에서 멈춰 끝나지 않음
class BoxFloorKin(Kin):
    """상자 쪽(x > 350)에서만 z 가 floor 아래로 못 내려감 (상자 바닥 · 물건에 닿음)."""
    def __init__(self, floor, **kw):
        super().__init__(**kw)
        self.floor = floor

    def step(self, dt):
        super().step(dt)
        if self.p[0] > 350.0:
            self.p[2] = max(self.p[2], self.floor)


def _place_on_floor(floor):
    rb = BoxFloorKin(floor)
    ex = SkillExecutor(rb, 0.0)
    ex.target = lambda tid: (200.0, 0.0, 10.0, 0.0, 0.0)
    ex.plan = plan_for(ITEMS)
    ex.queue = [Skill("pick", "A#1", {"track": "T1"}), Skill("place", "A#1", {})]
    run(ex, rb, 60.0)
    return ex


def test_place_stall_near_goal_releases_there():
    ex = _place_on_floor(8.0)                                       # 목표 6 → 2 mm 위에서 막힘
    assert ex.outcomes[-1].result == "ok" and ex.held is None


def test_place_stall_far_from_goal_aborts_holding():
    ex = _place_on_floor(16.0)                                      # 10 mm 위에서 막힘
    oc = ex.outcomes[-1]
    assert oc.result == "ABORTED" and oc.data["why"] == "PLACE_STALL" and ex.held == "A#1"

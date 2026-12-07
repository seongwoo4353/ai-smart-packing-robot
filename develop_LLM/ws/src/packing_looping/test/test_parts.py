"""가져온 실제 부품(Tracker · EMS 계획 · SkillExecutor · Harness)을 새 지휘 · 감시 구조에 끼워 돌리는 시험.
현장은 운동학 가상(KinSim). 정상 주문 · 접근 중 밀림 · 집기 실패(코드 규칙 / 정책 → 사람 확인)."""
from packing_looping.adapters import Product, assemble
from packing_looping.conductor import ConductorConfig
from packing_looping.contracts import Ev, Stage
from packing_looping.fakes import KinSim
from packing_looping.planning.bin_packing import Box
from packing_looping.system import SystemConfig

CATALOG = {"A": Product((66.0, 52.0, 50.0), 100.0), "B": Product((80.0, 60.0, 40.0), 120.0)}
BOXES = [Box("L", (340.0, 250.0, 210.0))]
PICKUP = (-150.0, 250.0, -150.0, 300.0)


def make(cfg: SystemConfig = SystemConfig()):
    sim = KinSim({"a": ("A", CATALOG["A"].dims, (0.0, 0.0)), "b": ("B", CATALOG["B"].dims, (120.0, 150.0))})
    s, perc, planner, motion = assemble(sim, CATALOG, BOXES, (450.0, -100.0, 0.0), PICKUP, cfg=cfg)
    sim.perception = perc
    s.hooks.append(sim.tick)
    s.run(lambda x: x.clock.t >= 0.5)            # 물건 수령 촬영 (트랙 확정)
    return s, sim, perc, planner


def go(s, items=None):
    s.order(items or {"A": 1, "B": 1})
    s.run(lambda x: x.conductor.stage != Stage.PERCEIVE and x.conductor.stage != Stage.PLAN, 5)   # 새 관측 기다림
    assert s.conductor.stage == Stage.WAIT_CONFIRM, s.stages()
    s.send(Ev.CONFIRM)


def placed_in_box(sim, k):
    x, y = sim.obj[k]["xy"]
    return 450.0 <= x <= 790.0 and -100.0 <= y <= 150.0


def test_real_parts_complete_order():
    s, sim, perc, planner = make()
    go(s)
    assert s.run(t_max=120) == Stage.DONE, s.stages()
    assert placed_in_box(sim, "a") and placed_in_box(sim, "b")
    assert planner.cur.method == "ems" and s.conductor.version == 1


def test_target_pushed_during_approach_is_followed_or_replanned():
    s, sim, *_ = make()
    go(s)
    first = s.conductor.plan.steps[0]
    k = "a" if first.item_id.startswith("A") else "b"
    s.run(lambda x: x.clock.t > 1.2)
    sim.push(k, dx=60.0)                          # 크게 밀림 → 일시 정지 · 재관측 · 재계획
    assert s.run(t_max=120) == Stage.DONE, s.stages()
    assert "REOBSERVE" in s.stages()
    assert placed_in_box(sim, "a") and placed_in_box(sim, "b")


def test_grasp_failed_default_replans():
    s, sim, *_ = make()
    sim.fail_once.add("A")
    go(s)
    assert s.run(t_max=80) == Stage.DONE, s.stages()
    assert s.conductor.replans >= 1


def test_grasp_failed_policy_code_rule_then_safe_default():
    s, sim, *_ = make(SystemConfig(conductor=ConductorConfig(policy=True)))
    sim.fail_once.add("A")
    go(s)
    assert s.run(t_max=80) == Stage.DONE, s.stages()
    dec = s.policy.h.decisions
    assert dec[0]["action"] == "alt_grasp" and dec[0]["by"] == "code"     # 1회째: 코드 규칙

    s2, sim2, *_ = make(SystemConfig(conductor=ConductorConfig(policy=True)))
    sim2.fail_once.add("A")
    go(s2)
    s2.run(lambda x: x.policy.h.decisions, 40)
    sim2.fail_once.add("A")                       # 2회째도 실패 → LLM 없음 → 안전 기본값(사람 확인)
    s2.run(lambda x: len(x.policy.h.decisions) >= 2, 40)
    assert s2.policy.h.decisions[1]["action"] == "ask_human"
    s2.run(t_max=2)
    assert s2.conductor.stage == Stage.PAUSED and s2.conductor._await_human
    s2.send(Ev.RESUME)
    assert s2.run(t_max=120) == Stage.DONE


# ------------------------------------------------------------------ 집기 직후 확인 · 운반 중 놓침 (2026-12-01)
def carrying(item):
    return lambda s: s.motion.port.ex.held == item and s.motion.port.ex.seg not in ("CLOSE", "")


def test_grasp_width_mismatch_asks_human_then_releases():
    s, sim, perc, planner = make()
    sim.bad_width["A"] = 20.0                       # 비스듬히 · 덜 잡음
    go(s, {"A": 1})
    s.run(lambda x: x.conductor._await_human, 30)
    assert s.conductor.stage == Stage.PAUSED and "집기 확인 실패" in s.conductor_why(), s.stages()
    assert sim.held == "a"                          # 사람이 받기 전에는 그리퍼를 열지 않음
    s.send(Ev.RESUME)
    assert sim.held is None and s.motion.port.ex.held is None
    end = s.run(t_max=s.clock.t + 90)
    if end != Stage.DONE and s.conductor._await_human:   # 내려놓은 물건 트랙이 확정되기 전 재계획 → 한 번 더 확인
        s.send(Ev.RESUME)                                 # (재관측이 새 관측을 기다리게 되면 없어질 단계)
        end = s.run(t_max=s.clock.t + 90)
    assert end == Stage.DONE, s.stages()
    assert placed_in_box(sim, "a")


def test_good_grasp_passes_width_check():
    s, *_ = make()
    go(s)
    assert s.run(t_max=120) == Stage.DONE
    assert [k for k, _ in s.bus.log].count(Ev.GRASP_OK) == 2 and Ev.GRASP_BAD not in s.bus.kinds()


def test_drop_with_gripper_signal_reobserves_and_recovers():
    s, sim, perc, planner = make()
    go(s, {"A": 1})
    s.run(lambda x: x.motion.port.ex.held == "A#1" and x.motion.port.ex.seg == "TRANSIT", 30)
    sim.p[:2] = (0.0, 100.0)                        # 수령 공간 위에서 떨어뜨림
    sim.drop()
    s.run(lambda x: any(k == Ev.STEP_DONE and m.data.why == "DROPPED" for k, m in x.bus.log), 2)
    assert s.motion.port.ex.held is None
    end = s.run(t_max=s.clock.t + 120)
    if end != Stage.DONE:                           # 떨어진 물건 트랙이 아직 확정 전이면 계획 실패 → 사람 확인
        assert s.conductor._await_human, s.stages()
        s.send(Ev.RESUME)
        end = s.run(t_max=s.clock.t + 120)
    assert end == Stage.DONE, s.stages()
    assert placed_in_box(sim, "a")


def test_drop_without_gripper_signal_is_caught_by_vision():
    s, sim, perc, planner = make()
    sim.grip_sensor = False                         # 디지털 출력 그리퍼: 잡힘 신호 없음
    go(s, {"A": 1})
    s.run(lambda x: x.motion.port.ex.held == "A#1" and x.motion.port.ex.seg == "TRANSIT", 30)
    sim.drop()
    sim.p[:2] = (300.0, 0.0)                        # 로봇은 계속 가서 떨어진 물건이 손 아래 걸러지는 범위를 벗어남
    s.run(lambda x: x.conductor._await_human, 10)
    assert "놓침 의심" in s.conductor_why(), s.stages()
    s.send(Ev.RESUME)                               # 사람: 그리퍼 비었음 확인 → 그리퍼 열고 재관측 · 재계획
    end = s.run(t_max=s.clock.t + 120)
    if end != Stage.DONE and s.conductor._await_human:
        s.send(Ev.RESUME)
        end = s.run(t_max=s.clock.t + 120)
    assert end == Stage.DONE, s.stages()

"""LLM 복구 효과 비교 (docs/2026-12-03-LLM복구-설계.md 10장): 같은 고장 × (끔 / 켬·규칙만 / 켬·가짜 LLM).
사람 호출이 오면 시험이 바로 재개(RESUME)해 주고 그 횟수를 센다. `pytest -s` 로 표를 본다."""
from packing_looping.conductor import ConductorConfig
from packing_looping.contracts import TERMINAL, Ev, Stage
from packing_looping.system import RecoverConfig, SystemConfig
from test_parts import go
from test_recover_actions import make


def fault_width_once(sim):
    sim.bad_width["A"] = 20.0


def fault_grasp_fail_replan_limit(sim):
    sim.fail_once.add("A")


FAULTS = {"집기 폭 이상 1번": (fault_width_once, 3), "집기 실패 + 재계획 상한 0": (fault_grasp_fail_replan_limit, 0)}
LLM_FIRST = lambda p: '{"action":"%s","reason":"eval"}' % ("put_back" if "GRASP_BAD" in p else "reobserve_all")  # noqa: E731


def settings(max_replans):
    cc = ConductorConfig(check_next=True, max_replans=max_replans)
    return {"끔": (SystemConfig(conductor=cc), None),
            "켬·규칙만": (SystemConfig(conductor=cc, recover=RecoverConfig(enabled=True)), None),
            "켬·가짜LLM": (SystemConfig(conductor=cc, recover=RecoverConfig(enabled=True, llm=True)), LLM_FIRST)}


def run_case(cfg, complete, fault):
    s, sim = make(cfg, complete)
    fault(sim)
    go(s)
    humans = 0
    end = s.clock.t + 200
    while s.clock.t < end and s.conductor.stage not in TERMINAL:
        s.run(lambda x: x.conductor.stage in TERMINAL or x.conductor._await_human, end - s.clock.t)
        if s.conductor._await_human:
            humans += 1
            s.send(Ev.RESUME)
    return humans, s.conductor.stage, len(s.conductor.aside)


def test_recover_reduces_human_calls():
    rows, total = [], {}
    for fname, (fault, max_replans) in FAULTS.items():
        for sname, (cfg, complete) in settings(max_replans).items():
            h, stage, aside = run_case(cfg, complete, fault)
            rows.append(f"{fname:<20} {sname:<10} 사람 {h}  끝 {stage.value:<6} 보류 {aside}")
            total[sname] = total.get(sname, 0) + h
            if sname != "끔":
                assert stage == Stage.DONE, (fname, sname, stage)
    print("\n" + "\n".join(rows) + f"\n합계: {total}")
    assert total["켬·규칙만"] < total["끔"] and total["켬·가짜LLM"] < total["끔"]
    assert total["켬·규칙만"] == 0 and total["켬·가짜LLM"] == 0

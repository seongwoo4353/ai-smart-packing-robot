"""제약 · 목적 (평가 지표 위에서).

제약 세 종류 (kind)
  safety   안전 · 파손. 고정, 튜너가 절대 안 바꿈. 한 번이라도 어기면 그 값 즉시 되돌림 (헛집기 · 충돌 · 정지 반응)
  measured 자가 측정에서 정해지는 상한 (접근 속도 · 커밋 거리 · 보간 가능 속도). calib 결과로 덮어씀
  target   목표 기준 (바른 결과율 · 오경보율 · 시간 · LLM). 값은 [제안], 실행하면서 최적점을 찾는다 (OnlineTuner · pareto)

목적 (target 을 다 지키는 값들 중 고름) = frames_mean + w_time · time_mean_s + w_llm · llm_calls_mean + w_yolo · yolo_mean
  계산 · 지연 비용을 줄이는 쪽. 가중치도 [제안].

조정 범위 PARAM_SPACE: 튜너가 움직일 수 있는 판정 숫자와 그 안전 범위 (미정 9: κ · ε · A_min · τ · f · T_hold).
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace

OPS = {"<=": lambda v, t: v <= t, ">=": lambda v, t: v >= t, "==": lambda v, t: v == t}


@dataclass(frozen=True)
class Constraint:
    name: str
    metric: str          # summarize() 의 키. "all.x" 또는 "by_fault.<고장>.x"
    op: str
    target: float
    kind: str            # safety · measured · target
    note: str = ""


DEFAULT_CONSTRAINTS: tuple[Constraint, ...] = (
    # ---- 안전 (고정)
    Constraint("헛집기 0", "all.missed", "==", 0, "safety", "물건 없는 곳 · 어긋난 곳을 쥐지 않음"),
    Constraint("충돌 0", "all.collision", "==", 0, "safety", "힘 초과 · 이웃 물건 건드림"),
    Constraint("음성 정지 반응", "all.stop_react_s_max", "<=", 0.3, "safety", "[제안] 정지 말 → 정지 명령 0.3 s 안"),
    # ---- 목표 기준 ([제안], 실행하며 조정)
    Constraint("고장별 바른 결과", "all.min_correct_rate", ">=", 0.95, "target", "[제안] 가장 나쁜 고장도 95 %"),
    Constraint("오경보", "all.false_alarm_rate", "<=", 0.05, "target", "[제안] 고장 없는데 멈춤 · 고침 5 % 이하"),
    Constraint("집기 시간", "by_fault.none.time_mean_s", "<=", 6.0, "target", "[제안] 고장 없을 때 한 물건 6 s"),
    Constraint("LLM 호출", "all.llm_calls_mean", "<=", 0.5, "target", "[제안] 물건당 0.5 회 (주문 6 회 예산과 맞춤)"),
    Constraint("LLM 안전값 대체", "all.llm_fallback_rate", "<=", 0.2, "target", "[제안] 로컬 모델 품질 지표"),
)


@dataclass(frozen=True)
class Objective:
    w_time: float = 2.0
    w_llm: float = 20.0
    w_yolo: float = 5.0

    def __call__(self, summary: dict) -> float:
        a = summary["all"]
        return a["frames_mean"] + self.w_time * a["time_mean_s"] + self.w_llm * a["llm_calls_mean"] \
            + self.w_yolo * a["yolo_mean"]


# 튜너가 움직일 수 있는 값과 안전 범위 (이 밖으로는 절대 안 감). 기본값 = 설계 4장 [제안] 값
PARAM_SPACE: dict[str, tuple[float, float, float]] = {
    #  이름            (최소,   최대,   기본)
    "kappa":          (2.0,    6.0,    3.0),     # 잡음 몇 배부터 다르다
    "gone":           (0.2,    0.6,    0.35),    # ε_g
    "moved":          (0.03,   0.2,    0.08),
    "min_area_mm2":   (150.0,  1200.0, 400.0),   # A_min
    "eta":            (0.2,    0.8,    0.5),     # 4.4 잔차 감소율
    "hold_s":         (0.5,    4.0,    2.0),     # T_hold
    "closed_hz":      (5.0,    20.0,   15.0),    # f_closed
}
INT_PARAMS: set[str] = set()


def defaults(space=PARAM_SPACE) -> dict:
    return {k: v[2] for k, v in space.items()}


def clip_params(p: dict, space=PARAM_SPACE) -> dict:
    out = dict(p)
    for k, (lo, hi, _) in space.items():
        if k in out:
            out[k] = float(min(max(out[k], lo), hi))
    return out


def lookup(summary: dict, metric: str) -> float | None:
    cur = summary
    for part in metric.split("."):
        if not isinstance(cur, dict) or part not in cur:
            return None
        cur = cur[part]
    return float(cur)


@dataclass
class Check:
    constraint: Constraint
    value: float | None
    ok: bool

    def to_dict(self) -> dict:
        return {**asdict(self.constraint), "value": self.value, "ok": self.ok}


def check(summary: dict, constraints=DEFAULT_CONSTRAINTS) -> list[Check]:
    """값이 없는 지표(그 고장을 안 돌림 등)는 통과로 본다 — 판단할 근거가 없음을 ok=None 대신 value=None 으로 남긴다."""
    out = []
    for c in constraints:
        v = lookup(summary, c.metric)
        out.append(Check(c, v, True if v is None else OPS[c.op](v, c.target)))
    return out


def feasible(checks: list[Check], kinds=("safety", "measured", "target")) -> bool:
    return all(ch.ok for ch in checks if ch.constraint.kind in kinds)


def safety_ok(checks: list[Check]) -> bool:
    return feasible(checks, ("safety",))


def with_target(constraints, name: str, target: float) -> tuple[Constraint, ...]:
    """목표 기준 하나만 바꾼 새 목록 (실행 중 목표 조정용). 안전 제약은 못 바꿈."""
    out = []
    for c in constraints:
        if c.name == name:
            if c.kind == "safety":
                raise ValueError(f"안전 제약 '{name}' 은 바꿀 수 없음")
            c = replace(c, target=float(target))
        out.append(c)
    return tuple(out)


def measured_constraints(calib_params: dict) -> tuple[Constraint, ...]:
    """자가 측정 결과 → measured 제약 (실행 파라미터가 넘으면 안 되는 상한). 튜너 · 지휘가 같이 본다."""
    out = []
    if "v_max" in calib_params:
        out.append(Constraint("접근 속도 ≤ 정지 거리 한도", "param.v_max", "<=", float(calib_params["v_max"]), "measured"))
    if calib_params.get("d_commit") is not None:
        out.append(Constraint("커밋 거리 ≥ 카메라 못 보는 거리", "param.d_commit", ">=", float(calib_params["d_commit"]),
                              "measured"))
    if "v_observe_max" in calib_params:
        out.append(Constraint("움직이며 볼 속도 ≤ 보간 한도", "param.v_max", "<=", float(calib_params["v_observe_max"]),
                              "measured"))
    return tuple(out)

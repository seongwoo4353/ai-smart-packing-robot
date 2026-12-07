"""계약: 모든 층이 공유하는 메시지 · 상태 · 모드 (설계 4 · 5장).

전달 방식은 두 가지로 나눈다.
  - 상태(level): ModeCmd. 감시 루프가 주기마다 다시 보내고, 받는 쪽은 유효 시간(ttl)이 지나면 정지로 본다.
  - 사건(edge):  Event. 드물게 일어나는 전이 · 요청 · 결과. 한 번 보내고 끝.
모든 메시지는 order_id · plan_version 을 달고 다닌다 → 옛 계획 기준 메시지를 받는 쪽이 버린다.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


# ===================================================================== 작업 상태 (4장)
class Stage(str, Enum):
    READY = "READY"
    PERCEIVE = "PERCEIVE"
    PLAN = "PLAN"
    WAIT_CONFIRM = "WAIT_CONFIRM"
    EXECUTE = "EXECUTE"                # 집어 놓기. 집기 확인 뒤 '들고 감'(carrying)은 같은 단계 안 phase 로 구분
    VERIFY = "VERIFY"                  # 놓임 확인 (place_verify)
    CHECK_NEXT = "CHECK_NEXT"          # 다음 물체 집기 전 위치 확인 (reobserve_before_next_pick). 불확실할 때만 시점 이동
    BOX_CHECK = "BOX_CHECK"            # 놓임 확인 뒤 빈손으로 상자 안 물건 전부가 믿는 자리 그대로인가 (box_check.py)
    DONE = "DONE"
    # 예외
    PAUSED = "PAUSED"
    REOBSERVE = "REOBSERVE"
    REPLAN = "REPLAN"
    SAFETY_STOP = "SAFETY_STOP"
    # 종료
    CANCELLED = "CANCELLED"
    FAILED = "FAILED"


TERMINAL = frozenset({Stage.DONE, Stage.CANCELLED, Stage.FAILED})


# ===================================================================== 운전 모드 (5장)
class Mode(str, Enum):
    CONTINUE = "CONTINUE"
    SLOW = "SLOW"
    PAUSE_AND_OBSERVE = "PAUSE_AND_OBSERVE"
    REPLAN = "REPLAN"            # 동작 쪽에는 '정지'와 같음. 지휘가 계획을 새로 받는다
    SAFETY_STOP = "SAFETY_STOP"


# 심각도: 올라갈 때는 즉시, 내려올 때는 유지 시간 뒤 (judge 히스테리시스)
SEVERITY = {Mode.CONTINUE: 0, Mode.SLOW: 1, Mode.PAUSE_AND_OBSERVE: 2, Mode.REPLAN: 3, Mode.SAFETY_STOP: 4}


# ===================================================================== 사건 종류
class Ev:
    """버스 토픽 이름 = 사건 종류. 지휘가 받는 것과 내는 것을 나눠 적는다."""
    # 바깥(UI · 음성) → 지휘
    ORDER = "order"                    # data: {"items": {product_id: n}}
    CONFIRM = "confirm"
    CANCEL = "cancel"
    RESUME = "resume"                  # 사용자 재개 승인 (안전 정지 해제 뒤 등)
    PAUSE = "pause"                    # 일반 일시 정지 (1 · 5장: 취소 · 안전 정지와 다른 명령). 재개 승인 뒤 재관측부터
    # 안전 입력(독립 경로) → 지휘
    SAFETY_STOP = "safety_stop"
    SAFETY_RELEASE = "safety_release"
    # 감시 루프 → 지휘 (판정이 '바뀐' 순간만)
    VERDICT = "verdict"                # data: Verdict
    # 지휘 → 작업자(worker)
    PERCEIVE_REQ = "perceive_req"      # 장면 전체 관측
    PLAN_REQ = "plan_req"              # data: {"remaining", "fixed"}
    VALIDATE_REQ = "validate_req"      # 재관측 뒤 지금 계획이 아직 유효한가
    EXEC_STEP = "exec_step"            # data: PlanStep
    VERIFY_REQ = "verify_req"          # data: PlanStep
    STOP_MOTION = "stop_motion"
    RELEASE_HELD = "release_held"      # 사람 확인 뒤: 그리퍼를 열고 '들고 있음'을 잊는다 (잘못 잡음 · 놓침 의심)
    DECIDE_REQ = "decide_req"          # 예외 판단 요청 (정책: 코드 규칙 → LLM → 안전 기본값). data: {kind, item, attempt, data}
    RECOVER_REQ = "recover_req"        # 복구 판단 요청 (docs/2026-12-03-LLM복구-설계.md). data: RecoverReq 필드 dict
    PREVIEW = "preview"                # UI 계획 미리 보기
    # 작업자 → 지휘
    SCENE_READY = "scene_ready"        # data: Scene (요청 뒤에 찍은 새 관측 — 추적 캐시를 그대로 돌려주지 않음)
    SCENE_STALE = "scene_stale"        # 요청 뒤 timeout 안에 새 관측이 없음 (카메라 · 자세 고장 알림만, 계속 기다림)
    PLAN_READY = "plan_ready"          # data: Plan
    PLAN_FAILED = "plan_failed"
    PLAN_VALID = "plan_valid"
    PLAN_INVALID = "plan_invalid"
    STEP_DONE = "step_done"            # data: Outcome (실패 why: GRASP_FAILED · TARGET_GONE · DROPPED …)
    PICKED = "picked"                  # 동작 → 확인: 집어 들어 올림. data: {step, width, expected, resumed}
    DESCENDING = "descending"          # 동작 → 감시: 집기 하강 시작 (이때부터 '없음' 판정 안 함). data: {step}
    GRASP_OK = "grasp_ok"              # 확인 → 지휘: 집기 직후 확인 통과. data: {step, why, width, expected}
    GRASP_BAD = "grasp_bad"            # 확인 → 지휘: 잡은 상태가 계획과 다름 (폭 등)
    VERIFY_OK = "verify_ok"
    VERIFY_BAD = "verify_bad"
    DECISION = "decision"              # data: {action, by, reason, kind, item}
    RECOVER_DECISION = "recover_decision"  # data: {action, item, by, reason, situation, for_item}
    # 탐색 정책 (파지 ~ 놓임 확인 동안 능동 탐색 잠금, 다음 집기 전 조건부 재확인)
    SEARCH_LOCK = "search_lock"        # 지휘 → 감시 · 확인 · UI. data: {locked, item, why}
    CHECK_REQ = "check_req"            # 지휘 → 집기 전 확인. data: {step}
    CHECK_OK = "check_ok"              # 확인 → 지휘. data: {step, xyz, why, looks}
    CHECK_FAIL = "check_fail"          # 확인 → 지휘: 제한 안에서 확인 못 함. data: {step, why, looks}
    CHECK_NOTE = "check_note"          # 확인 → 지휘: 진행 소식 (시점 이동 시작 · 끝, 프레임 없음). data: str
    SEARCH_REQ = "search_req"          # 지휘 → 확인: 계획에 모자란 상품의 가장자리 검출 쪽을 보러 감. data: {need}
    SEARCH_DONE = "search_done"        # 확인 → 지휘. data: {found, why, product, xy}
    BOX_CHECK_REQ = "box_check_req"    # 지휘 → 상자 확인. data: {item} (방금 놓은 물건)
    BOX_RESULT = "box_result"          # 상자 확인 → 지휘. data: {status: ok·shift·bad·unseen, why, items, looks}
    # 지휘 → 기록 · UI
    STAGE = "stage"                    # 상태 전이 기록
    FINISHED = "finished"
    BOX_EVENT = "box_event"            # 상자 찾기 기록 문서 (box_locate/log.py, 화면 서버가 MongoDB LoopingBoxEvent 에 씀)


MODE_TOPIC = "mode"                    # ModeCmd (상태, 주기 재발행)


# ===================================================================== 데이터
@dataclass(frozen=True)
class Track:
    """인지 결과 한 개 (BASE 좌표, mm · deg)."""
    id: str
    product: str
    xyz: tuple[float, float, float]
    yaw: float = 0.0
    conf: float = 1.0
    t: float = 0.0                     # 관측 시각


@dataclass(frozen=True)
class Scene:
    t: float
    tracks: tuple[Track, ...] = ()
    person_near: bool = False          # 시야 인식 '참고' 값. 안전 정지는 별도 입력이 맡는다

    def get(self, tid: str) -> Track | None:
        return next((tr for tr in self.tracks if tr.id == tid), None)


@dataclass(frozen=True)
class PlanStep:
    item_id: str                       # 주문 안 물건 (예: "cup#1")
    track_id: str                      # 인지 트랙
    skill: str                         # "pick_place" (골격 단계에서는 한 덩어리)
    target: tuple[float, float, float] # 상자 안 놓을 위치 (BASE, mm)
    pick_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)   # 계획할 때 본 물건 위치 (감시 기준)
    skills: tuple = ()                 # 동작 스킬 (planning.plan.Skill: pick · place · push). 가짜 구현은 비움
    refix: bool = False                # 상자 안 '크게 다름' 물건을 다시 집어 놓는 단계 (작업대 위치 확인 · 새 물체 판정 안 함)
    in_box: tuple[float, float, float] | None = None   # 상자 좌표 믿는 자리 (칸 중심 x, y mm · 상자 기준 yaw rad). 계획기가 채움


@dataclass(frozen=True)
class Plan:
    order_id: str
    version: int
    box_id: str
    steps: tuple[PlanStep, ...]
    fixed: tuple[PlanStep, ...] = ()   # 이미 놓아 잠근 물건. target = 재관측한 '실제' 위치 (감시 기준이 됨)


@dataclass(frozen=True)
class Outcome:
    step: PlanStep
    ok: bool
    why: str = ""                      # 실패 사유 (예: GRASP_FAILED)


@dataclass(frozen=True)
class Verdict:
    mode: Mode
    reason: str = ""
    item_id: str = ""
    max_speed: float = 1.0             # SLOW 일 때 속도 상한 비율 (0~1)
    code: str = ""                     # 지휘가 따로 다룰 판정 (DROP_SUSPECT: 운반 중 놓침 의심)


@dataclass(frozen=True)
class ModeCmd:
    """상황판단 → 동작. 상태값: 주기마다 다시 보내고, 만료되면 받는 쪽이 정지로 본다."""
    mode: Mode
    max_speed: float
    order_id: str
    plan_version: int
    t: float
    ttl: float
    target_track: str = ""
    seq: int = 0

    def alive(self, now: float) -> bool:
        return now - self.t <= self.ttl


@dataclass(frozen=True)
class Event:
    kind: str
    t: float
    order_id: str = ""
    plan_version: int = 0
    data: object = None
    seq: int = 0                       # 버스가 매김
    meta: dict = field(default_factory=dict)

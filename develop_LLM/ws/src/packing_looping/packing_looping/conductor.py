"""작업 지휘 (설계 4장 '작업 상태'). 맨 위 층.

이벤트만 받고 이벤트만 낸다. 계산(인지 · 계획 · 동작)은 하지 않는다.
상태: READY → PERCEIVE → PLAN → WAIT_CONFIRM → [CHECK_NEXT] → EXECUTE ⇄ VERIFY → [BOX_CHECK] → DONE
탐색 정책 (check_next=True, 실물 노드 기본):
      집기 확인(GRASP_OK) ~ 놓임 확인(VERIFY_OK): 들고 감(held) → 능동 탐색 잠금 (SEARCH_LOCK). 새 물체 판정은 놓은 뒤로 미룸
      다음 물체 집기 전 CHECK_NEXT: 최근 양질 관측으로 확인되면 이동 없이 바로 집기, 불확실하면 그 물체만 시점 이동 재확인
      확인 실패: 1번째 → 재관측 · 재계획 (트랙이 바뀌었을 수 있음), 2번째 → 그 물체 '위치 확인 불가'로 빼고 다음 물체
예외: EXECUTE/VERIFY → PAUSED → REOBSERVE → (유효) EXECUTE · (무효) REPLAN
      어디서든 → SAFETY_STOP (해제 + 사람 재개 승인 뒤에만 REOBSERVE) · CANCELLED
      일반 일시 정지(PAUSE) → PAUSED, 사람 재개 승인 → 재관측 → 계획 검증 (1 · 5장: 취소 · 안전 정지와 다름)
사람 확인 (PAUSED, 재개 승인 또는 취소를 기다림 — 3장 '사용자 확인'):
      계획 실패(배치 · 회수 불가) · 재계획 상한 초과 · 집기 직후 확인 실패 · 운반 중 놓침 의심 · 정책 ask_human
      잡은 물건이 문제면 재개 때 RELEASE_HELD (그리퍼 열기) 뒤 재관측 → 재계획
      FAILED 는 정책이 abort 를 고를 때만

옛 사건 거르기: order_id · plan_version · 현재 단계가 맞지 않는 사건은 무시하고 ignored 에 남긴다.
  (예: 재계획 직전에 내보낸 EXEC_STEP 의 결과가 새 계획 뒤에 도착)
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Callable

from .bus import Bus
from .contracts import (TERMINAL, Ev, Event, Mode, Outcome, Plan, PlanStep, Stage, Verdict)

# 집기 중단 중 '대상을 잃은' 것 → 다시 찾기 사다리 (바로 위 → 작업대 전체 → 가장자리)
RELOCATE_WHYS = ("TARGET_GONE", "PRECHECK_NO_FRAME", "PRECHECK_MOVED", "TRANSIT_TIMEOUT")


@dataclass(frozen=True)
class ConductorConfig:
    confirm_replan: bool = False   # 재계획도 UI 확인을 받을지 (7장 '결정 필요' — 미정)
    auto_resume: bool = True       # PAUSE 뒤 계획이 유효하면 자동 재개 (5장: 자동 또는 사용자 승인 — 미정)
    max_replans: int = 3           # 주문 1건 재계획 상한 (미정)
    max_reobserve: int = 3         # 같은 단계에서 재관측 → 재개를 이만큼 반복하면 사람 확인 대기 (미정)
    policy: bool = False           # True: 집기 실패 · 놓임 불량을 정책(llm/policy.py)에 물음. False: 코드 기본 (재관측 → 재계획)
    check_next: bool = False       # 집기 전 위치 확인 단계(CHECK_NEXT). 실물 노드는 켬. 시뮬 · 기존 시험은 끔
    max_check_fails: int = 2       # 한 물건 확인 실패가 이만큼이면 그 물건을 '위치 확인 불가'로 빼고 진행 [튜닝]
    edge_search: bool = False      # 계획이 물건을 못 찾으면 가장자리에 걸린 그 물건 쪽을 먼저 보러 감 (실물 노드는 켬)
    max_edge_searches: int = 2     # 주문당 가장자리 보러 가기 상한 (그 뒤엔 사람 확인) [튜닝]
    drop_missing: bool = True      # 보이는 물건 주문: 다시 봐도 작업대에 없는 물건은 주문에서 뺌 (12-04 실물: 마이쮸 1개를 2개로 셈)
    box_check: bool = False        # 놓임 확인 뒤 상자 안 물건 전부 다시 보기 (BOX_CHECK). 실물 노드는 켬. 시뮬 · 기존 시험은 끔
    box_check_last: bool = False   # 마지막 물건 뒤에도 상자 확인 (넣을 게 없어 기본은 건너뜀)
    max_refix: int = 1             # 상자 안 '크게 다름' 물건을 다시 집어 놓는 물건당 횟수 (넘으면 사람) [튜닝]
    box_locate_start: bool = False # 첫 계획 승인 뒤 빈 상자 확인 (BOX_CHECK mode start, docs/2026-12-03-상자찾기-설계.md A)
    recover: bool = False          # 사람 부르던 자리 → 복구 판단 (docs/2026-12-03-LLM복구-설계.md). SystemConfig.recover.enabled 가 정함


BOX_KO = {"too_far": "크게 밀림", "not_found": "못 찾음", "wrong_box": "다른 상자", "tilted": "기울어짐",
          "out_of_reach": "놓을 자리가 범위 밖"}

PAUSABLE = (Stage.PERCEIVE, Stage.PLAN, Stage.EXECUTE, Stage.VERIFY, Stage.REOBSERVE, Stage.REPLAN, Stage.PAUSED,
            Stage.CHECK_NEXT, Stage.BOX_CHECK)

# 정책 답 → 지휘 행동 (llm/harness.py ALLOWED 의 행동 이름)
REPLAN_ACTIONS = {"alt_grasp", "replan_remaining", "accept_and_replan", "reobserve_all", "reobserve_region",
                  "retry_place", "put_back"}


class Conductor:
    def __init__(self, bus: Bus, clock: Callable[[], float], cfg: ConductorConfig = ConductorConfig()):
        self.bus, self.clock, self.cfg = bus, clock, cfg
        self.stage = Stage.READY
        self.order_id = ""
        self.items: dict[str, str] = {}          # item_id → product
        self.plan: Plan | None = None
        self.idx = 0                             # plan.steps 중 지금 단계
        self.placed: dict[str, PlanStep] = {}    # 확인까지 끝난 물건 (재계획 때 잠금)
        self.version = 0                         # 마지막으로 요청한 계획 버전
        self.replans = 0
        self.reobserves = 0                      # 지금 단계에서 재관측한 횟수
        self.confirmed = False                   # 지금 계획을 사용자가 확인했는가
        self._force_replan = False               # 재관측 뒤 검증 없이 재계획 (집기 실패 · 놓임 불량)
        self._safety_released = False
        self._await_resume = False
        self._deciding: dict | None = None       # 정책 답 기다리는 사건
        self._await_human = False                # 사람 재개 승인 기다림 (_ask_human · 일시 정지)
        self._release_on_resume = False          # 재개 때 그리퍼를 열어 든 물건을 놓음 (사람이 받은 뒤)
        self._resume_replan = True               # 재개 뒤 재관측하고 재계획할지 (False: 지금 계획 검증)
        self.attempts: dict[tuple[str, str], int] = {}
        self.skipped: list[str] = []
        self.ignored: list[tuple[Stage, str]] = []
        self.held: str | None = None             # 집기 확인 뒤 놓임 확인 전까지 든 물건 (이 동안 능동 탐색 잠금)
        self.check_fails: dict[str, int] = {}    # 물건별 집기 전 확인 실패 수
        self.unconfirmed: dict[str, str] = {}    # 위치 확인 불가로 뺀 물건 → 사유 (부분 완료 보고)
        self.edge_searches = 0                   # 이번 주문 가장자리 보러 가기 횟수
        self.missing: dict[str, str] = {}        # 보이는 물건 주문: 다시 봐도 없어 뺀 물건 → 사유
        self._missing_n: dict[str, int] = {}     # 상품별 뺀 수 (새 물건 더하기에서 그만큼 덜 셈 → 더했다 뺐다 반복 막음)
        self.relocating = False                  # CHECK_NEXT 가 '다시 찾기'(잃음 · 놓침) 인가 (화면 세부 단계)
        self._plan_fail_why = ""
        self._plan_fail_short: dict[str, int] = {}
        self._box_recheck = False                # 상자 확인 '크게 다름' 으로 사람 호출 → 재개하면 상자 확인부터
        self._final_look = False                 # 보이는 물건 주문: 끝내기 전 작업대 다시 보는 중 (12-03 실물: 마이쮸 남기고 완료)
        self._final_looked = False               # 이번 '다 놓음' 에서 이미 다시 봤음 (새 물건을 더하면 다시 False)
        self._box_ok_offer = False               # 사람 확인 '상자 안이 계획과 다름' 에서 '있음' 버튼 (인식 못 했지만 사람이 봤음, 12-03)
        self.refixes: dict[str, int] = {}        # 물건별 상자 안 다시 놓기 횟수
        self._refixing: dict[str, PlanStep] = {} # 다시 집어 놓는 중인 물건 (놓은 목록에서 뺀 동안). 재계획이면 잰 자리로 잠금
        self.scene_order = False                 # '보이는 물건' 주문 (작업대에 새로 보인 물건을 주문에 더함)
        # 복구 (docs/2026-12-03-LLM복구-설계.md): 보류한 물건 → 이유 · 상품, 답 기다리는 요청, 물건별 실패 수
        self.aside: dict[str, str] = {}
        self._aside_product: dict[str, str] = {}
        self._recovering: dict | None = None
        self._recover_seq = 0                    # 복구 요청 번호 (늦게 온 옛 요청의 답 거르기)
        self.fails: dict[str, int] = {}
        self.avoid_tracks: set[str] = set()      # 보류 물건 트랙 → 계획이 다시 고르지 않게 (PLAN_REQ avoid)
        self._recover_motion: tuple | None = None  # (동작, 복구 단계, 끝나면 할 일) — 원래 자리 내려놓기 등
        self._box_items: dict = {}               # 마지막 상자 확인 항목 (복구 동작이 씀)
        self.volume_of: Callable[[str], float] | None = None   # 상품 → 부피 (조립이 채움, 계획 실패 때 뺄 물건 고르기)
        # 재관측 때 작업대에 '주문에 없이 더 보이는' 물건 {상품: 개수} (실물 노드가 채움). 인자 = 아직 안 놓은 {상품: 개수}
        self.scene_extras: Callable[[dict], dict] | None = None

        for kind in (Ev.ORDER, Ev.CONFIRM, Ev.CANCEL, Ev.RESUME, Ev.PAUSE, Ev.SAFETY_STOP, Ev.SAFETY_RELEASE,
                     Ev.GRASP_OK, Ev.GRASP_BAD, Ev.SCENE_STALE,
                     Ev.VERDICT, Ev.SCENE_READY, Ev.PLAN_READY, Ev.PLAN_FAILED, Ev.PLAN_VALID,
                     Ev.PLAN_INVALID, Ev.STEP_DONE, Ev.VERIFY_OK, Ev.VERIFY_BAD, Ev.DECISION,
                     Ev.CHECK_OK, Ev.CHECK_FAIL, Ev.CHECK_NOTE, Ev.SEARCH_DONE, Ev.BOX_RESULT, Ev.RECOVER_DECISION):
            bus.subscribe(kind, self.on_event)

    # ================================================================ 입구
    def on_event(self, ev: Event) -> None:
        if self.stage in TERMINAL and ev.kind != Ev.ORDER:
            return self._ignore(ev)
        # 어느 단계에서든 먼저 처리하는 것
        if ev.kind == Ev.CANCEL and self.stage not in (Stage.READY, *TERMINAL):
            if ev.order_id in ("", self.order_id):
                return self._finish(Stage.CANCELLED, "사용자 취소")
        if ev.kind == Ev.SAFETY_STOP and self.stage not in (Stage.READY, *TERMINAL):
            return self._safety_stop(str(ev.data or "안전 입력"))
        if ev.kind == Ev.PAUSE and self.stage in PAUSABLE and not self._await_human:
            if ev.order_id in ("", self.order_id):
                return self._user_pause(str(ev.data or "사용자 일시 정지"))
        if ev.kind != Ev.ORDER and ev.order_id and ev.order_id != self.order_id:
            return self._ignore(ev)

        h = self._table().get((self.stage, ev.kind))
        if h is None:
            return self._ignore(ev)
        h(ev)

    def _table(self):
        S, E = Stage, Ev
        return {
            (S.READY, E.ORDER): self._on_order,
            (S.DONE, E.ORDER): self._on_order,
            (S.CANCELLED, E.ORDER): self._on_order,
            (S.FAILED, E.ORDER): self._on_order,
            (S.PERCEIVE, E.SCENE_READY): self._on_first_scene,
            (S.PLAN, E.PLAN_READY): self._on_plan,
            (S.REPLAN, E.PLAN_READY): self._on_plan,
            (S.PLAN, E.PLAN_FAILED): self._on_plan_failed,
            (S.REPLAN, E.PLAN_FAILED): self._on_plan_failed,
            (S.WAIT_CONFIRM, E.CONFIRM): self._on_confirm,
            (S.EXECUTE, E.STEP_DONE): self._on_step_done,
            (S.EXECUTE, E.GRASP_OK): self._on_grasp_ok,        # 들고 감 → 능동 탐색 잠금 (계속 진행)
            (S.EXECUTE, E.GRASP_BAD): self._on_grasp_bad,
            (S.EXECUTE, E.VERDICT): self._on_verdict,
            (S.VERIFY, E.VERDICT): self._on_verdict,
            (S.VERIFY, E.VERIFY_OK): self._on_verify_ok,
            (S.VERIFY, E.VERIFY_BAD): self._on_verify_bad,
            (S.REOBSERVE, E.SCENE_READY): self._on_reobserved,
            (S.CHECK_NEXT, E.CHECK_OK): self._on_check_ok,
            (S.CHECK_NEXT, E.CHECK_FAIL): self._on_check_fail,
            (S.CHECK_NEXT, E.CHECK_NOTE): lambda ev: self._say(str(ev.data)),
            (S.REOBSERVE, E.CHECK_NOTE): lambda ev: self._say(str(ev.data)),
            (S.BOX_CHECK, E.CHECK_NOTE): lambda ev: self._say(str(ev.data)),
            (S.BOX_CHECK, E.BOX_RESULT): self._on_box_result,
            (S.REOBSERVE, E.SEARCH_DONE): self._on_search_done,
            (S.PERCEIVE, E.SCENE_STALE): self._on_scene_stale,
            (S.REOBSERVE, E.SCENE_STALE): self._on_scene_stale,
            (S.REOBSERVE, E.PLAN_VALID): self._on_plan_valid,
            (S.REOBSERVE, E.PLAN_INVALID): lambda ev: self._replan("계획 무효"),
            (S.REOBSERVE, E.RESUME): self._on_resume,
            (S.PAUSED, E.DECISION): self._on_decision,
            (S.PAUSED, E.RECOVER_DECISION): self._on_recover_decision,
            (S.PAUSED, E.RESUME): self._on_human_resume,
            (S.SAFETY_STOP, E.SAFETY_RELEASE): self._on_safety_release,
            (S.SAFETY_STOP, E.RESUME): self._on_safety_resume,
        }

    # ================================================================ 정상 흐름
    def _on_order(self, ev: Event) -> None:
        self.order_id = ev.order_id or f"order-{ev.seq}"
        self.items = {f"{p}#{i + 1}": p for p, n in dict(ev.data["items"]).items() for i in range(int(n))}
        self.plan, self.idx, self.placed = None, 0, {}
        self.version, self.replans, self.reobserves, self.confirmed = 0, 0, 0, False
        self._force_replan, self._safety_released, self._await_resume = False, False, False
        self._deciding, self._await_human, self.attempts, self.skipped = None, False, {}, []
        self._release_on_resume, self._resume_replan = False, True
        self.held, self.check_fails, self.unconfirmed = None, {}, {}
        self._box_recheck, self.refixes, self._refixing = False, {}, {}
        self._box_ok_offer = False
        self._final_look = self._final_looked = False
        self._box_mode, self._start_checked, self._box_after_replan = "place", False, False
        self.scene_order = bool(ev.data.get("scene", False))
        self.aside, self._aside_product, self._recovering, self.fails = {}, {}, None, {}
        self.avoid_tracks, self._recover_motion, self._box_items = set(), None, {}
        self.edge_searches = 0
        self.missing, self._missing_n = {}, {}
        self._go(Stage.PERCEIVE, "주문 접수")
        self._emit(Ev.PERCEIVE_REQ)

    def _on_scene_stale(self, ev: Event) -> None:
        """관측 요청 뒤 새 프레임이 없음: 고장 알림만 하고 계속 기다린다 (사람 재개 승인을 요구하지 않음).
        오래된 장면으로 계획 · 재개하지 않는 것은 그대로 — 프레임이 오면 관측 작업자가 SCENE_READY 를 낸다."""
        self._say(f"새 프레임 기다리는 중 ({ev.data}) — 카메라 · 로봇 자세 연결 확인")

    def _on_first_scene(self, ev: Event) -> None:
        self._request_plan(Stage.PLAN, "첫 계획")

    def _on_plan(self, ev: Event) -> None:
        plan: Plan = ev.data
        if plan.version != self.version:
            return self._ignore(ev)
        first = self.plan is None
        self.plan, self.idx, self.reobserves = plan, 0, 0
        self.placed = {s.item_id: s for s in plan.fixed} or self.placed   # 실제 위치로 갱신된 잠금
        self._refixing = {}                                    # 다시 놓던 물건은 잰 자리로 잠겨 placed 에 들어감
        if first or self.cfg.confirm_replan:
            self.confirmed = False
            self._go(Stage.WAIT_CONFIRM, f"계획 v{plan.version} 미리 보기")
            self._emit(Ev.PREVIEW, plan)
        elif self._box_after_replan:                           # 상자를 따라간 뒤 새 자리로 재계획 → 새 기준으로 상자 안 다시 판정
            self._box_after_replan = False
            self._box_check(f"재계획 v{plan.version} 적용 → 상자 안 다시 보기")
        else:
            self._next_step(f"재계획 v{plan.version} 적용")

    def _on_plan_failed(self, ev: Event) -> None:
        if ev.plan_version != self.version:
            return self._ignore(ev)
        if self.cfg.edge_search and self.edge_searches < self.cfg.max_edge_searches:
            self.edge_searches += 1                           # 가장자리에 걸려 빠진 그 물건이 있으면 먼저 보러 감
            self._plan_fail_why = str(ev.data)
            self._plan_fail_short = dict(getattr(ev.data, "short", None) or {})
            need: dict[str, int] = {}
            for iid, p in self.items.items():
                if iid not in self.placed:
                    need[p] = need.get(p, 0) + 1
            self._go(Stage.REOBSERVE, f"계획 실패({ev.data}) → 가장자리 · 전에 본 자리 확인 {self.edge_searches}/"
                                      f"{self.cfg.max_edge_searches}")
            return self._emit(Ev.SEARCH_REQ, {"need": need})
        if self._drop_missing(getattr(ev.data, "short", None) or {}):
            return
        self._recover_or_human("PLAN_FAILED", None, self._facts_volume(), f"계획 실패({ev.data}) — 물건 · 상자를 확인하고 "
                               f"정리한 뒤 재개하거나 취소하세요", candidates=self._unplaced())

    def _on_confirm(self, ev: Event) -> None:
        self.confirmed = True
        if self.cfg.box_locate_start and not self._start_checked:
            self._start_checked = True
            return self._box_check("빈 상자 확인 (상자 종류 · 자리)", mode="start")
        self._next_step("사용자 확인")

    def _next_step(self, why: str) -> None:
        assert self.plan is not None
        if self.idx >= len(self.plan.steps):
            if self.scene_order and self.scene_extras is not None and not self._final_looked and self.held is None:
                self._final_looked = self._final_look = True    # 끝내기 전 작업대 전체를 한 번 더 봄 → 남은 물건이면 주문에 더함
                self._go(Stage.REOBSERVE, "다 놓음 → 끝내기 전 작업대 다시 보기")
                return self._emit(Ev.PERCEIVE_REQ, {"look_home": True})
            return self._finish(Stage.DONE, self._done_why())
        step = self.plan.steps[self.idx]
        self.relocating = False
        if step.refix:                                         # 상자 안 다시 집기: 작업대 위치 확인 대상이 아님 (12-02 실물:
            self._go(Stage.EXECUTE, f"{step.item_id} 상자 안 다시 집기 ({why})")   # 확인 3번 실패 → 건너뜀 → 그 자리에 다른 물건)
            self._emit(Ev.EXEC_STEP, step)
            return
        if self.cfg.check_next and self.held is None:          # 든 물건이 있으면(재개) 확인 · 탐색 없이 기존대로
            self._go(Stage.CHECK_NEXT, f"{step.item_id} 위치 확인 ({why})")
            self._emit(Ev.CHECK_REQ, {"step": step})
            return
        self._go(Stage.EXECUTE, why)
        self._emit(Ev.EXEC_STEP, step)

    def _done_why(self) -> str:
        parts = []
        if self.unconfirmed:
            parts.append("위치 확인 불가: " + ", ".join(f"{i} ({w})" for i, w in self.unconfirmed.items()))
        if self.aside:
            parts.append("보류: " + ", ".join(f"{i} ({w})" for i, w in self.aside.items()))
        if self.missing:
            parts.append("작업대에 없어 뺌: " + ", ".join(self.missing))
        return "부분 완료 — " + " · ".join(parts) if parts else "남은 물건 없음"

    # ================================================================ 탐색 정책
    def _lock_search(self, item: str | None, why: str) -> None:
        """held 설정 · 해제 + SEARCH_LOCK 사건 (감시 · 확인 작업자 · UI)."""
        if self.held == item:
            return
        prev, self.held = self.held, item
        self._emit(Ev.SEARCH_LOCK, {"locked": item is not None, "item": item or prev, "why": why})

    def _on_grasp_ok(self, ev: Event) -> None:
        d = ev.data
        if not self._is_current(ev, d["step"]):
            return self._ignore(ev)
        self._lock_search(d["step"].item_id, "집기 확인 — 물체를 적재 중 (놓임 확인까지 탐색 이동 안 함)")

    def _on_check_ok(self, ev: Event) -> None:
        d = ev.data
        if not self._is_current(ev, d["step"]):
            return self._ignore(ev)
        step = d["step"]
        xyz = d.get("xyz")
        tid = d.get("track_id")
        if tid and tid != step.track_id:                       # 다시 찾기: 같은 상품 다른 트랙으로 바꿔 잡음 (놓을 자리는 그대로)
            skills = tuple(replace(sk, data={**sk.data, "track": tid}) if getattr(sk, "kind", "") == "pick" else sk
                           for sk in step.skills)
            step = replace(step, track_id=tid, skills=skills)
        if xyz is not None or step is not d["step"]:           # 확인한 위치를 감시 기준(pick_xyz)으로
            new = replace(step, pick_xyz=tuple(float(v) for v in xyz)) if xyz is not None else step
            steps = list(self.plan.steps)
            steps[self.idx] = new
            self.plan = replace(self.plan, steps=tuple(steps))
            step = new
        self._go(Stage.EXECUTE, f"{step.item_id} 위치 확인됨 ({d.get('why', '')}) → 집으러 감")
        self._emit(Ev.EXEC_STEP, step)

    def _on_check_fail(self, ev: Event) -> None:
        """확인 못 함 → 집지 않는다. 1번째: 재관측 · 재계획 (다른 트랙으로 잡혔을 수 있음). 상한: 그 물건을 빼고 다음."""
        d = ev.data
        if not self._is_current(ev, d["step"]):
            return self._ignore(ev)
        iid, why = d["step"].item_id, str(d.get("why", ""))
        n = self.check_fails[iid] = self.check_fails.get(iid, 0) + 1
        if n < self.cfg.max_check_fails:
            return self._pause_and_observe(f"{iid} 위치 확인 불가({why}) → 다시 보고 재계획", force_replan=True)
        self.unconfirmed[iid] = why
        self.items.pop(iid, None)
        if all(i in self.placed for i in self.items):
            return self._finish(Stage.DONE, self._done_why())
        self._pause_and_observe(f"{iid} 위치 확인 불가 — 다음 물체로 진행", force_replan=True)

    def _current(self) -> PlanStep | None:
        if self.plan is None or self.idx >= len(self.plan.steps):
            return None
        return self.plan.steps[self.idx]

    def _is_current(self, ev: Event, step: PlanStep) -> bool:
        return ev.plan_version == self.version and step == self._current()

    def _on_step_done(self, ev: Event) -> None:
        oc: Outcome = ev.data
        if self._recover_motion is not None and oc.step == self._recover_motion[1] and ev.plan_version == self.version:
            return self._after_recover_motion(oc)
        if not self._is_current(ev, oc.step):
            return self._ignore(ev)
        if not oc.ok:
            self.fails[oc.step.item_id] = self.fails.get(oc.step.item_id, 0) + 1
        if not oc.ok and oc.why in ("DROPPED", "GRASP_FAILED"):   # 손에 없음 → 잠금 해제 (나머지 실패는 든 채로 둠)
            self._lock_search(None, oc.why)
        if not oc.ok and oc.why == "WAIT_TIMEOUT":              # 중단 뒤 위로 빼기도 못 함 → 더 움직이지 않고 사람 확인
            return self._ask_human(f"{oc.step.item_id} 대기 자세로 못 감 — 로봇 주변 · 경로를 확인한 뒤 재개하세요")
        if not oc.ok and oc.why == "PLACE_CHECK_SHIFT":         # 내려놓기 직전 확인: 상자 안 조금 밀림 → 든 채 재계획
            return self._pause_and_observe(f"{oc.step.item_id} 내려놓기 전 상자 안 밀림 → 재계획", force_replan=True)
        if not oc.ok and oc.why == "PLACE_CHECK_BAD":           # 크게 다름 · 안 보임 → 든 채 사람 (그리퍼 안 엶)
            return self._recover_or_human("PLACE_CHECK_BAD", oc.step, {"why": oc.why},
                                          f"{oc.step.item_id} 내려놓기 전 상자 안이 계획과 다름 — 상자 안을 정리한 뒤 "
                                          f"재개하세요 (물건은 든 채 기다립니다)", replan=True)
        if not oc.ok and oc.why == "PLACE_STALL":               # 12-04: 놓기 하강이 목표 위에서 막힘 → 위로 뺀 뒤 든 채 사람
            return self._recover_or_human("PLACE_CHECK_BAD", oc.step, {"why": oc.why},   # 복구 메뉴는 같은 상황으로
                                          f"{oc.step.item_id} 내려놓다 상자 안에서 막힘 — 상자 안 · 상자 자리를 확인한 뒤 "
                                          f"재개하세요 (물건은 든 채 기다립니다)", replan=True)
        if not oc.ok and self.cfg.check_next and not self.cfg.policy:
            if oc.why in RELOCATE_WHYS:                         # 잡으러 가다 잃음 → 마지막 본 자리 바로 위부터
                return self._relocate(oc.step, oc.why, 0)
            if oc.why == "DROPPED":                             # 운반 중 놓침 → 어디 떨어졌는지 모름: 작업대 전체부터
                return self._relocate(oc.step, "운반 중 놓침", 1)
        if oc.ok:
            self._go(Stage.VERIFY, f"{oc.step.item_id} 놓음 → 확인")
            self._emit(Ev.VERIFY_REQ, oc.step)
        elif self.cfg.policy:
            self._ask(oc.why or "GRASP_FAILED", oc.step)
        else:                                                   # 3장 '물체를 놓침': 이전 위치를 믿지 않음
            self._pause_and_observe(f"{oc.step.item_id} 실패({oc.why})", force_replan=True)

    def _on_grasp_bad(self, ev: Event) -> None:
        """집기 직후 확인 실패: 엉뚱한 물건 · 덜 잡음일 수 있어 들고 계속 가지 않는다. 사람이 받은 뒤 그리퍼를 연다."""
        d = ev.data
        if not self._is_current(ev, d["step"]):
            return self._ignore(ev)
        if d.get("code") == "LEFT_BEHIND":                      # 물건은 작업대에 그대로 → 손은 빔: 사람 없이 열고 다시 봄 · 재계획
            self._emit(Ev.STOP_MOTION)
            self._emit(Ev.RELEASE_HELD)
            self._lock_search(None, "못 잡음 → 그리퍼 열기")
            return self._pause_and_observe(f"{d['step'].item_id} 못 잡음 ({d['why']}) → 그리퍼 열고 다시 집기",
                                           force_replan=True)
        iid = d['step'].item_id
        self.fails[iid] = self.fails.get(iid, 0) + 1
        self._recover_or_human("GRASP_BAD", d["step"], {"why": d["why"], "code": d.get("code", "")},
                               f"{iid} 집기 확인 실패({d['why']}) — 그리퍼의 물건을 손으로 받은 뒤 재개하세요 "
                               f"(재개하면 그리퍼가 열립니다)", release=True)

    def _on_verify_ok(self, ev: Event) -> None:
        step: PlanStep = ev.data
        if not self._is_current(ev, step):
            return self._ignore(ev)
        self.placed[step.item_id] = replace(step, refix=False)
        self._refixing.pop(step.item_id, None)
        self.idx += 1
        self.reobserves = 0
        self._lock_search(None, f"{step.item_id} 놓임 확인")    # 놓임 확인 뒤에만 탐색 잠금 해제
        last = self.plan is None or self.idx >= len(self.plan.steps)
        if self.cfg.box_check and (not last or self.cfg.box_check_last):
            return self._box_check(f"{step.item_id} 놓음 → 상자 안 다시 보기", step.item_id)
        self._next_step(f"{step.item_id} 확인 완료")

    # ================================================================ 상자 확인 (docs/2026-12-02-상자확인-설계.md)
    def _box_check(self, why: str, item: str = "", mode: str = "place") -> None:
        self._box_mode = mode
        remaining = [s.item_id for s in self.plan.steps[self.idx:] if s.item_id not in self.placed] \
            if self.plan is not None else []
        self._go(Stage.BOX_CHECK, why)
        self._emit(Ev.BOX_CHECK_REQ, {"item": item, "mode": mode, "remaining": remaining})

    def _refix_target(self, items: dict):
        """'크게 다름' 물건 중 다시 놓을 하나 (잰 자리가 있는 것만 · 횟수 남은 것). 안 보임이 섞였거나 없으면 None → 사람."""
        if any(it.get("status") == "unseen" for it in items.values()):
            return None
        by_tid = {s.track_id: s for s in self.placed.values()}
        for tid, it in items.items():
            s = by_tid.get(tid)
            if it.get("status") == "bad" and s is not None and self.refixes.get(s.item_id, 0) < self.cfg.max_refix:
                m = it.get("meas")                       # 잰 자리 = 집을 자리 (감시 '크게 이동' 기준). 높이는 트랙과 같게 놓은 바닥
                return replace(s, pick_xyz=(float(m[0]), float(m[1]), s.target[2])) if m else s
        return None

    def _refix(self, step: PlanStep, why: str) -> None:
        """상자 안 물건이 계획과 크게 다름 → 밀지 않고 다시 집어 계획 자리에 놓는다 (사용자 12-02).
        놓은 목록에서 빼고 지금 순서 앞에 끼워 바로 실행 (집기 전 위치 확인 생략: 상자 안이라 확인 일꾼 대상이 아님).
        트랙은 상자 확인이 잰 자리로 고쳐 두었으므로 집기는 그 자리로, 놓기는 계획 자리로 간다."""
        assert self.plan is not None
        iid = step.item_id
        self.refixes[iid] = self.refixes.get(iid, 0) + 1
        self.placed.pop(iid, None)
        step = self._refixing[iid] = replace(step, refix=True)
        steps = self.plan.steps
        self.plan = replace(self.plan, steps=steps[:self.idx] + (step,) + steps[self.idx:])
        self.relocating = False
        self._go(Stage.EXECUTE, f"상자 안 {iid} 크게 다름 ({why}) → 다시 집어 놓기 {self.refixes[iid]}/{self.cfg.max_refix}")
        self._emit(Ev.EXEC_STEP, step)

    def _on_box_result(self, ev: Event) -> None:
        if ev.plan_version != self.version:
            return self._ignore(ev)
        d = ev.data or {}
        st, why = d.get("status", "bad"), d.get("why", "")
        box = d.get("box") or {}
        if st == "box":                                         # 상자 찾기: 크게 밀림 · 못 찾음 · 다른 상자 · 기울어짐 · 범위 밖
            self._box_recheck = True
            return self._recover_or_human("BOX_PROBLEM", None, {"decision": box.get("decision", ""), "why": why},
                                          f"상자 {BOX_KO.get(box.get('decision'), '확인 실패')} ({why}) — 상자를 "
                                          f"확인한 뒤 재개하세요")
        if st == "shift":                                       # 잰 자리(상자 좌표)로 믿는 자리 고침
            by_tid = {s.track_id: s for s in self.placed.values()}
            for tid, it in (d.get("items") or {}).items():
                s = by_tid.get(tid)
                if s is not None and it.get("meas_in_box"):
                    self.placed[s.item_id] = replace(s, in_box=tuple(float(v) for v in it["meas_in_box"]))
        if box.get("decision") == "follow" and self._box_mode == "place":   # 상자 이동: 새 자리로 재계획 → 다시 판정
            self._box_after_replan = True
            return self._pause_and_observe(f"상자 이동 따라감 ({box.get('why', '')}) → 새 자리로 재계획",
                                           force_replan=True)
        if st == "ok":
            return self._next_step(f"상자 확인: {why}")
        if st == "shift":                                       # 조금 밀림 → 확인이 실제 자리로 고쳐 둠 → 새 장면으로 잠금 재계획
            # 재관측을 거쳐야 계획 일꾼이 고친 자리가 든 새 장면을 씀 (12-02 실물: 옛 장면으로 재계획 → 감시가 '놓은 물건 이동')
            return self._pause_and_observe(f"상자 안 물건 밀림 ({why}) → 실제 자리로 재계획", force_replan=True)
        if st == "bad":
            fix = self._refix_target(d.get("items") or {})
            if fix is not None:
                return self._refix(fix, why)
        self._box_recheck = True                                # 크게 다름 · 안 보임 → 사람 → 재개하면 상자 확인부터
        self._box_items = d.get("items") or {}
        self._recover_or_human("BOX_ITEMS_BAD", None, self._facts_box(self._box_items),
                               f"상자 안이 계획과 다름 ({why}) — 상자 안 물건을 정리한 뒤 재개하세요 "
                               f"(계획대로 놓여 있는데 인식만 못 했으면 '있음')",
                               candidates=self._box_bad_items(self._box_items), box_ok=True)

    def _on_verify_bad(self, ev: Event) -> None:
        step: PlanStep = ev.data
        if not self._is_current(ev, step):
            return self._ignore(ev)
        if self.cfg.policy:
            return self._ask("PLACE_OFFSET", step, {"within_tol": False})
        self._pause_and_observe(f"{step.item_id} 놓임 불량", force_replan=True)

    # ================================================================ 정책 (설계 6장: 예외 때만 한 번, 허용 도구 1개)
    def _ask(self, kind: str, step: PlanStep, data: dict | None = None) -> None:
        key = (kind, step.item_id)
        n = self.attempts[key] = self.attempts.get(key, 0) + 1
        self._emit(Ev.STOP_MOTION)
        self._go(Stage.PAUSED, f"{step.item_id} {kind} → 정책 판단")
        self._deciding = {"kind": kind, "item": step.item_id, "attempt": n, "data": dict(data or {}), "step": step}
        self._emit(Ev.DECIDE_REQ, {k: v for k, v in self._deciding.items() if k != "step"})

    def _on_decision(self, ev: Event) -> None:
        d, req = ev.data, self._deciding
        if req is None or ev.plan_version != self.version or d.get("item") != req["item"]:
            return self._ignore(ev)
        self._deciding = None
        act, step = d["action"], req["step"]
        if act == "accept":                                    # 허용치 안 → 놓은 것으로 받아들임
            self.placed[step.item_id] = step
            self.idx += 1
            self._lock_search(None, f"{step.item_id} 놓음 받아들임")
            return self._next_step(f"{step.item_id} 받아들임 ({d.get('by')})")
        if act == "skip_item":
            self.items.pop(step.item_id, None)
            self.skipped.append(step.item_id)
            if all(i in self.placed for i in self.items):
                return self._finish(Stage.DONE, f"{step.item_id} 건너뛰고 완료")
            return self._pause_and_observe(f"{step.item_id} 건너뜀 ({d.get('by')})", force_replan=True)
        if act in REPLAN_ACTIONS:
            return self._pause_and_observe(f"{act} ({d.get('by')})", force_replan=True)
        if act == "abort":
            return self._finish(Stage.FAILED, f"정책: 중단 ({d.get('reason')})")
        self._await_human, self._release_on_resume, self._resume_replan = True, False, True   # ask_human · 그 밖
        self._say(f"사람 확인 필요: {d.get('reason')}")

    # ================================================================ 복구 (docs/2026-12-03-LLM복구-설계.md)
    def _recover_or_human(self, situation: str, step: PlanStep | None, facts: dict, human_msg: str,
                          candidates=(), **human_kw) -> None:
        """복구 꺼짐 → 지금처럼 사람. 켜짐 → 멈추고 복구 판단 요청 (답은 RECOVER_DECISION, PAUSED 에서 받음)."""
        if not self.cfg.recover:
            return self._ask_human(human_msg, **human_kw)
        item = step.item_id if step is not None else ""
        key = (situation, item)
        n = self.attempts[key] = self.attempts.get(key, 0) + 1
        self._emit(Ev.STOP_MOTION)
        self._deciding = None
        self._go(Stage.PAUSED, f"{situation}{' ' + item if item else ''} → 복구 판단: {human_msg}")
        self._recover_seq += 1
        self._recovering = {"situation": situation, "item": item, "step": step, "human_msg": human_msg,
                            "human_kw": dict(human_kw), "seq": self._recover_seq}
        self._emit(Ev.RECOVER_REQ, {"situation": situation, "item": item, "attempt": n, "held": self.held is not None,
                                    "facts": dict(facts), "candidates": list(candidates), "seq": self._recover_seq})

    def _on_recover_decision(self, ev: Event) -> None:
        d, req = ev.data, self._recovering
        if req is None or ev.plan_version != self.version or d.get("for_item") != req["item"] \
                or d.get("seq") != req.get("seq") or d.get("situation", req["situation"]) != req["situation"]:
            return self._ignore(ev)
        self._recovering = None
        self._say(f"복구: {d['action']} ({d.get('by')}) — {d.get('reason', '')}")
        self._run_recovery(d["action"], d.get("item", ""), req, d)

    def _run_recovery(self, action: str, item: str, req: dict, d: dict | None = None) -> None:
        why = f"{req['situation']} 복구 ({(d or {}).get('by', '')})"
        if action == "reobserve_all":
            self.replans = 0                                   # 복구 뒤 재계획은 새로 셈
            return self._pause_and_observe(f"복구: 다시 보기 ({why})", force_replan=True)
        step: PlanStep | None = req.get("step")
        sit = req["situation"]
        if action == "set_aside_item" and item in self.items:
            if item == self.held:                              # 든 물건 → 원래 자리에 먼저 내려놓고 보류 (손에 든 채 다음 집기 금지)
                hs = self._held_step()
                if hs is not None:
                    return self._start_recover_motion("set_aside_held", self._origin_step(hs, False), "aside", sit)
            else:
                return self._set_aside(item, sit)
        if action == "end_order_hold":
            if self.held is None:
                return self._hold_order(sit)
            step = step or self._held_step()
            if step is not None:
                return self._start_recover_motion(action, self._origin_step(step, False), "aside_finish", sit)
        motions = {"put_back": "reobserve", "release_at_origin": "reobserve", "set_aside_held": "aside",
                   "put_back_then_box_check": "box_check", "set_aside_held_then_box_check": "aside_box_check"}
        if action in motions and step is not None:
            return self._start_recover_motion(action, self._origin_step(step, False), motions[action], sit)
        if action == "set_aside_from_box" and item in self.placed:
            rstep = self._from_box_step(item)
            if rstep is not None:
                return self._start_recover_motion(action, rstep, "aside_box_check", sit)
        if action == "refix_once_more":
            for i in list(self.refixes):
                self.refixes[i] = max(0, self.refixes[i] - 1)
            fix = self._refix_target(self._box_items)
            if fix is not None:
                self._box_recheck = False
                return self._refix(fix, "복구: 한 번 더 다시 놓기")
        if action == "accept_measured":
            self._box_recheck = False
            by_tid = {s.track_id: s for s in self.placed.values()}
            for tid, it in self._box_items.items():
                s = by_tid.get(tid)
                if s is not None and it.get("meas_in_box"):
                    self.placed[s.item_id] = replace(s, in_box=tuple(float(v) for v in it["meas_in_box"]))
            self.replans = 0
            return self._pause_and_observe("복구: 잰 자리를 믿고 재계획", force_replan=True)
        if action in ("recheck_box", "relocate_box"):
            self._box_recheck = False
            return self._box_check(f"복구: 상자 다시 보기 ({sit})", mode="start" if action == "relocate_box" else self._box_mode)
        self._ask_human(req["human_msg"], **req["human_kw"])   # 실행할 수 없는 답 → 지금처럼 사람

    def _held_step(self) -> PlanStep | None:
        cur = self._current()
        return cur if cur is not None and cur.item_id == self.held else None

    def _origin_step(self, step: PlanStep, pick_first: bool) -> PlanStep:
        """원래 집은 자리(pick_xyz)에 내려놓는 단계 (보류 · 임시 자리 없음, 설계 B). 든 물건이면 SkillMotion 이 집기를 건너뜀."""
        from .planning.plan import Skill
        stash = Skill("stash", step.item_id, {"xy": (float(step.pick_xyz[0]), float(step.pick_xyz[1]))})
        picks = tuple(sk for sk in step.skills if getattr(sk, "kind", "") == "pick") if pick_first else ()
        return replace(step, skills=picks + (stash,), refix=False)

    def _from_box_step(self, iid: str) -> PlanStep | None:
        """상자 안 물건을 집어(상자 확인이 잰 자리) 처음 집었던 자리로."""
        s = self.placed[iid]
        if not any(getattr(sk, "kind", "") == "pick" for sk in s.skills):
            return None
        meas = (self._box_items.get(s.track_id) or {}).get("meas")
        st = self._origin_step(s, True)                        # stash 는 처음 집은 자리 (pick_xyz 를 바꾸기 전)
        if meas:
            st = replace(st, pick_xyz=(float(meas[0]), float(meas[1]), s.target[2]))
        return st

    def _start_recover_motion(self, action: str, rstep: PlanStep, after: str, why: str) -> None:
        self._recover_motion = (action, rstep, after, why)
        self._go(Stage.EXECUTE, f"복구: {action} — {rstep.item_id} 원래 자리로")
        self._emit(Ev.EXEC_STEP, rstep)

    def _after_recover_motion(self, oc: Outcome) -> None:
        action, rstep, after, why = self._recover_motion
        self._recover_motion = None
        if not oc.ok:                                          # 복구 동작 자체 실패 → 사람 (설계 4장)
            return self._ask_human(f"복구 동작 실패 ({action} {rstep.item_id}: {oc.why}) — 로봇 · 물건을 확인한 뒤 "
                                   f"재개하세요", replan=True)
        iid = rstep.item_id
        self._lock_search(None, f"복구: {iid} 내려놓음")
        if after in ("aside", "aside_box_check", "aside_finish"):
            self.placed.pop(iid, None)
            if rstep.track_id:
                self.avoid_tracks.add(rstep.track_id)
            if after == "aside_finish":
                self.aside[iid], self._aside_product[iid] = why, self.items.pop(iid, "")
                return self._hold_order(why)
            if after == "aside":
                return self._set_aside(iid, why)
            self.aside[iid], self._aside_product[iid] = why, self.items.pop(iid, "")
            self._drop_from_plan(iid)                          # 옛 계획 단계로 다시 집어 상자에 넣지 않게
        if after in ("box_check", "aside_box_check"):
            return self._box_check(f"복구 뒤 상자 확인 ({action})")
        self.replans = 0
        self._pause_and_observe(f"복구: {iid} 원래 자리에 내려놓음 → 다시 보고 재계획", force_replan=True)

    def _set_aside(self, iid: str, why: str) -> None:
        """물건을 주문에서 빼고 보류로 기록 (작업대에 그대로). 남은 게 없으면 부분 완료, 있으면 다시 보고 재계획."""
        self.aside[iid] = why
        self._aside_product[iid] = self.items.pop(iid, "")
        for st in (self.plan.steps if self.plan is not None else ()):
            if st.item_id == iid and st.track_id:
                self.avoid_tracks.add(st.track_id)
        if all(i in self.placed for i in self.items):
            return self._finish(Stage.DONE, self._done_why())
        self.replans = 0
        self._pause_and_observe(f"{iid} 보류 ({why}) → 남은 물건으로 재계획", force_replan=True)

    def _hold_order(self, why: str) -> None:
        """주문 보류로 끝냄: 아직 안 놓은 물건을 모두 보류로 기록 (기록 없이 사라지지 않게, 설계 반목표)."""
        for i in self._unplaced():
            self.aside[i] = f"주문 보류 ({why})"
            self._aside_product[i] = self.items.pop(i, "")
        self._finish(Stage.DONE if self.placed else Stage.FAILED, "복구: 주문 보류 — " + self._done_why())

    def _drop_missing(self, short: dict) -> bool:
        """보이는 물건 주문: 가장자리 · 전에 본 자리까지 다시 봐도 작업대에 없는 물건을 주문에서 빼고 재계획.
        수는 카메라로 센 것이라 '없음' 도 카메라 판단을 따름 (12-04 실물: 한 마이쮸가 트랙 2개 → 2개로 더함 → 사람).
        뺄 물건 = 안 놓고 · 안 들고 · 다시 놓는 중 아닌 것 중 나중에 더한 것부터. 사람이 정한 주문은 빼지 않음."""
        if not (self.scene_order and self.cfg.drop_missing and short):
            return False
        cand = [i for i in self.items if i not in self.placed and i not in self._refixing and i != self.held]
        drop: list[str] = []
        for p, n in short.items():
            mine = [i for i in reversed(cand) if self.items[i] == p]
            if len(mine) < int(n):
                return False                                    # 셈이 안 맞음 → 사람이 봄
            drop += mine[:int(n)]
        for i in drop:
            p = self.items.pop(i)
            self.missing[i] = "다시 봐도 작업대에 없음"
            self._missing_n[p] = self._missing_n.get(p, 0) + 1
            self._drop_from_plan(i)
        self.edge_searches = 0                                  # 남은 물건에서 또 못 찾으면 다시 보러 갈 수 있게
        self._say("작업대에 없어 주문에서 뺌: " + ", ".join(drop))
        if not self._unplaced():
            return self._finish(Stage.DONE if self.placed else Stage.FAILED, self._done_why()) or True
        self._request_plan(Stage.REPLAN, f"없는 물건 뺌 ({', '.join(drop)}) → 남은 물건으로 재계획")
        return True

    def _drop_from_plan(self, iid: str) -> None:
        if self.plan is None:
            return
        steps = self.plan.steps
        keep = steps[:self.idx] + tuple(st for st in steps[self.idx:] if st.item_id != iid)
        if len(keep) != len(steps):
            self.plan = replace(self.plan, steps=keep)

    def _unplaced(self) -> list[str]:
        return [i for i in self.items if i not in self.placed]

    def _facts_volume(self) -> dict:
        vol = {}
        for i in self._unplaced():
            try:
                vol[i] = float(self.volume_of(self.items[i])) if self.volume_of is not None else 0.0
            except Exception:
                vol[i] = 0.0
        return {"volume": vol}

    def _fail_counts(self) -> dict:
        return {i: self.fails.get(i, 0) + self.check_fails.get(i, 0) for i in self._unplaced()}

    def _facts_box(self, items: dict) -> dict:
        by_tid = {s.track_id: s for s in self.placed.values()}
        refix_left = sum(1 for tid, it in items.items() if it.get("status") == "bad" and tid in by_tid
                         and self.refixes.get(by_tid[tid].item_id, 0) < self.cfg.max_refix)
        return {"unseen": any(it.get("status") == "unseen" for it in items.values()), "refix_left": refix_left,
                "items": {tid: it.get("status") for tid, it in items.items()}}

    def _box_bad_items(self, items: dict) -> list[str]:
        by_tid = {s.track_id: s for s in self.placed.values()}
        return [by_tid[tid].item_id for tid, it in items.items() if it.get("status") == "bad" and tid in by_tid]

    def _ask_human(self, why: str, release: bool = False, replan: bool = True, box_ok: bool = False) -> None:
        """정지 → PAUSED 에서 사람 재개 승인(RESUME) 또는 취소를 기다림.
        box_ok: 상자 안 확인이 '다름' 일 때 '있음' (RESUME data box_ok) 으로 계획대로 놓였다고 받아들일 수 있음."""
        self._emit(Ev.STOP_MOTION)
        self._box_ok_offer = box_ok
        self._deciding = self._recovering = self._recover_motion = None
        self._await_human, self._release_on_resume, self._resume_replan = True, release, replan
        self._go(Stage.PAUSED, f"사람 확인 필요: {why}")

    def _user_pause(self, why: str) -> None:
        replan = self.stage == Stage.REPLAN or self._force_replan      # 재계획하던 중이면 재개 때도 재계획
        self._emit(Ev.STOP_MOTION)
        self._deciding = self._recovering = self._recover_motion = None
        self._await_human, self._release_on_resume, self._resume_replan = True, False, replan
        self._box_ok_offer = False
        self._go(Stage.PAUSED, f"{why} — 재개 승인을 기다립니다")

    def _on_human_resume(self, ev: Event) -> None:
        if not self._await_human:
            return self._ignore(ev)
        box_ok = bool((ev.data or {}).get("box_ok")) if isinstance(ev.data, dict) else False
        if box_ok and not self._box_ok_offer:                  # '있음' 은 상자 안 확인 '다름' 에서만
            return self._ignore(ev)
        self._await_human, self._box_ok_offer = False, False
        if box_ok:                                             # 사람이 봤음: 상자 안 = 계획 → 상자 확인 '그대로' 와 같게 다음 물건
            self.replans, self._box_recheck, self._box_items = 0, False, {}
            return self._next_step("사람 확인: 상자 안 계획대로 있음")
        if self._release_on_resume:
            self._release_on_resume = False
            self._emit(Ev.RELEASE_HELD)
            self._lock_search(None, "사람 확인 뒤 그리퍼 열기")
        self.replans = 0                                       # 사람이 확인했으니 재계획 횟수를 새로 셈
        if self._box_recheck and self.held is None:
            self._box_recheck = False
            return self._box_check("사람 확인 뒤 상자 다시 보기", mode=self._box_mode)
        self._box_recheck = False
        self._pause_and_observe("사람 확인 뒤 재개", force_replan=self._resume_replan)

    # ================================================================ 예외 흐름
    def _on_verdict(self, ev: Event) -> None:
        v: Verdict = ev.data
        if ev.plan_version != self.version:
            return self._ignore(ev)
        if v.mode in (Mode.CONTINUE, Mode.SLOW):
            return                                              # 속도는 동작 게이트가 모드 명령으로 처리
        if self._recover_motion is not None and v.mode != Mode.SAFETY_STOP:
            return                                              # 복구 동작은 계획 단계가 아니라 감시 기준이 없음
        if v.code == "BOX_SUSPECT" and self.cfg.box_check:      # 감시: 상자 쪽이 바뀜 (상자 좌표 비교). 꺼져 있으면 아래 REPLAN 그대로
            if self.held is not None:                           # 든 채: 내려놓기 직전 확인이 상자를 찾음 (멈추지 않음)
                return
            self._emit(Ev.STOP_MOTION)
            return self._box_check(f"감시: {v.reason}")
        if v.code == "TARGET_LOST" and self.stage == Stage.EXECUTE and self._current() is not None:
            return self._relocate(self._current(), v.reason, 0)
        if v.code == "DROP_SUSPECT":                            # 들고 있다고 믿고 계속 가지 않음
            return self._recover_or_human("DROP_SUSPECT", self._current(), {"reason": v.reason},
                                          f"{v.reason} — 그리퍼에 물건이 남아 있으면 손으로 받은 뒤 재개하세요 "
                                          f"(재개하면 그리퍼가 열립니다)", release=True)
        if v.mode == Mode.PAUSE_AND_OBSERVE:
            return self._pause_and_observe(v.reason)
        if v.mode == Mode.REPLAN:                               # 먼저 재관측해야 실제 위치로 재계획할 수 있음
            return self._pause_and_observe(v.reason, force_replan=True)
        if v.mode == Mode.SAFETY_STOP:
            return self._safety_stop(v.reason)

    def _relocate(self, step: PlanStep, why: str, start: int) -> None:
        """잡으러 가다 잃음 · 운반 중 놓침 → 멈추고 확인 작업자가 다시 찾기 (start: 0 바로 위 · 1 작업대 전체).
        찾으면 CHECK_OK → 다시 잡으러 감, 못 찾으면 CHECK_FAIL → 기존 규칙 (재관측 · 재계획 → 위치 확인 불가).
        실물(check_next)이 아니거나 물건을 든 채면 지금처럼 재관측 · 재계획."""
        if not self.cfg.check_next or self.held is not None:
            return self._pause_and_observe(f"{step.item_id} {why}", force_replan=True)
        self._emit(Ev.STOP_MOTION)
        self._await_resume = False
        avoid = [s.track_id for i, s in enumerate(self.plan.steps)
                 if i != self.idx and s.item_id not in self.placed] if self.plan is not None else []
        self.relocating = True
        self._go(Stage.CHECK_NEXT, f"{step.item_id} 다시 찾기 ({why})")
        self._emit(Ev.CHECK_REQ, {"step": step, "product": self.items.get(step.item_id), "lost": why,
                                  "start": start, "avoid": avoid})

    def _pause_and_observe(self, why: str, force_replan: bool = False) -> None:
        self._emit(Ev.STOP_MOTION)
        self._await_resume = False
        self._go(Stage.PAUSED, why)
        self._force_replan = force_replan
        self._go(Stage.REOBSERVE, "재관측")
        self._emit(Ev.PERCEIVE_REQ)

    def _on_search_done(self, ev: Event) -> None:
        if ev.plan_version != self.version:
            return self._ignore(ev)
        d = ev.data
        if d.get("found"):                                    # 그쪽을 보고 멈춰서 찍음 → 새 장면으로 다시 계획
            self._force_replan = True
            self._say(f"{d.get('what', '가장자리')} {d.get('product', '')} 다시 봄 → 재계획")
            return self._emit(Ev.PERCEIVE_REQ)
        if self._drop_missing(self._plan_fail_short):          # 보러 갈 자리도 없음 = 없음
            return
        self._recover_or_human("PLAN_FAILED", None, self._facts_volume(),
                               f"계획 실패({self._plan_fail_why}; {d.get('why', '')}) — 물건 · 상자를 확인하고 정리한 뒤 "
                               f"재개하거나 취소하세요", candidates=self._unplaced())

    def _on_reobserved(self, ev: Event) -> None:
        final, self._final_look = self._final_look, False
        if self._add_extras():
            self._force_replan = True
            self._final_looked = False                          # 새 물건까지 놓고 나면 다시 한 번 봄
        elif final:
            return self._finish(Stage.DONE, self._done_why() + " (끝내기 전 작업대 다시 봄: 남은 물건 없음)")
        if self._force_replan or self.plan is None:
            self._force_replan = False
            return self._replan("재관측 결과로 재계획")
        self._emit(Ev.VALIDATE_REQ, {"plan": self.plan, "from_idx": self.idx})

    def _on_plan_valid(self, ev: Event) -> None:
        if ev.plan_version != self.version:
            return self._ignore(ev)
        if not self.confirmed:                                  # 확인 전에 멈췄던 계획 → 다시 확인부터
            self._go(Stage.WAIT_CONFIRM, "확인 대기로 복귀")
            return self._emit(Ev.PREVIEW, self.plan)
        self.reobserves += 1
        if self.cfg.auto_resume and self.reobserves <= self.cfg.max_reobserve:
            return self._next_step("계획 유효 → 재개")
        self._await_resume = True                               # 사용자 재개 승인 기다림
        self._say("사람 확인 필요 (재개 승인 대기)")

    def _on_resume(self, ev: Event) -> None:
        if not self._await_resume:
            return self._ignore(ev)
        self._await_resume = False
        self.reobserves = 0
        self._next_step("계획 유효 · 사용자 재개 승인")

    def _replan(self, why: str) -> None:
        if self.replans >= self.cfg.max_replans:
            return self._recover_or_human("REPLAN_LIMIT", None, {"fails": self._fail_counts()},
                                          f"재계획 {self.replans}번 넘음 ({why}) — 상황을 확인한 뒤 재개하거나 취소하세요",
                                          candidates=self._unplaced())
        self.replans += 1
        self._request_plan(Stage.REPLAN, why)

    def _add_extras(self) -> bool:
        """보이는 물건 주문: 작업대에 주문보다 더 보이는 물건을 주문에 더함 (사용자 12-02 ③ → 재계획).
        놓은 물건은 잠근 채 남은 것 + 새 것으로 다시 계획. 들고 있으면(운반 중) 놓은 뒤 재관측 때."""
        if not self.scene_order or self.scene_extras is None or self.held is not None:
            return False
        need: dict[str, int] = {}
        for iid, p in self.items.items():
            if iid not in self.placed and iid not in self._refixing:
                need[p] = need.get(p, 0) + 1
        for iid, p in self._aside_product.items():             # 보류 물건은 작업대에 남음 → 새 물건으로 세지 않음
            if p:
                need[p] = need.get(p, 0) + 1
        try:
            extra = {p: int(n) - self._missing_n.get(p, 0) for p, n in (self.scene_extras(need) or {}).items()}
            extra = {p: n for p, n in extra.items() if n > 0}           # 없어서 뺀 만큼은 덜 더함 (같은 겹친 트랙으로 또 더하지 않게)
        except Exception as e:                                  # 세기 실패로 주문이 멈추지 않게
            self._say(f"새 물건 세기 실패 ({e!r}) — 주문은 그대로")
            return False
        if not extra:
            return False
        used = (set(self.items) | set(self.placed) | set(self.unconfirmed) | set(self.skipped) | set(self.aside)
                | set(self.missing))
        for p, n in extra.items():
            k = 1
            for _ in range(n):
                while f"{p}#{k}" in used:
                    k += 1
                used.add(f"{p}#{k}")
                self.items[f"{p}#{k}"] = p
        self._say("새 물건 주문에 추가: " + ", ".join(f"{p} {n}개" for p, n in extra.items()) + " → 다시 계획")
        return True

    def _request_plan(self, stage: Stage, why: str) -> None:
        self.version += 1
        self._go(stage, why)
        # 다시 집어 놓던 물건은 못 마쳤으면 상자 확인이 잰 자리(pick_xyz)로 잠금 — 빈 칸으로 보면 다른 물건이 그 자리로 감
        fixed = dict(self.placed)
        for iid, s in self._refixing.items():
            if iid not in fixed:
                fixed[iid] = replace(s, target=s.pick_xyz, refix=False)
        remaining = [(iid, p) for iid, p in self.items.items() if iid not in fixed]
        self._emit(Ev.PLAN_REQ, {"remaining": remaining, "fixed": list(fixed.values()),
                                 "avoid": sorted(self.avoid_tracks)})

    def _safety_stop(self, why: str) -> None:
        self._emit(Ev.STOP_MOTION)
        self._recovering = self._recover_motion = None
        self._safety_released = False
        self._go(Stage.SAFETY_STOP, why)

    def _on_safety_release(self, ev: Event) -> None:
        self._safety_released = True                            # 해제만으로는 재개하지 않음 (자동 재개 금지)

    def _on_safety_resume(self, ev: Event) -> None:
        if not self._safety_released:
            return self._ignore(ev)
        if self.plan is None:                                   # 계획 전이었으면 처음부터 다시 봄
            self._go(Stage.PERCEIVE, "안전 해제 · 재개 승인")
            return self._emit(Ev.PERCEIVE_REQ)
        self._force_replan = False
        self._go(Stage.REOBSERVE, "안전 해제 · 재개 승인 → 재관측")
        self._emit(Ev.PERCEIVE_REQ)

    # ================================================================ 공통
    def _finish(self, stage: Stage, why: str) -> None:
        if stage != Stage.DONE:
            self._emit(Ev.STOP_MOTION)
        self._go(stage, why)
        self._recovering = self._recover_motion = None
        self._emit(Ev.FINISHED, {"stage": stage.value, "why": why, "placed": list(self.placed),
                                 "unconfirmed": dict(self.unconfirmed), "aside": dict(self.aside)})

    def _go(self, stage: Stage, why: str) -> None:
        prev, self.stage = self.stage, stage
        self._emit(Ev.STAGE, self._stage_data(prev, why))

    def _say(self, why: str) -> None:
        """단계는 그대로, 소식만 (사람 확인 필요 등)."""
        self._emit(Ev.STAGE, self._stage_data(self.stage, why))

    def _stage_data(self, prev: Stage, why: str) -> dict:
        return {"from": prev.value, "to": self.stage.value, "why": why,
                "needs_human": self._await_human or self._await_resume,
                "box_ok": self._await_human and self._box_ok_offer,
                "release_on_resume": self._release_on_resume,
                "phase": self._phase(), "held": self.held, "unconfirmed": dict(self.unconfirmed),
                "item": cur.item_id if (cur := self._current()) is not None else ""}

    def _phase(self) -> str:
        """화면 · 기록용 세부 단계: carrying(들고 감) · place_verify · reobserve_before_next_pick · pick."""
        if self.stage == Stage.CHECK_NEXT:
            return "relocate" if self.relocating else "reobserve_before_next_pick"
        if self.stage == Stage.VERIFY:
            return "place_verify"
        if self.stage == Stage.EXECUTE:
            return "carrying" if self.held else "pick"
        return ""

    def _emit(self, kind: str, data: object = None) -> None:
        self.bus.publish(kind, Event(kind, self.clock(), self.order_id, self.version, data))

    def _ignore(self, ev: Event) -> None:
        self.ignored.append((self.stage, ev.kind))

"""작업 상황 → 안내 방송 문장 (ROS 없이 동작, pytest). 소리 내기는 speech.py, ROS 연결은 announcer_node.py.

듣는 것 (계획 · 제어 · 수동 조작이 이미 내보내는 것만, 새 약속 없음)
  /alert                    {"kind","text","order_id","code"}  상자 선택 · 실패 · 취소 · 수동 조작 · 주문 완료(ORDER_DONE)
  /plan/preview             PackingPlan                         계획이 나옴 (+ 확인 요청)
  /pack/_action/feedback    Pack 진행                           n 번째 물건 담는 중
  /pack/_action/status      GoalStatusArray                     성공 · 실패 · 취소
/response (음성 주문 대답) 는 음성 노드가 직접 말하므로 듣지 않는다 (두 번 말하지 않게).

2026-11-29 개선 2: 계획은 물건마다 /pack goal 을 하나씩 보낸다 (pack.per_item). 그래서
  - "로봇 작업을 시작합니다" 는 주문(새 계획)마다 한 번
  - 진행 "3개 중 2번째" 의 3 은 계획 물건 수 (goal 안 total_items 는 1 이라 쓰지 않음)
  - goal 하나가 성공하면 "빼빼로 작업 끝났습니다." (예전: 매번 "상자 포장을 마쳤습니다")
  - 주문 전체가 끝나면 계획의 /alert ORDER_DONE 으로 한 번 "포장을 모두 마쳤습니다 …"
"""
from __future__ import annotations

import time

from ui.plan_view import BOX_LABELS, NAMES

# GoalStatus 값 (action_msgs/msg/GoalStatus)
SUCCEEDED, CANCELED, ABORTED = 4, 5, 6

# /alert code → 말할 문장. None 이면 알림 text 를 그대로 읽는다. "" 이면 말하지 않음
ALERT_SPEECH = {
    "BOX_SELECTED": None,                       # "1호 상자를 사용합니다. 빨간 테이프 자리에 놓아 주세요."
    "ITEMS_LEFT": "이번 상자에 다 들어가지 않는 물건이 있습니다. 화면을 확인해 주세요.",
    "BOX_FULL": "상자가 다 찼습니다. 채운 상자를 치워 주세요.",
    "USER_CANCELLED": "작업을 취소했습니다.",
    "BOX_TOO_SMALL": "물건이 상자보다 커서 더 큰 상자가 필요합니다.",
    "BOX_NOT_FOUND": "카메라에서 상자를 찾지 못했습니다. 상자 위치를 확인해 주세요.",
    "PERCEPTION_FAILED": "물건을 인식하지 못했습니다. 작업대를 확인해 주세요.",
    "PERCEPTION_UNAVAILABLE": "인식 장치가 응답하지 않습니다.",
    "ORDER_BUSY": "지금 작업 중이라 새 주문을 받지 못했습니다. 작업이 끝나면 다시 말씀해 주세요.",
    "ORDER_CANCELLED": "",                      # 정지 · 취소는 음성 노드 · 수동 조작 알림이 이미 말함
    # 마지막 물건 뒤 다시 확인 (2026-11-29): 물건 이름이 DB 영문이라 문장은 고정
    "HIDDEN_FOUND": "가려져 있던 물건을 찾았습니다. 같은 상자에 이어서 담습니다.",
    "HIDDEN_NO_SPACE": "가려져 있던 물건이 있지만 이 상자에 넣을 자리가 없습니다. 화면을 확인해 주세요.",
}
FAIL_SPEECH = "문제가 생겨 작업을 멈췄습니다. 화면을 확인해 주세요."
CONFIRM_SPEECH = "화면에서 계획을 확인하고 네 또는 아니오를 눌러 주세요."
START_SPEECH = "로봇 작업을 시작합니다. 로봇 주변에서 떨어져 주세요."
ORDER_DONE_SPEECH = "포장을 모두 마쳤습니다. 수고하셨습니다. 다음 주문은 '헬로 로키'라고 불러 주세요."


def item_name(product_id: str) -> str:
    return NAMES.get(product_id, "물건")


def eul_reul(word: str) -> str:
    """목적격 조사: 받침 있으면 '을', 없으면 '를' (몽쉘을 · 빼빼로를)."""
    ch = word[-1] if word else ""
    if "가" <= ch <= "힣":
        return word + ("을" if (ord(ch) - 0xAC00) % 28 else "를")
    return word + "를"


class Announcer:
    """상태를 기억하며 사건 하나 → 말할 문장 목록. 같은 문장은 repeat_s 안에 다시 말하지 않는다."""

    def __init__(self, confirm_required: bool = True, progress: bool = True, repeat_s: float = 4.0,
                 clock=time.monotonic, confirm_delay_s: float = 1.0, say_done: bool = True):
        self.confirm_required = confirm_required
        self.progress = progress
        self.say_done = say_done    # False: "○○ 작업 끝났습니다" 대신 계획의 CV 적재 확인(ITEM_LOADED)만 말함 (2026-11-30)
        self.repeat_s = repeat_s
        self.clock = clock
        self._said: dict[str, float] = {}
        self._items: dict[str, str] = {}          # instance_id → product_id (최근 계획)
        self._plans_seen: set[tuple] = set()
        self._progress_key = None
        self._goal_status: dict[bytes, int] = {}
        # 주문 진행 (2026-11-29): 새 계획(재계획 아님)마다 초기화
        self._started = False                     # "로봇 작업을 시작합니다" 를 이미 말함
        self._total = 0                           # 계획 물건 수
        self._done = 0                            # 성공한 물건 수
        self._goal_items: dict[bytes, tuple[str, int]] = {}   # goal_id → (마지막 instance_id, goal 안 물건 수)
        self._last_goal = None
        self.confirm_delay_s = confirm_delay_s
        self._ask_at = None                       # 확인 요청을 말할 시각 (상자 안내 뒤로 미룸)

    def _out(self, texts, guard: bool = False) -> list[str]:
        """guard: 같은 문장 repeat_s 안 반복 막기 (알림용). 계획 · 진행 · 결과는 자기 키로 이미 한 번만 말한다."""
        now, out = self.clock(), []
        for t in texts:
            if t and (not guard or now - self._said.get(t, -1e9) >= self.repeat_s):
                self._said[t] = now
                out.append(t)
        return out

    def _take_confirm(self) -> list[str]:
        if self._ask_at is None:
            return []
        self._ask_at = None
        return [CONFIRM_SPEECH]

    def tick(self) -> list[str]:
        """주기 호출 (노드 타이머). 상자 안내가 안 오면 confirm_delay_s 뒤 확인 요청."""
        if self._ask_at is not None and self.clock() >= self._ask_at:
            return self._out(self._take_confirm())
        return []

    # ---------------------------------------------------------------- /alert
    def on_alert(self, d: dict) -> list[str]:
        code, text, kind = d.get("code") or "", (d.get("text") or "").strip(), d.get("kind") or ""
        if code == "ITEM_RELOAD":               # CV 로 보니 안 담김 → 다시 담으므로 진행 개수를 되돌림 (2026-11-30)
            self._done = max(0, self._done - 1)
        if kind == "manual":                    # 수동 조작: 멈춤 · 재개 등 짧은 결과 그대로
            return self._out([text], guard=True)
        if code == "ORDER_DONE":                # 주문 전체 끝 → 한 번만, 다음 주문 안내
            self._ask_at = None
            self._started, self._progress_key = False, None
            return self._out([ORDER_DONE_SPEECH], guard=True)
        if code == "BOX_SELECTED":              # 상자 놓기 안내 → 바로 이어서 확인 요청 (놓고 나서 누르도록)
            return self._out([text], guard=True) + self._out(self._take_confirm())
        if code in ALERT_SPEECH:
            speech = ALERT_SPEECH[code]
            self._ask_at = None
            return self._out([text if speech is None else speech], guard=True)
        self._ask_at = None
        return self._out([FAIL_SPEECH], guard=True)   # 그 밖의 계획 · 제어 실패 코드

    # ---------------------------------------------------------------- /plan/preview
    def on_plan(self, plan) -> list[str]:
        items = sorted(plan.items, key=lambda it: it.sequence)
        key = (plan.order_id, plan.box_id, bool(plan.is_replan), len(items))
        if not items or key in self._plans_seen:
            return []
        self._plans_seen.add(key)
        self._progress_key = None
        if plan.is_replan:                        # 남은 물건만 다시: 이름표는 더하고 진행 수는 그대로
            self._items.update({it.instance_id: it.product_id for it in items})
            self._total = max(self._total, self._done + len(items))
        else:                                     # 새 주문 (또는 다음 상자)
            self._items = {it.instance_id: it.product_id for it in items}
            self._started, self._total, self._done = False, len(items), 0
            self._goal_items.clear()
        box = BOX_LABELS.get(plan.box_id, plan.box_id)
        if plan.is_replan:
            return self._out([f"남은 물건 {len(items)}개를 다시 계획했습니다."])
        if self.confirm_required:
            self._ask_at = self.clock() + self.confirm_delay_s
        return self._out([f"적재 계획이 나왔습니다. {box} 상자에 물건 {len(items)}개를 담습니다."])

    # ---------------------------------------------------------------- /pack 진행 · 결과
    def on_feedback(self, fb, goal_id: bytes | None = None) -> list[str]:
        if not fb.current_instance_id:
            return []
        if goal_id is not None:
            self._goal_items[goal_id] = (fb.current_instance_id, max(1, int(fb.total_items)))
            self._last_goal = goal_id
        if not self.progress:
            return []
        key = (fb.current_instance_id, int(fb.completed_items))
        if key == self._progress_key:
            return []
        self._progress_key = key
        self._ask_at = None
        texts = []
        if not self._started:                     # 주문마다 한 번
            self._started = True
            texts.append(START_SPEECH)
        pid = self._items.get(fb.current_instance_id)
        if pid is None and self._items:           # 계획에 없는 goal (상자 운반 등): 물건 진행으로 세지 않음
            return self._out(texts)
        name = item_name(pid or "")
        n = self._done + int(fb.completed_items) + 1
        total = max(self._total, int(fb.total_items), n)
        texts.append(f"{total}개 중 {n}번째, {eul_reul(name)} 담습니다." if total > 1 else f"{eul_reul(name)} 담습니다.")
        return self._out(texts)

    def _done_text(self, gid) -> str:
        """goal 하나 성공 → "빼빼로 작업 끝났습니다." (물건 여러 개 goal 이면 "물건 3개 작업 끝났습니다.")"""
        inst, count = self._goal_items.get(gid, (None, 1))
        pid = self._items.get(inst) if inst else None
        if inst is not None and pid is None and self._items:
            return ""                             # 상자 운반 등 물건이 아닌 goal
        self._done += count
        if not self.say_done:
            return ""
        if count > 1:
            return f"물건 {count}개 작업 끝났습니다."
        return f"{item_name(pid)} 작업 끝났습니다." if pid else "물건 하나 작업 끝났습니다."

    def on_status(self, statuses) -> list[str]:
        """statuses: [(goal_id 바이트, status 숫자)]. 끝 상태로 바뀐 goal 만 한 번 말한다."""
        texts = []
        for gid, st in statuses:
            if self._goal_status.get(gid) == st:
                continue
            self._goal_status[gid] = st
            if st == SUCCEEDED:
                texts.append(self._done_text(gid))
            elif st == ABORTED:
                texts.append("로봇 작업이 실패했습니다. 다시 계획합니다.")
            elif st == CANCELED:
                texts.append("로봇 작업을 멈췄습니다.")
            if st in (SUCCEEDED, ABORTED, CANCELED):
                self._progress_key = None
        return self._out(texts)

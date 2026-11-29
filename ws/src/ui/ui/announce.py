"""작업 상황 → 안내 방송 문장 (ROS 없이 동작, pytest). 소리 내기는 speech.py, ROS 연결은 announcer_node.py.

듣는 것 (계획 · 제어 · 수동 조작이 이미 내보내는 것만, 새 약속 없음)
  /alert                    {"kind","text","order_id","code"}  상자 선택 · 실패 · 취소 · 수동 조작
  /plan/preview             PackingPlan                         계획이 나옴 (+ 확인 요청)
  /pack/_action/feedback    Pack 진행                           n 번째 물건 담는 중
  /pack/_action/status      GoalStatusArray                     성공 · 실패 · 취소
/response (음성 주문 대답) 는 음성 노드가 직접 말하므로 듣지 않는다 (두 번 말하지 않게).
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
}
FAIL_SPEECH = "문제가 생겨 작업을 멈췄습니다. 화면을 확인해 주세요."
CONFIRM_SPEECH = "화면에서 계획을 확인하고 네 또는 아니오를 눌러 주세요."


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
                 clock=time.monotonic, confirm_delay_s: float = 1.0):
        self.confirm_required = confirm_required
        self.progress = progress
        self.repeat_s = repeat_s
        self.clock = clock
        self._said: dict[str, float] = {}
        self._items: dict[str, str] = {}          # instance_id → product_id (최근 계획)
        self._plans_seen: set[tuple] = set()
        self._progress_key = None
        self._goal_status: dict[bytes, int] = {}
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
        if kind == "manual":                    # 수동 조작: 멈춤 · 재개 등 짧은 결과 그대로
            return self._out([text], guard=True)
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
        self._items = {it.instance_id: it.product_id for it in items}
        key = (plan.order_id, plan.box_id, bool(plan.is_replan), len(items))
        if not items or key in self._plans_seen:
            return []
        self._plans_seen.add(key)
        self._progress_key = None
        box = BOX_LABELS.get(plan.box_id, plan.box_id)
        if plan.is_replan:
            return self._out([f"남은 물건 {len(items)}개를 다시 계획했습니다."])
        if self.confirm_required:
            self._ask_at = self.clock() + self.confirm_delay_s
        return self._out([f"적재 계획이 나왔습니다. {box} 상자에 물건 {len(items)}개를 담습니다."])

    # ---------------------------------------------------------------- /pack 진행 · 결과
    def on_feedback(self, fb) -> list[str]:
        if not self.progress or not fb.current_instance_id:
            return []
        key = (fb.current_instance_id, int(fb.completed_items))
        if key == self._progress_key:
            return []
        first = self._progress_key is None
        self._progress_key = key
        self._ask_at = None
        name = item_name(self._items.get(fb.current_instance_id, ""))
        n, total = int(fb.completed_items) + 1, int(fb.total_items)
        texts = ["로봇 작업을 시작합니다. 로봇 주변에서 떨어져 주세요."] if first else []
        texts.append(f"{total}개 중 {n}번째, {eul_reul(name)} 담습니다." if total else f"{eul_reul(name)} 담습니다.")
        return self._out(texts)

    def on_status(self, statuses) -> list[str]:
        """statuses: [(goal_id 바이트, status 숫자)]. 끝 상태로 바뀐 goal 만 한 번 말한다."""
        texts = []
        for gid, st in statuses:
            if self._goal_status.get(gid) == st:
                continue
            self._goal_status[gid] = st
            if st == SUCCEEDED:
                texts.append("상자 포장을 마쳤습니다. 수고하셨습니다.")
            elif st == ABORTED:
                texts.append("로봇 작업이 실패했습니다. 다시 계획합니다.")
            elif st == CANCELED:
                texts.append("로봇 작업을 멈췄습니다.")
            if st in (SUCCEEDED, ABORTED, CANCELED):
                self._progress_key = None
        return self._out(texts)

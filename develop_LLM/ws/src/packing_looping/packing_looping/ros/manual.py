"""화면 개발자 탭 수동 조작 (`/looping/manual` {"cmd": "home" | "teach_on" | "teach_off"}) 허용 규칙. ROS 없음.

  home      관절 홈 (robot.yaml home_j, 기본 [0, 0, 90, 0, 90, 0]) 로 movej. 손끝이 낮으면 먼저 수직 상승.
  teach_on  직접교시: 멈춤 → 수동 모드 (set_robot_mode 0). 교시 중 speedl · movejx · 새 주문 거부.
  teach_off 자동 모드 (set_robot_mode 1) → 새 자세를 읽은 뒤 해제.
  open      그리퍼 열기 + 든 물건 기록 지움 (12-04 실물: 든 채 취소 → 다음 주문이 '물체를 든 중' 으로 상자를 못 봄).
            사람이 물건을 받친 뒤 누름. 들고 있어도 됨 (그게 쓰임새).
주문이 끝난 단계에서만, (open 말고는) 들고 있지 않을 때만 (설계: docs/2026-12-02-화면3탭-설계.md, 일시 정지 중 교시는 안 함).
"""
from __future__ import annotations

IDLE_STAGES = ("READY", "DONE", "CANCELLED", "FAILED")
COMMANDS = ("home", "teach_on", "teach_off", "open")


def manual_gate(cmd: str, stage: str, holding: bool, teaching: bool, busy: str = "") -> tuple[bool, str]:
    if cmd not in COMMANDS:
        return False, f"모르는 명령 {cmd!r}"
    if cmd == "teach_off":
        return (True, "") if teaching else (False, "직접교시 중이 아님")
    if teaching:
        return False, "직접교시 중 — 먼저 끄기"
    if busy:
        return False, f"다른 수동 조작 중 ({busy})"
    if stage not in IDLE_STAGES:
        return False, f"주문 진행 중 ({stage}) — 끝나거나 취소된 뒤에"
    if holding and cmd != "open":
        return False, "물체를 든 중 — 먼저 '그리퍼 열기'로 내려놓기"
    return True, ""

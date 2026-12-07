"""비교 기준: LLM 없이 같은 tool 을 고정 순서로 부르는 규칙 정책.

작은 상자부터 try_pack → 처음 다 들어가는 상자 → 그 상자에서 움직임 최소 계획 → 확정 → 마지막으로 가장 빠른 이동 경로(놓는 순서)
→ 놓기 · 확인 · 다시 놓기 · 인정+재계획 → final_check.
어느 상자에도 다 안 들어가면: 가장 큰 상자에 최대한 넣고(pack_most) → 끝나면 남은 물건으로 상태를 새로 정의(start_next_box) → 처음부터 다시.
"""
from __future__ import annotations

from .session import PackingSession


def _run_one_box(s: PackingSession, optimize_motion: bool) -> dict:
    plan = None
    for b in s.store.boxes:
        r = s.try_pack(b.box_id)
        if r.get("complete"):
            plan = r
            break
    if plan is None:
        m = s.pack_most()
        if not m.get("ok"):
            s.abort("어느 상자에도 물건을 넣을 수 없습니다")
            return {"success": False, "box_id": None}
        pid, why = m["plan_id"], "baseline: 모든 상자에 다 안 들어감 → 가장 큰 상자에 최대한"
    else:
        pid, why = plan["plan_id"], "baseline: 작은 상자부터 첫 성공"
        if optimize_motion:
            m = s.optimize_motion(plan["box_id"], top_k=1)
            if m.get("ok"):
                pid, why = m["ranked"][0]["plan_id"], "baseline: 첫 성공 상자 + 움직임 최소 계획"
    c = s.commit_plan(pid, why)
    if not c["ok"]:
        return {"success": False, "error": c}
    rt = s.optimize_route()
    if not rt.get("ok"):
        s.abort(f"이동 경로 계산 실패: {rt.get('error')}")
        return {"success": False, "box_id": s.box_id}
    while s.cur < len(s.steps):
        e = s.execute_next_step()
        if not e.get("ok"):
            s.abort(f"실행 실패: {e.get('error')}")
            return {"success": False, "box_id": s.box_id}
        while True:
            v = s.verify_step()
            if v.get("status") == "ok":
                break
            if v.get("retries_left", 0) > 0:
                s.retry_step()
                continue
            a = s.accept_step("baseline: 재시도 소진")
            if not a["ok"]:
                s.abort(f"{v['step']}단계 해결 불가: {v.get('status')}")
                return {"success": False, "box_id": s.box_id}
            if a["remaining_steps_blocked"]:
                rp = s.replan_remaining()
                if not rp["ok"]:
                    s.abort("재계획 실패")
                    return {"success": False, "box_id": s.box_id}
            break
    f = s.final_check()
    return {"success": f["ok"], "box_id": s.box_id, "more": bool(f.get("left_on_table"))}


def run_baseline(s: PackingSession, optimize_motion: bool = True, max_boxes: int = 6) -> dict:
    s.observe_table()
    boxes = []
    for _ in range(max_boxes):
        r = _run_one_box(s, optimize_motion)
        boxes.append(r.get("box_id"))
        if not r["success"] or not r.get("more"):
            return {"success": r["success"] and s.finished, "box_id": boxes[0] if len(boxes) == 1 else boxes[-1],
                    "boxes": boxes}
        s.start_next_box()
    s.abort(f"상자 {max_boxes}개를 넘었습니다")
    return {"success": False, "box_id": None, "boxes": boxes}

"""지금 동작(단계) → 구조도 · 세부 흐름도에서 빛낼 칸 (설계 docs/설계/2026-12-01_UI_구조화면_설계.md 3-3 · 3-4 표).

struct_for(stage, ctx) → {"impl": [...], "sub": {key: [...]}, "text": 한 줄, "stage": stage, item · kind · seg · by}
  stage: scan · match · plan · confirm · skill · measure · event · decision · plan_version · done
  ctx["field"]: "sim" (가상 현장 칸) | "robot" (로봇 · 카메라 칸)
칸 id 는 web/structure_data.js (설계 문서 복사본) 의 id 다. 시험이 모든 단계의 id 가 있는지 본다.
"""
from __future__ import annotations

SKILL_NAME = {"pick": "집기", "place": "놓기", "push": "밀기", "look": "보기", "stash": "임시 자리"}
SEG_NAME = {"TRANSIT": "이동", "DESCEND": "내려가기 · 접근", "COMMIT": "커밋 (목표 고정)", "CLOSE": "쥐기",
            "LIFT": "들어 올리기", "OPEN": "놓기 (벌리기)", "RETREAT": "위로 빼기", "PUSH": "밀기", "RISE": "위로 올라가기",
            "WAIT": "대기 자세", "DWELL": "멈춰서 보기"}
EVENT_NAME = {"TARGET_GONE": "물건이 사라짐", "GRASP_FAILED": "집기 실패", "SUSPECT_HIDDEN": "밑에 숨은 물건 의심",
              "NEW_OBJECT": "새 물건", "TARGET_MOVED": "물건이 밀림", "TRACK_LOST": "트랙 잃음", "PLACE_FIX": "놓기 고치기",
              "PLAN_VERSION": "새 계획", "ITEM_MISSING": "주문 물건 모자람"}

LOOK_NAME = {"scan": "작업대", "reobserve": "그 자리", "": "작업대"}

_EVENT_SUB = {
    "TARGET_GONE": {"wm": ["lost"], "perc": ["exist"]},
    "TRACK_LOST": {"wm": ["lost"], "perc": ["exist"]},
    "GRASP_FAILED": {"mot": ["contact", "rep"]},
    "SUSPECT_HIDDEN": {"perc": ["height"], "wm": ["conf"]},
    "NEW_OBJECT": {"perc": ["blob", "det", "newt"], "wm": ["new"]},
    "TARGET_MOVED": {"perc": ["kf"], "wm": ["conf"]},
    "PLACE_FIX": {"perc": ["resid"], "wm": ["placed"]},
    "PLAN_VERSION": {"plan": ["hyst", "out"], "mot": ["newv", "recv"]},
    "ITEM_MISSING": {"plan": ["match"]},
}

# 실물 · 에뮬레이터: 지금 있는 토픽 → 구조도 칸 (설계 3-4)
ROS_TOPIC_STRUCT: dict[str, list[str]] = {
    "/stt/text": ["voice"],
    "/order": ["voice", "orchn"],
    "/plan/preview": ["cplan", "webui"],
    "/plan/confirm": ["webui"],
    "/pack/_action/feedback": ["motn", "cmot", "robot"],
    "/pack/_action/status": ["motn", "manual"],
    "/perception/scene": ["obsn", "cams", "cworld"],
    "/alert": ["orchn"],
}


def _field(ctx: dict) -> list[str]:
    return ["robot", "cams"] if ctx.get("field") == "robot" else ["sim"]


def _skill(ctx: dict) -> tuple[list[str], dict, str]:
    kind, seg = ctx.get("kind", ""), ctx.get("seg", "")
    fld = _field(ctx)
    base = ["motn", "cmot", *fld]
    mot = ["skill", "seg", "kind", "cmd", "end"]
    sub: dict = {}
    if kind == "look":
        impl = ["obsn", "cworld", *base]
        mot += ["move"]
        sub = {"sense": ["wrist", "js", "lag", "qint", "pose", "obs"],
               "perc": ["scan", "obs", "render", "resid", "meas", "assoc", "kf", "exist"], "wm": ["conf", "grid"]}
    elif seg in ("COMMIT",):
        impl = base
        mot = ["seg", "kind", "commit", "cmd"]
        sub = {"wm": ["conf"]}
    elif seg in ("CLOSE", "OPEN"):
        impl = base
        mot = ["kind", "contact", "cmd"]
        sub = {"wm": ["held"] if seg == "CLOSE" else ["placed"]}
    elif seg == "WAIT":
        impl = base
        mot = ["abort", "seg", "move", "cmd"]
    elif kind == "pick" and seg in ("TRANSIT", "DESCEND"):
        impl = ["obsn", "cworld", *base]
        mot += ["appr"] if seg == "DESCEND" else ["move"]
        sub = {"perc": ["meas", "kf"], "wm": ["conf"]}
    elif kind == "push" and seg == "PUSH":
        impl = base
        mot = ["seg", "kind", "contact", "cmd"]
    else:
        impl = base
        mot += ["move"]
        if kind in ("place", "stash") or ctx.get("held"):
            sub = {"wm": ["held"]}
    sub["mot"] = mot
    item = ctx.get("item", "")
    if kind == "look":                                 # 보기 스킬의 item 은 내부 이름 (scan · reobserve) 일 수 있음
        item = LOOK_NAME.get(item, item)
    text = f"{item} {SKILL_NAME.get(kind, kind)} · {SEG_NAME.get(seg, seg)}".strip()
    return impl, sub, text


def struct_for(stage: str, ctx: dict | None = None) -> dict:
    ctx = dict(ctx or {})
    fld = _field(ctx)
    if stage == "scan":
        impl = ["obsn", "cworld", "motn", "cmot", *fld]          # 가상이면 카메라도 pack_sim 이 흉내
        sub = {"sense": ["wrist", "js", "lag", "qint", "pose", "obs"],
               "perc": ["scan", "obs", "render", "resid", "meas", "assoc", "kf", "exist"], "wm": ["new", "conf", "grid"]}
        text = "작업대 훑기 (물건 수령 촬영)"
    elif stage == "match":
        impl, sub, text = ["orchn", "corch", "cplan"], {"plan": ["trig", "lock", "match"], "orch": ["in", "state"]}, \
            "주문 ↔ 트랙 짝짓기"
    elif stage == "plan":
        impl = ["orchn", "corch", "cplan"]
        sub = {"plan": ["box", "rules", "pack", "order", "grasp", "skills", "check", "out"],
               "packing": ["in", "lb", "cand", "feas", "done"]}
        if ctx.get("method") == "gravity":
            sub["packing"] += ["axes", "order", "energy", "bb"]
        text = f"배치 계획 ({'속성 중력' if ctx.get('method') == 'gravity' else '기존 EMS'})"
    elif stage == "confirm":
        impl, sub, text = ["webui", "orchn"], {"orch": ["in", "state"]}, "사용자 확인"
    elif stage == "skill":
        impl, sub, text = _skill(ctx)
    elif stage == "measure":
        impl = ["obsn", "cworld", "orchn", "corch", *fld]
        sub = {"perc": ["render", "resid", "meas"], "wm": ["placed"], "orch": ["in", "code", "run"]}
        text = f"{ctx.get('item', '')} 놓은 자리 재기 (잔차)".strip()
    elif stage == "event":
        kind = ctx.get("kind", "")
        impl = ["obsn", "cworld", "orchn", "corch"]
        sub = {k: list(v) for k, v in _EVENT_SUB.get(kind, {}).items()}
        sub.setdefault("orch", []).extend(["in", "state", "code"])
        if kind == "PLAN_VERSION":
            impl = ["cplan", "motn", "cmot"]
        text = f"사건: {EVENT_NAME.get(kind, kind)} {ctx.get('item', '')}".strip()
    elif stage == "decision":
        by = ctx.get("by", "code")
        impl = ["orchn", "corch"]
        orch = ["code", "run", "log"] if by == "code" else ["code", "budget", "safe", "log"]
        if by == "llm":
            impl.append("llm")
            orch = ["code", "budget", "llm", "valid", "tool", "log"]
        sub = {"orch": orch}
        text = f"판단: {ctx.get('action', '')} ({ {'code': '코드 규칙', 'llm': 'LLM', 'fallback': '안전 기본값'}.get(by, by)})"
    elif stage == "plan_version":
        impl, sub, text = ["cplan", "motn", "cmot"], {"plan": ["hyst", "out"], "mot": ["newv", "recv"]}, \
            f"새 계획 v{ctx.get('version', '')} 로 갈아탐"
    elif stage == "done":
        impl, sub = ["orchn", "dbn", "mongo"], {"orch": ["log"]}
        text = "주문 완료" if ctx.get("success", True) else f"주문 멈춤 ({ctx.get('reason', '')})"
    else:
        raise ValueError(f"모르는 단계: {stage}")
    out = {"impl": list(dict.fromkeys(impl)), "sub": {k: list(dict.fromkeys(v)) for k, v in sub.items() if v},
           "text": text, "stage": stage}
    if stage == "skill" and ctx.get("kind") == "look" and ctx.get("item") in LOOK_NAME:
        ctx.pop("item")                                  # 'scan' 은 내부 이름
    for k in ("item", "kind", "seg", "by"):
        if k in ctx:
            out[k] = ctx[k]
    return out

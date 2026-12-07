"""흐름도 한 벌 정의: 노드 자리 · 모양 · 글 · 입력 / 함수 / 출력, 선(segment), 노드 사이 이동(edge).

설계 문서 docs/설계/새구조_설계.html 2-1 흐름도와 같은 좌표 (viewBox 0 0 1200 1010, 안쪽 translate(0, 26)).
  - 새 UI (pack_ui 웹) 가 이걸 JSON 으로 받아 흐름도를 그리고, 지금 노드를 빛나게 한다.
  - 설계 문서에는 inject_doc() 으로 '눌러서 입력 · 함수 · 출력 보기' 를 넣는다 (같은 내용 두 번 안 씀).
  python3 -m pack_ui.flow_spec --doc ../../docs/설계/새구조_설계.html     (문서 갱신)
  python3 -m pack_ui.flow_spec --json out.json
"""
from __future__ import annotations

import argparse
import html
import json
import re
from pathlib import Path

# part = 색 묶음 (설계 문서 범례와 같음): keep 사람·음성·화면 · plan 적재 계획 · mot 동작 · world 보기·확인 · orch 대처
PARTS = {
    "keep": {"name": "사람 · 음성 · 화면", "light": "#4b5560", "dark": "#c3ccd6"},
    "plan": {"name": "적재 계획", "light": "#1f6f5c", "dark": "#6cc9ae"},
    "mot": {"name": "동작", "light": "#9a4a17", "dark": "#f0a370"},
    "world": {"name": "보기 · 확인", "light": "#2d5aa8", "dark": "#8fb2f0"},
    "orch": {"name": "생긴 일 · 대처", "light": "#a2361f", "dark": "#f19a82"},
}


def N(id, part, shape, x, y, w, h, title, body, i, fn, o, code=""):
    return {"id": id, "part": part, "shape": shape, "x": x, "y": y, "w": w, "h": h, "title": title,
            "body": body, "io": {"in": i, "fn": fn, "out": o, "code": code}}


NODES = [
    # ── 주문 흐름
    N("order", "keep", "pill", 40, 0, 250, 44, "① 주문 받기 (말 · 화면)", [],
      ["음성 STT 문장 또는 화면 주문"], "기존 voice_processing → /order (바꾸지 않음)",
      ["주문 JSON: 물건 · 수량 · order_id"], "voice_processing/voice_order_node.py"),
    N("plan", "plan", "rect", 40, 70, 250, 60, "② 담는 법 계획", ["상자 · 놓을 자리 · 순서 정하기"],
      ["주문", "/ontology/dict 크기 · 형태 값(geom)", "상자 B001~B003", "작업대 위 물건 자리"],
      "fastpack 적재 풀이 (pack_core/planning 로 옮길 예정)", ["고른 상자", "물건마다 놓을 자리 T_k", "놓는 순서(선후 DAG)"],
      "plan-agents/test/fastpack/solve.py"),
    N("confirm", "keep", "rect", 40, 156, 250, 60, "③ 사람이 확인", ["화면에서 계획 보고 확인"],
      ["계획 3D 미리 보기"], "기존 UI /plan/confirm 카드 (바꾸지 않음)", ["확인 · 취소"], "ui/web_ui.py"),
    N("next", "orch", "rect", 40, 242, 250, 56, "④ 다음 물건", ["계획한 순서대로"],
      ["놓는 순서(DAG)", "이미 놓은 물건"], "지휘 상태 기계가 다음 물건을 고름", ["물건 id", "파지점"],
      "pack_core/orchestrator (상태 기계 예정)"),
    N("pick", "mot", "rect", 40, 324, 250, 64, "⑤ 물건 하나 집기", ["오른쪽 흐름 → 결과를 받음"],
      ["물건 id", "믿음 장면 S (물건 자리들)"], "run_pick: 오른쪽 '물건 하나 집기' 흐름 전체",
      ["결과: 성공 · 이유 · 본 횟수 · 시간"], "pack_sim/episode.py run_pick (실물: motion_node 예정)"),
    N("q_grasped", "mot", "diamond", 70, 414, 190, 72, "집었나?", [],
      ["결과.성공", "그리퍼 폭 (실물)"], "성공이면 놓기로, 아니면 대처", ["예 · 아니오"]),
    N("fail_grasp", "orch", "rect", 345, 420, 200, 74, "못 집음 · 미끄러짐",
      ["1번: 다른 곳 잡고 다시", "2번: AI가 두기 · 건너뛰기"],
      ["사건 GRASP_FAILED (몇 번째)"], "하네스: 1번째는 코드 규칙(alt_grasp), 2번째부터 AI가 허용 목록에서 고름",
      ["alt_grasp · put_back · skip_item · replan_remaining · ask_human"], "pack_core/orchestrator/harness.py"),
    N("place", "world", "rect", 40, 524, 250, 64, "⑥ 놓고 사진으로 확인", ["놓였어야 할 모습과 비교"],
      ["계획한 자리 T_k", "놓은 뒤 손목 깊이 영상", "고정 카메라 윤곽"],
      "compare_after: 예측 깊이와 비교 → 어긋남 δ 추정 → 윤곽 IoU · 배치 검사",
      ["받아들임 여부", "어긋남 δ (x · y · 각)", "실제 자리"], "pack_core/world/completion.py"),
    N("q_placed", "world", "diamond", 70, 610, 190, 72, "제자리에 놓였나?", ["어긋남 8 mm · 6° 안"],
      ["δ_xy · δ_ψ · IoU"], "‖δ_xy‖ ≤ 8 mm 이고 |δ_ψ| ≤ 6° 이고 IoU ≥ 0.8 이고 배치 검사 통과", ["예 · 아니오"]),
    N("fail_place", "orch", "rect", 345, 614, 200, 64, "놓은 자리가 어긋남",
      ["다시 놓기 · 그대로 두기", "그대로 두면 남은 자리 다시 계획"],
      ["사건 PLACE_OFFSET (허용치 · 남은 계획 되는지)"], "하네스: 허용치 안이면 코드가 받아들임, 아니면 AI",
      ["retry_place · accept_and_replan · abort · ask_human"], "pack_core/orchestrator/harness.py"),
    N("q_remain", "orch", "diamond", 70, 720, 190, 72, "남은 물건?", [],
      ["남은 물건 목록"], "남았으면 ④ 로", ["예 · 아니오"]),
    N("done", "keep", "pill", 40, 824, 250, 44, "끝 · 말과 화면으로 완료 알림", [],
      ["주문 결과"], "/alert ORDER_DONE (기존 형식 그대로)", ["음성 · 화면 알림", "DB PackingResult"]),
    # ── 물건 하나 집기
    N("start", "mot", "pill", 590, 0, 280, 44, "시작: 물건 위 20 cm 에서", [],
      ["물건 자리 (믿음)", "윗면 높이"], "TCP 를 물건 위 200 mm 에 둠", ["시작 TCP"], "pack_sim/episode.py"),
    N("rate", "world", "rect", 590, 70, 280, 66, "얼마나 자주 볼지 정하기",
      ["사람이 보이거나 옆 물건 닿을 위험", "→ 자주 봄 (초당 15번), 없으면 가끔"],
      ["고정 카메라 영상 (사람)", "손가락 자리 ↔ 이웃 물건 (접촉 위험)", "최근 사건"],
      "human_presence · sweep_hits → Gate.update", ["모드 OPEN · CLOSED · FIXED", "주기 rate_hz"],
      "pack_core/world/gate.py"),
    N("q_lastcm", "world", "diamond", 630, 160, 200, 72, "마지막 몇 cm?", [],
      ["남은 거리 d", "커밋 거리 d_c (자가 측정)"], "d ≤ d_c + 미리 확인 거리 · d_c = z_min − ℓ_cam + 여유",
      ["예 → 고정 카메라 감시", "아니오 → 볼 차례?"], "pack_core/motion/approach.py commit_distance"),
    N("fixed_watch", "world", "rect", 345, 168, 200, 56, "위 고정 카메라로 감시", ["물건 자리가 그대로인지"],
      ["고정 카메라 영상", "커밋 시작 때 영상"], "목표 자리 영역에서 바뀐 픽셀 비율", ["바뀐 비율"],
      "pack_sim/episode.py (커밋 감시)"),
    N("q_changed", "world", "diamond", 350, 254, 190, 72, "물건 자리 바뀜?", [],
      ["바뀐 비율"], "바뀐 비율 > 0.2", ["예 → 멈춤", "아니오 → 다가가기"]),
    N("stop_commit", "orch", "rect", 345, 350, 200, 60, "바로 멈춤", ["빈손으로 집지 않게", "위로 올라가 다시 보기"],
      ["—"], "move_stop → 위로", ["결과 changed_during_commit"]),
    N("q_turn", "world", "diamond", 630, 268, 200, 72, "지금 볼 차례?", [],
      ["모드 · 주기", "마지막으로 본 시각"], "처음 · 마지막 구간 직전은 꼭, 그 밖엔 1/주기 마다",
      ["예 → 손목 카메라", "아니오 → 다가가기"]),
    N("wrist", "world", "rect", 590, 366, 280, 64, "손목 카메라로 보기",
      ["지금 보여야 할 모습을 그려서", "실제 영상과 다른 곳 찾기"],
      ["손목 깊이 영상 D", "찍은 순간 관절값 → 카메라 자세", "믿음 장면 S"],
      "pose_at_stamp → render_depth (예측 깊이) → analyze (잔차 r = (D − D̂)/σ)",
      ["물건별 그대로 · 밀림 · 없어짐", "침입 덩어리 (위치 · 높이 · 넓이)"], "pack_core/world/residual.py"),
    N("q_intrusion", "world", "diamond", 630, 454, 200, 72, "모르는 게 들어옴?", [],
      ["침입 덩어리"], "BASE 넓이 > A_min (4 cm²)", ["예 → 사람 손 대처", "아니오 → 물건 그대로?"]),
    N("q_same", "world", "diamond", 630, 562, 200, 72, "물건 그대로?", [],
      ["물건 상태"], "비어 보이는 비율 > ε_g → 없어짐, 바뀐 비율 > moved → 밀림",
      ["그대로 → 다가가기", "아니면 → 얼마나 밀렸나 재기"]),
    N("approach", "mot", "rect", 590, 678, 280, 68, "다가가기",
      ["아래로 내려가며 옆으로 맞춤", "마지막 구간에선 옆으로 안 움직임"],
      ["TCP p", "목표 p_g", "접근 축"], "ApproachController.step: 감속 곡선 + 옆 보정 (커밋 뒤 옆 고정)",
      ["속도 명령 v", "단계 APPROACH · HOLD · COMMIT · ARRIVED"], "pack_core/motion/approach.py"),
    N("q_arrived", "mot", "diamond", 640, 778, 180, 72, "도착?", [],
      ["남은 거리 d"], "d ≤ 0.5 mm", ["예 → 집기", "아니오 → A (다시 반복)"]),
    N("grasp", "mot", "rect", 590, 880, 280, 50, "집기", ["결과를 ⑤ 로 돌려줌"],
      ["TCP · 각도"], "실물: 그리퍼 닫고 폭 확인 · 가상: grasp_ok", ["ok · missed"], "pack_sim/world.py grasp_ok"),
    # ── 사건 → 대처
    N("ev_hand", "orch", "rect", 915, 458, 235, 68, "사람 손이 들어옴",
      ["멈추고 손이 나갈 때까지 기다림", "5초 넘으면 AI 판단 · 사람에게"],
      ["침입 위치 · 높이", "기다린 시간"], "하네스: 5초 안 = wait (코드), 넘으면 AI",
      ["wait · wait_more · reobserve_all · register_new_item · ask_human"], "pack_core/orchestrator/harness.py"),
    N("measure", "world", "rect", 915, 570, 235, 56, "얼마나 밀렸나 재기", ["물건 윗면 모양을 주변에서 찾음"],
      ["손목 깊이", "믿음 물건 자리"], "estimate_blob (윗면 점 → minAreaRect), 선택 refine_gn",
      ["어긋남 dx · dy · dψ"], "pack_core/world/displacement.py"),
    N("q_found", "world", "diamond", 937, 656, 190, 72, "찾았나?", [],
      ["윗면 점 수"], "점 ≥ 30", ["예 → 밀림", "아니오 → 없어짐"]),
    N("ev_moved", "orch", "rect", 915, 756, 235, 68, "물건이 밀림",
      ["조금: 목표 고쳐서 계속", "많이: 주변 물건 다시 인식"],
      ["밀린 거리 · 각", "잔차 감소율"], "하네스: ≤ 25 mm 이고 ≤ 15° 이고 감소율 ≥ η → 목표 고침, 아니면 다시 인식",
      ["update_target · reobserve_region"], "pack_core/orchestrator/harness.py"),
    N("ev_gone", "orch", "rect", 915, 854, 235, 68, "물건이 없어짐",
      ["1번: 작업대 다시 살핌", "2번: AI가 건너뛰기 · 사람에게"],
      ["몇 번째"], "하네스: 1번째 reobserve_region (코드), 2번째부터 AI",
      ["reobserve_region · skip_item · reobserve_all · ask_human"], "pack_core/orchestrator/harness.py"),
]

# 동그라미 (A = 얼마나 자주 볼지 정하기로, C = ④ 다음 물건으로)
CONNECTORS = [
    {"label": "C", "x": 20, "y": 270}, {"label": "C", "x": 445, "y": 517}, {"label": "C", "x": 445, "y": 701},
    {"label": "C", "x": 300, "y": 756}, {"label": "A", "x": 562, "y": 103}, {"label": "A", "x": 600, "y": 814},
    {"label": "A", "x": 1174, "y": 492}, {"label": "A", "x": 893, "y": 790}, {"label": "A", "x": 1032, "y": 949},
    {"label": "A", "x": 445, "y": 433},
]

# 선: id → (path d, 화살표, 글)
SEGMENTS = {
    "s_ord_plan": ("M165,44 V70", True, ""), "s_plan_conf": ("M165,130 V156", True, ""),
    "s_conf_next": ("M165,216 V242", True, ""), "s_next_pick": ("M165,298 V324", True, ""),
    "s_C_next": ("M31,270 H40", True, ""), "s_pick_start": ("M290,356 H318 V22 H590", True, "상세"),
    "s_pick_qg": ("M165,388 V414", True, "결과"), "s_qg_fail": ("M260,450 H345", True, "아니오"),
    "s_fail_C1": ("M445,494 V506", False, ""), "s_qg_place": ("M165,486 V524", True, "예"),
    "s_place_qp": ("M165,588 V610", True, ""), "s_qp_fail": ("M260,646 H345", True, "아니오"),
    "s_failp_C2": ("M445,678 V690", False, ""), "s_qp_qr": ("M165,682 V720", True, "예"),
    "s_qr_C3": ("M260,756 H289", False, "예"), "s_qr_done": ("M165,792 V824", True, "아니오"),
    "s_start_rate": ("M730,44 V70", True, ""), "s_A_rate": ("M573,103 H590", True, ""),
    "s_rate_ql": ("M730,136 V160", True, ""), "s_ql_fw": ("M630,196 H545", True, "예"),
    "s_fw_qc": ("M445,224 V254", True, ""), "s_qc_stop": ("M445,326 V350", True, "예"),
    "s_qc_app": ("M540,290 H575 V712 H590", True, "아니오"), "s_ql_qt": ("M730,232 V268", True, "아니오"),
    "s_qt_app": ("M630,304 H575 V712 H590", True, "아니오"), "s_qt_wrist": ("M730,340 V366", True, "예"),
    "s_wrist_qi": ("M730,430 V454", True, ""), "s_qi_hand": ("M830,490 H915", True, "예"),
    "s_qi_qs": ("M730,526 V562", True, "아니오"), "s_qs_meas": ("M830,598 H915", True, "아니오"),
    "s_qs_app": ("M730,634 V678", True, "예"), "s_app_qa": ("M730,746 V778", True, ""),
    "s_qa_A": ("M640,814 H611", False, "아니오"), "s_qa_grasp": ("M730,850 V880", True, "예"),
    "s_hand_A": ("M1150,492 H1163", False, ""), "s_meas_qf": ("M1032,626 V656", True, ""),
    "s_qf_moved": ("M1032,728 V756", True, "예"), "s_moved_A": ("M915,790 H904", False, ""),
    "s_qf_gone": ("M1127,692 H1170 V888 H1150", True, "아니오"), "s_gone_A": ("M1032,922 V938", False, ""),
    "s_stop_A": ("M445,410 V422", False, ""), "s_grasp_pick": ("M590,905 H330 V372 H290", True, "결과"),
    "s_next_done": ("M40,286 H12 V846 H40", True, ""),
}

# 노드 → 노드 이동이 지나가는 선들 (빛 알갱이가 이 순서로 흐름)
EDGES = [
    ("order", "plan", ["s_ord_plan"]), ("plan", "confirm", ["s_plan_conf"]), ("confirm", "next", ["s_conf_next"]),
    ("next", "pick", ["s_next_pick"]), ("pick", "start", ["s_pick_start"]), ("grasp", "pick", ["s_grasp_pick"]),
    ("pick", "q_grasped", ["s_pick_qg"]), ("q_grasped", "fail_grasp", ["s_qg_fail"]),
    ("fail_grasp", "next", ["s_fail_C1", "s_C_next"]), ("q_grasped", "place", ["s_qg_place"]),
    ("place", "q_placed", ["s_place_qp"]), ("q_placed", "fail_place", ["s_qp_fail"]),
    ("fail_place", "next", ["s_failp_C2", "s_C_next"]), ("q_placed", "q_remain", ["s_qp_qr"]),
    ("q_remain", "next", ["s_qr_C3", "s_C_next"]), ("q_remain", "done", ["s_qr_done"]),
    ("start", "rate", ["s_start_rate"]), ("rate", "q_lastcm", ["s_rate_ql"]), ("q_lastcm", "fixed_watch", ["s_ql_fw"]),
    ("fixed_watch", "q_changed", ["s_fw_qc"]), ("q_changed", "stop_commit", ["s_qc_stop"]),
    ("q_changed", "approach", ["s_qc_app"]), ("q_lastcm", "q_turn", ["s_ql_qt"]),
    ("q_turn", "approach", ["s_qt_app"]), ("q_turn", "wrist", ["s_qt_wrist"]), ("wrist", "q_intrusion", ["s_wrist_qi"]),
    ("q_intrusion", "ev_hand", ["s_qi_hand"]), ("q_intrusion", "q_same", ["s_qi_qs"]),
    ("q_same", "measure", ["s_qs_meas"]), ("q_same", "approach", ["s_qs_app"]),
    ("approach", "q_arrived", ["s_app_qa"]), ("q_arrived", "grasp", ["s_qa_grasp"]),
    ("q_arrived", "rate", ["s_qa_A", "s_A_rate"]), ("approach", "rate", ["s_app_qa", "s_qa_A", "s_A_rate"]),
    ("ev_hand", "rate", ["s_hand_A", "s_A_rate"]), ("measure", "q_found", ["s_meas_qf"]),
    ("q_found", "ev_moved", ["s_qf_moved"]), ("q_found", "ev_gone", ["s_qf_gone"]),
    ("ev_moved", "rate", ["s_moved_A", "s_A_rate"]), ("ev_gone", "rate", ["s_gone_A", "s_A_rate"]),
    ("stop_commit", "rate", ["s_stop_A", "s_A_rate"]), ("ev_moved", "approach", ["s_moved_A", "s_A_rate"]),
    ("ev_gone", "approach", ["s_gone_A", "s_A_rate"]), ("start", "approach", ["s_start_rate"]),
    ("next", "done", ["s_next_done"]),
]
DASHED = {"s_grasp_pick", "s_next_done"}
# 선 없이 노드만 바뀌는 이동: 집기 흐름이 '결과' 로 끝나 ⑤ 로 돌아감 (화면은 빛 알갱이 없이 바꿈)
RESULT_JUMPS = {("ev_gone", "pick"), ("ev_moved", "pick"), ("ev_hand", "pick"), ("stop_commit", "pick")}


def spec() -> dict:
    return {"viewBox": [0, 0, 1200, 1010], "offsetY": 26, "parts": PARTS, "nodes": NODES, "connectors": CONNECTORS,
            "segments": {k: {"d": d, "arrow": a, "label": lbl, "dashed": k in DASHED} for k, (d, a, lbl) in SEGMENTS.items()},
            "edges": [{"from": a, "to": b, "segs": s} for a, b, s in EDGES]}


def check() -> list[str]:
    """정의 검사: 선 · 노드 이름 오타."""
    ids = {n["id"] for n in NODES}
    errs = [f"edge {a}->{b}: 모르는 노드" for a, b, _ in EDGES if a not in ids or b not in ids]
    errs += [f"edge {a}->{b}: 모르는 선 {s}" for a, b, ss in EDGES for s in ss if s not in SEGMENTS]
    return errs


# ---------------------------------------------------------------- 설계 문서에 넣기
START, END = "<!-- flow-io:start -->", "<!-- flow-io:end -->"
HIT_S, HIT_E = "<!-- flow-hit:start -->", "<!-- flow-hit:end -->"


def _hits() -> str:
    rows = [HIT_S, '  <g id="flow-hits">']
    for n in NODES:
        if n["shape"] == "diamond":
            cx, cy = n["x"] + n["w"] / 2, n["y"] + n["h"] / 2
            pts = f'{cx},{n["y"]} {n["x"] + n["w"]},{cy} {cx},{n["y"] + n["h"]} {n["x"]},{cy}'
            shape = f'<polygon class="hit" points="{pts}"'
        else:
            rx = n["h"] / 2 if n["shape"] == "pill" else 10
            shape = f'<rect class="hit" x="{n["x"]}" y="{n["y"]}" width="{n["w"]}" height="{n["h"]}" rx="{rx}"'
        rows.append(f'    {shape} data-node="{n["id"]}" tabindex="0" role="button" '
                    f'aria-label="{html.escape(n["title"])}: 입력 · 함수 · 출력 보기"/>')
    rows += ["  </g>", HIT_E]
    return "\n".join(rows)


def _panel() -> str:
    data = {n["id"]: {"title": n["title"], "part": n["part"], **n["io"]} for n in NODES}
    js = json.dumps(data, ensure_ascii=False).replace("</", "<\\/")
    return f"""{START}
<style>
  #flow-hits .hit{{fill:transparent;stroke:transparent;stroke-width:3;cursor:pointer}}
  #flow-hits .hit:hover,#flow-hits .hit:focus{{stroke:var(--arrow);outline:none}}
  #flow-hits .hit.sel{{stroke:var(--orch);stroke-width:3.5}}
  .io-panel{{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px 16px;margin:10px 0}}
  .io-panel[hidden]{{display:none}}
  .io-panel h4{{margin:0 0 8px;font-size:16px}}
  .io-grid{{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px}}
  .io-grid h5{{margin:0 0 4px;font-size:13px;color:var(--muted);font-weight:600}}
  .io-grid ul{{margin:0;padding-left:18px}} .io-grid li{{margin:2px 0}}
  .io-code{{margin-top:8px;font-size:12.5px;color:var(--muted)}}
  @media (max-width:760px){{.io-grid{{grid-template-columns:1fr}}}}
</style>
<p class="meta">흐름도의 칸을 누르면 그 단계의 입력 · 하는 일(함수) · 출력이 아래에 나온다. 같은 내용이 새 화면(<code>pack_ui</code>)에서도 쓰인다.</p>
<div class="io-panel" id="io-panel" hidden aria-live="polite">
  <h4 id="io-title"></h4>
  <div class="io-grid">
    <div><h5>입력</h5><ul id="io-in"></ul></div>
    <div><h5>하는 일 (함수)</h5><p id="io-fn" style="margin:0"></p></div>
    <div><h5>출력</h5><ul id="io-out"></ul></div>
  </div>
  <div class="io-code" id="io-code"></div>
</div>
<script>
(() => {{
  const IO = {js};
  const panel = document.getElementById('io-panel');
  const fill = (el, xs) => {{ el.replaceChildren(...xs.map(x => {{ const li = document.createElement('li'); li.textContent = x; return li; }})); }};
  function show(id, hit) {{
    const d = IO[id]; if (!d) return;
    document.querySelectorAll('#flow-hits .hit.sel').forEach(h => h.classList.remove('sel'));
    hit.classList.add('sel');
    document.getElementById('io-title').textContent = d.title;
    fill(document.getElementById('io-in'), d.in);
    document.getElementById('io-fn').textContent = d.fn;
    fill(document.getElementById('io-out'), d.out);
    document.getElementById('io-code').textContent = d.code ? '코드: ' + d.code : '';
    panel.hidden = false;
  }}
  document.querySelectorAll('#flow-hits .hit').forEach(h => {{
    h.addEventListener('click', () => show(h.dataset.node, h));
    h.addEventListener('keydown', e => {{ if (e.key === 'Enter' || e.key === ' ') {{ e.preventDefault(); show(h.dataset.node, h); }} }});
  }});
}})();
</script>
{END}"""


def inject_doc(path: str | Path) -> None:
    """2-1 흐름도 svg 에 누를 자리를 넣고, 범례 뒤에 입력 · 함수 · 출력 칸을 넣는다 (여러 번 해도 같은 결과)."""
    p = Path(path)
    s = p.read_text(encoding="utf-8")
    s = re.sub(re.escape(HIT_S) + r".*?" + re.escape(HIT_E) + r"\n?", "", s, flags=re.S)
    s = re.sub(re.escape(START) + r".*?" + re.escape(END) + r"\n?", "", s, flags=re.S)
    flow = s.index('<h2 id="flow">')
    svg_end = s.index("</svg>", flow)
    g_end = s.rindex("</g>", flow, svg_end)
    s = s[:g_end] + _hits() + "\n" + s[g_end:]
    legend = s.index('<div class="legend">', flow)
    legend_end = s.index("</div>", legend) + len("</div>")
    s = s[:legend_end] + "\n" + _panel() + s[legend_end:]
    p.write_text(s, encoding="utf-8")


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--doc", help="설계 문서 경로 (넣기)")
    ap.add_argument("--json", help="흐름도 JSON 저장 경로")
    a = ap.parse_args(argv)
    errs = check()
    if errs:
        raise SystemExit("\n".join(errs))
    if a.doc:
        inject_doc(a.doc)
        print("문서 갱신:", a.doc)
    if a.json:
        Path(a.json).write_text(json.dumps(spec(), ensure_ascii=False, indent=1), encoding="utf-8")
        print("저장:", a.json)


if __name__ == "__main__":
    main()

"""적재 결과 3D 뷰어 HTML 만들기.

[제어 복사본 2026-11-30] plan-agents test/tools/view3d.py 를 복사해 고친 것 (원본은 계획 파트 파일, 손대지 않음).
  - 눕힌 원통 · 육각기둥, 원뿔대(바로 / 뒤집음)를 그림: step 의 pose = {axis, small_d, flip}
  - 상자 목록은 plan-agents data/boxes.json 을 읽기만 함, 결과 html 은 이 폴더에 저장
  - 사용: python3 view3d_shapes.py ../viewer_reports --open

  python3 tools/view3d.py                         # 가장 최근 eval_* 폴더의 모든 경우
  python3 tools/view3d.py runs/<실행>/report.json   # 리포트 하나 (여러 개 가능)
  python3 tools/view3d.py runs/eval_20261127_161637  # 폴더 안 report.json 전부
  python3 tools/view3d.py --compare --open        # baseline · LLM 비교 화면으로 열기 (eval.py --llm 결과)
  python3 tools/view3d.py --charts --open         # 그래프 화면 (경우별 걸린 시간 · 상자 시도 · 비용 …, 주소 끝 #charts)
  --open 을 붙이면 브라우저로 연다.

비교 화면 (오른쪽 '보기' → baseline · LLM 비교, 또는 주소 끝 #cmp/번호):
  같은 경우의 baseline 과 llm 결과를 좌우로 놓고 단계 슬라이더 · 시점을 함께 움직인다.
  옆 칸: 지표 비교(다른 값 강조) · 놓는 순서 · 이 단계 폐루프 기록 · 전체 경우 비교표(차이 있는 경우 표시).

화면: 상자(선) · 물건(종류별 색) · 단계 슬라이더(놓은 순서대로) · 목표 자리(점선)와 실제 자리 비교 · 단계별 확인 기록.
three.js 는 CDN(jsdelivr)에서 받으므로 처음 열 때 인터넷이 필요하다.
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path.home() / "ws_cobot2_pjt/cobot2/ws/src/plan-agents/test"   # 원본 위치 (읽기만)
HERE = Path(__file__).resolve().parent


def collect(paths: list[str]) -> list[Path]:
    if not paths:
        evals = sorted((ROOT / "runs").glob("eval_*"))
        if not evals:
            sys.exit("runs/eval_* 없음: 리포트 경로를 주세요")
        paths = [str(evals[-1])]
    out: list[Path] = []
    for p in map(Path, paths):
        out += sorted(p.rglob("report.json")) if p.is_dir() else [p]
    return out


BOXES = {b["box_id"]: b for b in json.loads((ROOT / "data" / "boxes.json").read_text(encoding="utf-8"))["boxes"]}


def load(p: Path) -> list[dict]:
    """report.json 하나 → 경우 목록 (여러 상자면 상자마다 하나)."""
    r = json.loads(p.read_text(encoding="utf-8"))
    rounds = r.get("rounds")
    base = case_key(p.parent.name)
    if not rounds:
        c = _load_one(p, r)
        c["key"] = base
        return [c]
    out = []
    for k, rr in enumerate(rounds, 1):
        c = _load_one(p, {**r, **rr})
        c["name"] = f"{p.parent.name} · 상자 {k}/{len(rounds)}"
        c["key"] = f"{base} · 상자 {k}/{len(rounds)}"
        out.append(c)
    return out


def case_key(dirname: str) -> str:
    """'03_s4_pepero2_jelly2_llm' → '03_s4_pepero2_jelly2' (baseline · llm 짝 맞추는 열쇠)."""
    return re.sub(r"_(baseline|llm)$", "", dirname)


def pair_up(reports: list[dict]) -> list[dict]:
    """같은 경우(key)의 baseline · llm 을 짝짓는다. 값 = DATA 안 번호, 한쪽이 없으면 그 칸이 빠짐."""
    by: dict[str, dict] = {}
    for i, c in enumerate(reports):
        d = by.setdefault(c["key"], {"key": c["key"]})
        if c.get("mode") in ("baseline", "llm"):
            d[c["mode"]] = i
    # [제어 복사본] baseline · llm 이 아닌 경우(계산값 등)만 있으면 비교 짝이 비어 화면이 멈춤 → 짝 있는 것만
    return [d for d in by.values() if 'baseline' in d or 'llm' in d]


def _load_one(p: Path, r: dict) -> dict:
    if r.get("box_id") and not r.get("box_inner_mm"):          # 예전 리포트: 상자 치수 보충 (긴 변을 가로로)
        b = BOXES[r["box_id"]]
        x, y, z = b["inner"]
        r["box_inner_mm"], r["box_name"] = [max(x, y), min(x, y), z], b["name"]
    judge = r.get("judge") or {}
    llm = r.get("llm") or r.get("result") or {}
    fj = llm.get("final_json") if isinstance(llm, dict) else None
    return {
        "name": p.parent.name,
        "mode": r.get("mode", ""),
        "faults": r.get("faults") or [],
        "box_id": r.get("box_id"), "box_name": r.get("box_name"), "box_inner_mm": r.get("box_inner_mm"),
        "finished": r.get("finished"), "tried": r.get("tried", {}),
        "steps": r.get("steps", []),
        "events": [e for e in r.get("events", []) if e.get("kind") != "try_pack"],
        "method": (fj or {}).get("packing_method", ""),
        "why_box": (fj or {}).get("why_this_box", ""),
        "judge": judge,
        "workspace": r.get("workspace"), "motion": r.get("motion"),
        "items_info": r.get("items_info") or {}, "rules": r.get("rules") or [],
        "rule_violations_actual": r.get("rule_violations_actual") or [],
        "route": r.get("route"), "left_on_table": r.get("left_on_table") or [],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="*")
    ap.add_argument("-o", "--out", default=None)
    ap.add_argument("--open", action="store_true")
    ap.add_argument("--compare", action="store_true", help="처음부터 baseline · LLM 비교 화면")
    ap.add_argument("--charts", action="store_true", help="처음부터 그래프 화면")
    a = ap.parse_args()
    reports = [c for p in collect(a.paths) for c in load(p)]
    if not reports:
        sys.exit("report.json 없음")
    out = Path(a.out) if a.out else HERE / "view3d.html"
    pairs = pair_up(reports)
    html = (TEMPLATE.replace("/*__DATA__*/null", json.dumps(reports, ensure_ascii=False))
                    .replace("/*__PAIRS__*/null", json.dumps(pairs, ensure_ascii=False))
                    .replace("/*__INIT__*/null", json.dumps("charts" if a.charts else "cmp" if a.compare else "one")))
    out.write_text(html, encoding="utf-8")
    n_both = sum("baseline" in q and "llm" in q for q in pairs)
    print(f"{len(reports)}개 경우 → {out}  (baseline · llm 짝 {n_both}개)")
    if (a.compare or a.charts) and not n_both:
        print("주의: llm 결과가 없음 → 비교 화면이 비어 있음 (eval.py --llm 으로 돌린 폴더를 주세요)")
    if a.open:
        subprocess.Popen(["xdg-open", str(out)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


TEMPLATE = r"""<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>적재 결과 3D</title>
<style>
  :root { --bg:#f6f7f9; --panel:#fff; --ink:#1d2330; --mute:#6b7385; --line:#e2e5eb; --accent:#2f6fed;
          --ok:#1f9d55; --warn:#c77700; --bad:#d64545;
          --cB:#f47230; --cL:#257de0; }   /* 그래프 막대: 기본 팔레트 2번 주황 = baseline, 1번 파랑 = LLM */
  * { box-sizing:border-box; }
  body { margin:0; font:14px/1.45 system-ui,"Noto Sans KR",sans-serif; color:var(--ink); background:var(--bg);
         display:grid; grid-template-columns: 1fr 380px; height:100vh; }
  #view { position:relative; min-width:0; }
  #c { width:100%; height:100%; display:block; }
  #hud { position:absolute; left:16px; top:14px; background:rgba(255,255,255,.92); border:1px solid var(--line);
         border-radius:10px; padding:10px 14px; max-width:520px; }
  #hud h1 { font-size:16px; margin:0 0 4px; }
  #hud .sub { color:var(--mute); font-size:13px; }
  #bar { position:absolute; left:16px; right:16px; bottom:14px; background:rgba(255,255,255,.95);
         border:1px solid var(--line); border-radius:10px; padding:10px 14px; display:flex; gap:12px; align-items:center; }
  #bar input[type=range] { flex:1; accent-color:var(--accent); }
  button, select { font:inherit; border:1px solid var(--line); background:#fff; border-radius:8px; padding:5px 10px; cursor:pointer; }
  button:hover { border-color:var(--accent); }
  aside { background:var(--panel); border-left:1px solid var(--line); overflow:auto; padding:14px 16px; }
  aside h2 { font-size:13px; text-transform:none; color:var(--mute); margin:16px 0 6px; font-weight:600; }
  select { width:100%; }
  table { width:100%; border-collapse:collapse; font-size:13px; }
  td, th { padding:5px 4px; border-bottom:1px solid var(--line); text-align:left; vertical-align:top; }
  th { color:var(--mute); font-weight:600; }
  tr.cur { background:#eef3ff; }
  tr.later td { color:#aab0bd; }
  .sw { display:inline-block; width:10px; height:10px; border-radius:3px; margin-right:6px; vertical-align:-1px; }
  .tag { display:inline-block; font-size:11px; padding:0 6px; border-radius:99px; border:1px solid currentColor; }
  .ok { color:var(--ok); } .warn { color:var(--warn); } .bad { color:var(--bad); }
  .ev { font-size:12.5px; padding:4px 0; border-bottom:1px dashed var(--line); }
  .ev b { font-weight:600; }
  .legend { font-size:12.5px; color:var(--mute); }
  .kv { display:grid; grid-template-columns:auto 1fr; gap:2px 10px; font-size:13px; }
  .kv span:nth-child(odd) { color:var(--mute); }
  /* 비교 화면 */
  body.embed { grid-template-columns:1fr; } body.embed aside, body.embed #bar { display:none; }
  body.embed #hud { padding:6px 10px; } body.embed #hud h1 { font-size:14px; }
  body.cmp { grid-template-columns:1fr 470px; } body.cmp #view { display:none; }
  #cmp { display:none; min-width:0; flex-direction:column; }
  body.cmp #cmp { display:flex; }
  #panes { flex:1; display:grid; grid-template-columns:1fr 1fr; gap:8px; padding:8px 8px 0; min-height:0; }
  .pane { display:flex; flex-direction:column; min-width:0; min-height:0; }
  .pane .ph { font-weight:600; padding:2px 4px 6px; display:flex; gap:8px; align-items:center; }
  .pane iframe { flex:1; width:100%; border:1px solid var(--line); border-radius:10px; background:#fff; }
  .pane .empty { flex:1; display:grid; place-items:center; border:1px dashed var(--line); border-radius:10px; color:var(--mute); text-align:center; padding:20px; }
  .mB { color:#b4501a; } .mL { color:#1b64be; }   /* 같은 색상의 어두운 단계 (흰 바탕 글자 대비) */
  #cmpBar { margin:8px; background:#fff; border:1px solid var(--line); border-radius:10px; padding:10px 14px; display:flex; gap:12px; align-items:center; }
  #cmpBar input[type=range] { flex:1; accent-color:var(--accent); }
  tr.diff td { background:#fff6e5; } tr.diff td:first-child { box-shadow:inset 3px 0 0 var(--warn); }
  tr.pick { cursor:pointer; } tr.pick:hover td { background:#eef3ff; } tr.sel td { background:#e3ecff; }
  td.num { text-align:right; font-variant-numeric:tabular-nums; }
  td.nw, #cmpAll td.num { white-space:nowrap; }
  .two { display:grid; grid-template-columns:1fr 1fr; gap:10px; }
  .two > div > b { display:block; font-size:12.5px; margin-bottom:2px; }
  /* 그래프 화면 */
  body.charts { grid-template-columns:1fr 300px; } body.charts #view { display:none; }
  #charts { display:none; overflow:auto; padding:16px 20px 30px; min-width:0; }
  body.charts #charts { display:block; }
  #charts h1 { font-size:17px; margin:0 0 2px; } #charts .sub { color:var(--mute); font-size:13px; margin-bottom:12px; }
  .kpis { display:grid; grid-template-columns:repeat(auto-fill,minmax(190px,1fr)); gap:10px; margin-bottom:16px; }
  .kpi { background:#fff; border:1px solid var(--line); border-radius:10px; padding:10px 12px; }
  .kpi .k { color:var(--mute); font-size:12.5px; } .kpi .v { font-size:20px; font-weight:650; font-variant-numeric:tabular-nums; }
  .kpi .v small { font-size:13px; font-weight:500; color:var(--mute); }
  .lg { display:flex; gap:14px; align-items:center; font-size:13px; margin:0 0 8px; }
  .lg i { display:inline-block; width:12px; height:12px; border-radius:3px; margin-right:5px; vertical-align:-1px; }
  .bt { background:#fff; border:1px solid var(--line); border-radius:10px; padding:6px 12px 10px; }
  .bt .row { display:grid; align-items:center; column-gap:14px; border-bottom:1px solid #eef0f3; padding:5px 0; cursor:pointer; }
  .bt .row:hover { background:#f5f8ff; } .bt .row.hd { cursor:default; background:none; border-bottom:1px solid var(--line); align-items:end; }
  .bt .row.diff .lab { box-shadow:inset 3px 0 0 var(--warn); padding-left:7px; }
  .bt .lab { font-size:13px; line-height:1.3; min-width:0; }
  .bt .lab .legend { font-size:11.5px; }
  .bt .hcell { font-size:12.5px; font-weight:600; } .bt .hcell .legend { font-weight:400; display:flex; justify-content:space-between; font-size:11px; }
  .bt .cell { position:relative; height:22px; display:flex; flex-direction:column; justify-content:center; gap:2px;
              background:linear-gradient(90deg, transparent calc(50% - .5px), #eef0f3 calc(50% - .5px), #eef0f3 calc(50% + .5px), transparent calc(50% + .5px)); }
  .bt .bar { height:8px; border-radius:0 4px 4px 0; min-width:0; }
  .bt .bar.b { background:var(--cB); } .bt .bar.l { background:var(--cL); }
  .bt .bar.na { background:repeating-linear-gradient(45deg,#d6d9df 0 2px,transparent 2px 5px); width:24px !important; border-radius:0; }
  #tip { position:fixed; pointer-events:none; background:#1d2330; color:#fff; font-size:12.5px; padding:6px 9px; border-radius:7px;
         display:none; z-index:20; max-width:320px; line-height:1.4; }
  #tip .sw { width:9px; height:9px; }
</style></head>
<body>
<div id="view">
  <canvas id="c"></canvas>
  <div id="hud"><h1 id="title"></h1><div class="sub" id="subtitle"></div></div>
  <div id="bar">
    <button id="play">▶ 재생</button>
    <input id="slider" type="range" min="0" max="0" value="0">
    <span id="stepLabel" style="min-width:90px;text-align:right"></span>
    <label class="legend"><input type="checkbox" id="showTarget" checked> 목표 자리(점선)</label>
    <label class="legend"><input type="checkbox" id="showWs" checked> 작업대 · 로봇 경로</label>
    <button id="resetCam">시점 초기화</button>
  </div>
</div>
<div id="cmp">
  <div id="panes">
    <div class="pane"><div class="ph mB">실제 모양 (제어 계산) <span class="legend" id="phB"></span></div><div id="paneB" style="display:contents"></div></div>
    <div class="pane"><div class="ph mL">계획 노드 <span class="legend" id="phL"></span></div><div id="paneL" style="display:contents"></div></div>
  </div>
  <div id="cmpBar">
    <button id="cPlay">▶ 재생</button>
    <input id="cSlider" type="range" min="0" max="0" value="0">
    <span id="cLabel" style="min-width:110px;text-align:right"></span>
    <label class="legend"><input type="checkbox" id="cTarget" checked> 목표 자리(점선)</label>
    <label class="legend"><input type="checkbox" id="cWs" checked> 작업대 · 로봇 경로</label>
    <label class="legend"><input type="checkbox" id="cSync" checked> 시점 같이</label>
    <button id="cReset">시점 초기화</button>
  </div>
</div>
<div id="charts">
  <h1>실제 모양 · 계획 노드 경우별 비교</h1>
  <div class="sub" id="chSub"></div>
  <div class="kpis" id="kpis"></div>
  <div class="lg"><span><i style="background:var(--cB)"></i>실제 모양</span><span><i style="background:var(--cL)"></i>계획 노드</span>
    <span class="legend">열마다 눈금이 따로 (0 ~ 그 열 최댓값) · 막대에 마우스 = 값 · 줄 누르면 3D 비교로</span></div>
  <div class="bt" id="bt"></div>
</div>
<div id="tip"></div>
<aside>
  <h2>보기</h2>
  <select id="viewMode"><option value="one">하나씩 보기</option><option value="cmp">실제 모양 · 계획 노드 비교</option><option value="charts">그래프</option></select>
  <div id="chAside" hidden>
  <h2>보여 줄 지표</h2>
  <div id="chMetrics" class="legend" style="display:grid;gap:4px"></div>
  <h2>보는 법</h2>
  <div class="legend">한 줄 = 한 경우 (상자가 여러 개여도 한 줄). 위 막대 = baseline, 아래 = LLM.<br>
  빗금 = 값 없음 (baseline 은 LLM 을 안 부르므로 도구 호출 · 토큰 없음).<br>
  왼쪽 노란 줄 = 결과(상자 · 정답 · 완료 · 다시 놓기 · 재계획 · 놓는 순서)가 다른 경우.<br>
  ✗ 정답 틀림 · ⚠ 미완료(중단) 는 글자로도 표시.<br>
  걸린 시간: baseline = 계산 시간, LLM = 계산 + API 응답 시간.<br>
  상자 시도 = try_pack 횟수 (판단에 들인 계산, 로봇은 안 움직임).</div>
  </div>
  <div id="cmpAside" hidden>
  <h2>비교할 경우</h2>
  <select id="pairPick"></select>
  <h2>지표 비교 <span class="legend">(노란 줄 = 결과가 다름)</span></h2>
  <table><thead><tr><th></th><th class="mB">실제 모양</th><th class="mL">계획 노드</th></tr></thead><tbody id="cmpTable"></tbody></table>
  <div id="cmpMethod"></div>
  <h2>놓는 순서 · 자세</h2>
  <table><thead><tr><th>#</th><th class="mB">실제 모양</th><th class="mL">계획 노드</th></tr></thead><tbody id="cmpOrder"></tbody></table>
  <h2>이 단계의 폐루프 기록</h2>
  <div class="two"><div><b class="mB">실제 모양</b><div id="cmpEvB"></div></div><div><b class="mL">계획 노드</b><div id="cmpEvL"></div></div></div>
  <h2>전체 경우 <span class="legend">(누르면 그 경우로)</span></h2>
  <table><thead><tr><th>경우</th><th>상자</th><th>정답</th><th>다시 놓기</th><th>예상 s</th><th>LLM 비용</th></tr></thead><tbody id="cmpAll"></tbody></table>
  <div class="legend" id="cmpTotals" style="margin-top:6px"></div>
  </div>
  <div id="oneAside">
  <h2>경우</h2>
  <select id="pick"></select>
  <h2>결과</h2>
  <div class="kv" id="summary"></div>
  <h2>단계</h2>
  <table><thead><tr><th>#</th><th>물건</th><th>자세</th><th>확인</th><th>오차</th><th>이동</th></tr></thead><tbody id="steps"></tbody></table>
  <h2>이 단계의 폐루프 기록</h2>
  <div id="events"></div>
  <h2>보는 법</h2>
  <div class="legend">마우스 끌기 = 회전, 휠 = 확대, 오른쪽 끌기 = 이동.<br>
  색 상자 = 실제로 놓인 자리(확인 결과), 점선 = 계획한 목표 자리. 둘이 다르면 밀린 것.<br>
  좌표: 상자 내부 바닥 모서리 원점, 가로 = 긴 변, 세로 = 짧은 변 (mm).<br>
  ❄ = 차가운 것, ★ = 귀중품. 바나나우유 · 사탕 케이스 · 아이스 박스 · 아이스크림 바 · 시계 상자 · 반지 케이스 ·
  원통 과자 통 · 음료 캔 · 육각 선물 상자 · 육각 차 캔은 시험용 가정 물성.<br>
  작업대 · 로봇 경로: 선반 좌표(로봇 베이스 원점). 파란 선 = 이 단계 로봇 이동, 회색 = 지난 단계. 위치 값은 가정값.</div>
  </div>
</aside>

<script type="importmap">
{ "imports": { "three": "https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js",
               "three/addons/": "https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/" } }
</script>
<script type="module">
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const DATA = /*__DATA__*/null;
const PAIRS = /*__PAIRS__*/null;      // [{key, baseline: DATA 번호, llm: DATA 번호}]
const INIT_VIEW = /*__INIT__*/null;   // "one" | "cmp"
const QS = new URLSearchParams(location.search);
const EMBED = QS.get("embed");        // 비교 화면 안의 한쪽 (B | L): 옆 칸 · 아래 막대 없이 3D 만
if (EMBED) document.body.classList.add("embed");
const NAMES = { pepero_almond:"빼빼로", OREO_original:"오레오", pie:"몽쉘", jelly_red:"마이쮸",
                pringles_can:"원통 과자 통", drink_can:"음료 캔", hex_gift:"육각 선물 상자", hex_tea:"육각 차 캔",
                block_warm_light:"블록 상온·가벼움", block_warm_heavy:"블록 상온·무거움", block_cool_light:"블록 냉장·가벼움",
                block_cool_heavy:"블록 냉장·무거움", block_hot_mid:"블록 따뜻함·보통",
                banana_milk:"바나나우유", candy_case:"사탕 케이스", ice_box:"아이스 박스", ice_bar:"아이스크림 바",
                watch_box:"시계 상자", ring_case:"반지 케이스",
                digestive:"다이제", chocobi:"초코비", chocopick:"초코픽" };
const COLORS = { pepero_almond:0xd94f3d, OREO_original:0x2b3a8c, pie:0xc98a2b, jelly_red:0x8e44ad,
                 banana_milk:0xe9c43b, candy_case:0xe85d9b, ice_box:0x4fb3e8, ice_bar:0x8fd3f4,
                 watch_box:0xb8860b, ring_case:0xd4af37,
                 pringles_can:0xc0392b, drink_can:0x5dade2, hex_gift:0x27ae60, hex_tea:0x7d9b3a,
                 block_warm_light:0xf5b041, block_warm_heavy:0xb9770e, block_cool_light:0x85c1e9,
                 block_cool_heavy:0x1f618d, block_hot_mid:0xe74c3c,
                 digestive:0x5b8bd0, chocobi:0xd98c3a, chocopick:0xb05fc0 };
const RULE_KO = { same_temperature:"같은 온도끼리", cold_bottom:"차가운 것 아래", heavy_bottom:"무거운 것 아래",
                  valuable_top:"귀중품 위로", same_attributes:"같은 속성끼리", same_kind:"같은 상품끼리" };
// 이름 + 표시: ❄ 차가운 것, ★ 귀중품
function tagName(id, pid){ const inf = (R && R.items_info && R.items_info[id]) || {};
  return (NAMES[pid] ?? pid) + (["cold","frozen"].includes(inf.temperature) ? " ❄" : "") + (inf.valuable ? " ★" : ""); }
const fallbackColors = [0x2a9d8f,0xe76f51,0x264653,0xf4a261];
const colorOf = pid => COLORS[pid] ?? fallbackColors[[...pid].reduce((a,c)=>a+c.charCodeAt(0),0)%fallbackColors.length];
const hex = c => "#" + c.toString(16).padStart(6,"0");
const STATE = { verified:["확인 OK","ok"], accepted:["인정(밀림)","warn"], placed:["확인 전","warn"], planned:["안 놓음","bad"] };

// ---- three.js 기본
const canvas = document.getElementById("c");
const renderer = new THREE.WebGLRenderer({ canvas, antialias:true });
renderer.setPixelRatio(devicePixelRatio);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xf6f7f9);
const camera = new THREE.PerspectiveCamera(40, 1, 1, 5000);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = !EMBED;     // 비교 화면에서는 두 쪽 시점이 정확히 같도록 관성 끔
scene.add(new THREE.HemisphereLight(0xffffff, 0xb0b6c2, 1.0));
const sun = new THREE.DirectionalLight(0xffffff, 1.1); sun.position.set(300, 600, 400); scene.add(sun);
const world = new THREE.Group(); scene.add(world);

function resize(){ const r = canvas.parentElement.getBoundingClientRect();
  renderer.setSize(r.width, r.height, false); camera.aspect = r.width / r.height; camera.updateProjectionMatrix(); }
addEventListener("resize", resize);

// 계산 좌표(x=긴 변, y=짧은 변, z=위, 오른손) → three(x, y=위, z=화면 앞쪽). y → -z 로 바꿔야 거울상이 안 된다
const V = (x,y,z) => new THREE.Vector3(x, z, -y);

function label(text, color="#1d2330", size=28){
  const cv = document.createElement("canvas"), g = cv.getContext("2d");
  g.font = `600 ${size}px system-ui, "Noto Sans KR", sans-serif`;
  const w = Math.ceil(g.measureText(text).width) + 16; cv.width = w; cv.height = size + 14;
  g.font = `600 ${size}px system-ui, "Noto Sans KR", sans-serif`;
  g.fillStyle = "rgba(255,255,255,.85)"; g.fillRect(0,0,cv.width,cv.height);
  g.fillStyle = color; g.textBaseline = "middle"; g.fillText(text, 8, cv.height/2);
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map:new THREE.CanvasTexture(cv), depthTest:false }));
  const k = 0.32 * (typeof wsOn === "function" && R && wsOn() ? 2.4 : 1);   // 작업대 전체를 볼 때는 글자를 키움
  sp.scale.set(cv.width*k, cv.height*k, 1); sp.renderOrder = 10; return sp;
}

// 형태별 모양 [제어 복사본]: 원통 · 육각기둥 · 원뿔대를 pose.axis(기둥 긴 축, 상자 좌표) 방향으로 그림.
//   pose 없으면 예전처럼 세움(z). three 원기둥은 축 = three Y(위), 6각의 꼭짓점 = three ±Z 쪽.
//   육각: 꼭짓점이 단면의 넓은 쪽을 향하게 (눕히면 면이 바닥). 원뿔대: flip = 넓은 쪽이 아래.
function geomFor(size, shape, pose){
  const [sx,sy,sz] = size, axis = (pose && pose.axis) || "z";
  if (!["cylinder","hex_prism","frustum"].includes(shape)) return new THREE.BoxGeometry(sx, sz, sy);
  const len = {x:sx, y:sy, z:sz}[axis];
  const [cu, cv] = axis === "x" ? [sy, sz] : axis === "y" ? [sx, sz] : [sx, sy];   // 단면 (가로, 세로)
  let g;
  if (shape === "cylinder") g = new THREE.CylinderGeometry(Math.min(cu,cv)/2, Math.min(cu,cv)/2, len, 40);
  else if (shape === "hex_prism") g = new THREE.CylinderGeometry(Math.max(cu,cv)/2, Math.max(cu,cv)/2, len, 6);
  else {
    const big = Math.max(cu,cv)/2, small = ((pose && pose.small_d) || big*1.2)/2;
    g = pose && pose.flip ? new THREE.CylinderGeometry(small, big, len, 40) : new THREE.CylinderGeometry(big, small, len, 40);
  }
  const cornersAlongFirst = cu >= cv;          // 6각 꼭짓점을 단면 가로(첫 축) 쪽으로
  if (axis === "z"){ if (cornersAlongFirst) g.rotateY(Math.PI/2); }            // 꼭짓점 → 상자 x
  else if (axis === "x"){ if (!cornersAlongFirst) g.rotateY(Math.PI/2); g.rotateZ(-Math.PI/2); }  // 축 → x
  else { if (cornersAlongFirst) g.rotateY(Math.PI/2); g.rotateX(Math.PI/2); }   // 축 → y
  return g;
}
// [제어 복사본] 자세 표시: pose 가 있으면 눕힘 · 뒤집음, 없으면 예전 표시(세움)
function poseTag(s){ if (!s.pose) return s.tipped ? " (세움)" : "";
  return (s.pose.axis !== "z" ? " (눕힘)" : "") + (s.pose.flip ? " (뒤집음)" : ""); }
function shapeOf(id){ return (R && R.items_info && R.items_info[id] && R.items_info[id].shape) || "box"; }

function cuboid(pos, size, color, opts={}){
  const [sx,sy,sz] = size, g = geomFor(size, opts.shape, opts.pose);
  const grp = new THREE.Group();
  if (!opts.wireOnly){
    const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color, roughness:.65, transparent:!!opts.opacity, opacity:opts.opacity ?? 1 }));
    grp.add(m);
  }
  const e = new THREE.LineSegments(new THREE.EdgesGeometry(g),
    opts.dashed ? new THREE.LineDashedMaterial({ color, dashSize:6, gapSize:4 })
                : new THREE.LineBasicMaterial({ color: opts.edge ?? 0x1d2330, transparent:true, opacity:.55 }));
  if (opts.dashed) e.computeLineDistances();
  grp.add(e);
  grp.position.copy(V(pos[0]+sx/2, pos[1]+sy/2, pos[2]+sz/2));
  return grp;
}

// ---- 상태
let R = null, step = 0, timer = null;
const pick = document.getElementById("pick"), slider = document.getElementById("slider");
DATA.forEach((r,i) => { const o = document.createElement("option"); o.value = i;
  o.textContent = `${r.name}${r.box_id ? "  · 상자 " + r.box_id : "  · 상자 없음"}`; pick.appendChild(o); });

function setReport(i){
  R = DATA[i]; step = R.steps.length;
  slider.max = R.steps.length; slider.value = step;
  const inner = R.box_inner_mm;
  document.getElementById("title").textContent = R.box_id ? `${R.box_name ?? "상자 " + R.box_id}  ${inner.map(Math.round).join("×")}mm` : "상자 확정 안 됨";
  document.getElementById("subtitle").textContent =
    [R.mode && `방식 ${R.mode}`, R.faults.length ? `고장 ${R.faults.join(", ")}` : "고장 없음",
     R.finished ? "완료" : "미완료"].filter(Boolean).join(" · ");
  const tried = Object.entries(R.tried).map(([b,ok]) => `${b}호 ${ok ? "✓" : "✗"}`).join("  ");
  const j = R.judge || {};
  document.getElementById("summary").innerHTML =
    `<span>시도한 상자</span><span>${tried || "-"}</span>` +
    (j.gt !== undefined ? `<span>정답 상자</span><span>${j.gt ?? "없음"} ${j.box_ok ? '<span class="tag ok">맞음</span>' : '<span class="tag bad">틀림</span>'}</span>` : "") +
    (R.method ? `<span>정리 방법</span><span>${R.method}</span>` : "") +
    (R.why_box ? `<span>상자 이유</span><span>${R.why_box}</span>` : "") +
    (R.rules.length ? `<span>포장 조건</span><span>${R.rules.map(r => RULE_KO[r] ?? r).join(" · ")} ` +
       (R.rule_violations_actual.length ? `<span class="tag bad">실제 위반 ${R.rule_violations_actual.length}</span><br><span class="legend">${R.rule_violations_actual.join("<br>")}</span>`
                                        : (R.steps.length ? '<span class="tag ok">실제 자리 모두 지킴</span>' : "")) + `</span>` : "") +
    (R.motion ? `<span>로봇 움직임</span><span>예상 ${R.motion.est_seconds}s · 이동 ${(R.motion.path_mm/1000).toFixed(2)}m · 손목 ${R.motion.wrist_deg}° · 세우기 ${R.motion.tips}회` +
      (R.motion.floor_fill != null ? `<br>바닥 채움 ${(R.motion.floor_fill*100).toFixed(0)}% (선호: 아래 부분 꽉 참)` : "") +
      (R.route ? `<br>이동 경로(놓는 순서) 최적화: ${R.route.before_s}초 → ${R.route.after_s}초` : "") +
      (R.left_on_table && R.left_on_table.length ? `<br><b>다음 상자로 남김:</b> ${R.left_on_table.join(", ")}` : "") + `</span>` : "") +
    (j.tool_calls ? `<span>LLM 비용</span><span>tool ${j.tool_calls}회 · ${j.tokens} 토큰 · ${j.sec}s</span>` : "");
  fitCamera(); draw();
}

function wsOn(){ return document.getElementById("showWs").checked && R.workspace && R.workspace.box_origin_mm; }
function fitCamera(){
  if (wsOn()){   // 작업대 전체: x 250~720, y -330~330 (robot.yaml)
    controls.target.copy(V(470, 0, 0));
    camera.position.copy(V(470, -900, 900)); controls.update(); return;
  }
  const [W,D,H] = R.box_inner_mm ?? [300,200,100];
  controls.target.copy(V(W/2, D/2, H/3));
  camera.position.copy(V(W*1.05, -D*1.05, Math.max(W, D)*1.9));   // 앞쪽 위에서 비스듬히 내려다봄
  controls.update();
}

function draw(){
  world.clear();
  const showT = document.getElementById("showTarget").checked;
  const ws = wsOn() ? R.workspace : null;
  // 상자와 상자 안 물건은 bg 에 그린다. 작업 공간 보기면 bg 를 선반 좌표의 상자 위치로 옮김
  const bg = new THREE.Group(); world.add(bg);
  if (ws){
    const o = ws.box_origin_mm; bg.position.copy(V(o[0], o[1], o[2] ?? 0)); bg.rotation.y = (ws.box_yaw_deg ?? 0) * Math.PI / 180;
    drawWorkspace(ws);
  }
  if (R.box_inner_mm){
    const [W,D,H] = R.box_inner_mm;
    bg.add(cuboid([0,0,0],[W,D,H],0x6b7385,{ wireOnly:true, edge:0x6b7385 }));
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(W, D), new THREE.MeshStandardMaterial({ color:0xd8c3a0, side:THREE.DoubleSide }));
    floor.rotation.x = -Math.PI/2; floor.position.copy(V(W/2, D/2, -0.5)); bg.add(floor);
    const lx = label(`가로 ${Math.round(W)}`, "#6b7385", 22); lx.position.copy(V(W/2, -18, 0)); bg.add(lx);
    const ly = label(`세로 ${Math.round(D)}`, "#6b7385", 22); ly.position.copy(V(-24, D/2, 0)); bg.add(ly);
    const lz = label(`높이 ${Math.round(H)}`, "#6b7385", 22); lz.position.copy(V(-24, -10, H)); bg.add(lz);
  }
  R.steps.forEach((s, k) => {
    if (k >= step) return;
    const col = colorOf(s.product_id), cur = k === step - 1;
    if (s.actual_pos_mm){
      bg.add(cuboid(s.actual_pos_mm, s.actual_size_mm ?? s.size_mm, col, { opacity: cur ? 1 : .88, edge: cur ? 0x000000 : 0x1d2330, shape: shapeOf(s.instance_id), pose: s.pose }));
    }
    const off = s.actual_pos_mm ? Math.hypot(s.actual_pos_mm[0]-s.pos_mm[0], s.actual_pos_mm[1]-s.pos_mm[1]) : Infinity;
    if (showT && (off > 3 || !s.actual_pos_mm)) bg.add(cuboid(s.pos_mm, s.size_mm, col, { wireOnly:true, dashed:true, shape: shapeOf(s.instance_id), pose: s.pose }));
    const p = s.actual_pos_mm ?? s.pos_mm, sz = s.actual_size_mm ?? s.size_mm;
    const lb = label(`${s.step}. ${tagName(s.instance_id, s.product_id)}${poseTag(s)}`, hex(col), 24);
    lb.position.copy(V(p[0]+sz[0]/2, p[1]+sz[1]/2, p[2]+sz[2]+12)); bg.add(lb);
  });
  document.getElementById("stepLabel").textContent = `${step} / ${R.steps.length} 단계`;
  renderTable(); renderEvents();
}

function drawWorkspace(ws){
  // 작업대 (robot.yaml 작업 범위)
  const tbl = new THREE.Mesh(new THREE.PlaneGeometry(470, 660), new THREE.MeshStandardMaterial({ color:0xe9ebef, side:THREE.DoubleSide }));
  tbl.rotation.x = -Math.PI/2; tbl.position.copy(V(485, 0, -1)); world.add(tbl);
  const grid = new THREE.GridHelper(700, 14, 0xd0d4db, 0xdde0e6); grid.position.copy(V(485, 0, -0.8)); world.add(grid);
  // 로봇 베이스(원점) · 홈 · 멈춤턱
  const base = new THREE.Mesh(new THREE.CylinderGeometry(60, 70, 40, 32), new THREE.MeshStandardMaterial({ color:0x9aa3b2 }));
  base.position.copy(V(0, 0, 20)); world.add(base);
  const lb0 = label("로봇 베이스", "#6b7385", 22); lb0.position.copy(V(0, 0, 70)); world.add(lb0);
  if (ws.home_mm){ const h = new THREE.Mesh(new THREE.SphereGeometry(10), new THREE.MeshStandardMaterial({ color:0x2f6fed }));
    h.position.copy(V(...ws.home_mm)); world.add(h);
    const l = label("홈", "#2f6fed", 22); l.position.copy(V(ws.home_mm[0], ws.home_mm[1], ws.home_mm[2] + 25)); world.add(l); }
  if (ws.stopper_mm){ world.add(cuboid([ws.stopper_mm[0]-40, ws.stopper_mm[1]-5, 0], [80, 10, 8], 0x555555));
    const l = label("멈춤턱", "#555", 22); l.position.copy(V(ws.stopper_mm[0], ws.stopper_mm[1], 30)); world.add(l); }
  // 아직 안 놓은 물건: 작업대 위 집을 자리
  const placed = new Set(R.steps.slice(0, step).map(s => s.instance_id));
  for (const pk of ws.picks ?? []){
    if (placed.has(pk.instance_id)) continue;
    const [L, Wd, Ht] = pk.dims_mm, col = colorOf(pk.product_id);
    const g = new THREE.Group();
    const geo = geomFor([L, Wd, Ht], shapeOf(pk.instance_id));
    g.add(new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color:col, roughness:.65 })));
    g.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), new THREE.LineBasicMaterial({ color:0x1d2330, transparent:true, opacity:.5 })));
    g.position.copy(V(pk.xy[0], pk.xy[1], Ht/2)); g.rotation.y = (pk.yaw_deg ?? 0) * Math.PI / 180; world.add(g);
    const l = label(tagName(pk.instance_id, pk.product_id), hex(col), 22); l.position.copy(V(pk.xy[0], pk.xy[1], Ht + 20)); world.add(l);
  }
  // 로봇 경로: 지난 단계 회색, 현재 단계 파랑. 마지막 단계면 홈 복귀까지
  const wps = ws.waypoints ?? [];
  const seg = (pts, color) => { if (pts.length < 2) return;
    world.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts.map(w => V(w[0], w[1], w[2]))),
                             new THREE.LineBasicMaterial({ color }))); };
  for (let k = 1; k <= Math.min(step, R.steps.length); k++){
    const prev = wps.filter(w => w[3] === k - 1).slice(-1), cur = wps.filter(w => w[3] === k);
    seg([...prev, ...cur], k === step ? 0x2f6fed : 0xb4bac6);
  }
  if (step === R.steps.length){ const last = wps.filter(w => w[3] === R.steps.length).slice(-1), back = wps.filter(w => w[3] === R.steps.length + 1);
    seg([...last, ...back], 0x2f6fed); }
}

function renderTable(){
  document.getElementById("steps").innerHTML = R.steps.map((s,k) => {
    const [txt, cls] = STATE[s.state] ?? [s.state, ""];
    const off = s.actual_pos_mm ? Math.hypot(s.actual_pos_mm[0]-s.pos_mm[0], s.actual_pos_mm[1]-s.pos_mm[1]).toFixed(1)+"mm" : "-";
    const rowCls = k === step-1 ? "cur" : (k >= step ? "later" : "");
    return `<tr class="${rowCls}" data-k="${k}"><td>${s.step}</td>
      <td><span class="sw" style="background:${hex(colorOf(s.product_id))}"></span>${tagName(s.instance_id, s.product_id)}
        <br><span class="legend">${(R.items_info[s.instance_id] || {}).weight_g ?? "-"}g · 바닥 ${Math.round((s.actual_pos_mm ?? s.pos_mm)[2])}mm</span></td>
      <td>${{cylinder:"원통 ", hex_prism:"육각 ", frustum:"원뿔대 "}[shapeOf(s.instance_id)] ?? ""}${s.pose ? (poseTag(s).trim() || "세움") : (s.tipped ? "밀어서 세움" : (s.yaw_in_box_deg ? s.yaw_in_box_deg + "°" : "그대로"))}<br><span class="legend">${s.size_mm.map(Math.round).join("×")}</span></td>
      <td><span class="tag ${cls}">${txt}</span></td><td>${off}</td>
      <td>${(() => { const m = R.motion?.per_step?.find(x => x.step === s.step); return m ? (m.path_mm/1000).toFixed(2) + "m" + (m.wrist_deg ? "<br><span class=legend>손목 " + m.wrist_deg + "°</span>" : "") : "-"; })()}</td></tr>`;
  }).join("");
  document.querySelectorAll("#steps tr").forEach(tr => tr.onclick = () => { step = +tr.dataset.k + 1; slider.value = step; draw(); });
}

const EV = { observe_table:"작업대 확인", commit:"계획 확정", execute:"놓기", verify:"확인", retry:"다시 놓기",
             accept:"그 자리 인정", replan:"남은 물건 재계획", final_check:"최종 확인", abort:"중단" };
function renderEvents(){ document.getElementById("events").innerHTML = evHtml(R, step); }
// 한 단계에 해당하는 기록: execute(step) 부터 다음 execute 전까지 (0 단계 = 확인 · 확정)
function evHtml(r, st){
  const ev = r.events; let html = "";
  if (st === 0){ html = ev.filter(e => ["observe_table","commit","abort"].includes(e.kind)).map(fmt).join(""); }
  else {
    let on = false;
    for (const e of ev){
      if (e.kind === "execute") on = e.step === st;
      if (on || (e.kind === "final_check" && st === r.steps.length) || (e.kind === "abort" && st === r.steps.length)) html += fmt(e);
    }
  }
  return html || '<div class="legend">기록 없음</div>';
}
function fmt(e){
  let d = "";
  if (e.kind === "verify") d = `<span class="${e.status === "ok" ? "ok" : (e.status === "offset" || e.status === "rotated" ? "warn" : "bad")}">${e.status}</span>` + (e.error_mm != null ? ` · ${e.error_mm}mm` : "");
  else if (e.kind === "accept") d = (e.blocked?.length ? `막힌 단계 ${e.blocked.join(", ")}` : "막힌 단계 없음") + (e.reason ? ` · ${e.reason}` : "");
  else if (e.kind === "replan") d = e.ok ? `<span class="ok">성공</span>` : `<span class="bad">실패</span>`;
  else if (e.kind === "commit") d = `상자 ${e.box_id}` + (e.reason ? ` · ${e.reason}` : "");
  else if (e.kind === "abort") d = `<span class="bad">${e.reason}</span>`;
  else if (e.kind === "final_check") d = e.ok ? `<span class="ok">OK</span>` : `<span class="bad">미완료 ${e.pending}</span>`;
  else if (e.kind === "execute") d = e.instance + (e.tipped ? " · 밀어서 세움" : "");
  else if (e.kind === "retry") d = `${e.n}회째`;
  else if (e.kind === "observe_table") d = `물건 ${e.n}개`;
  return `<div class="ev"><b>${EV[e.kind] ?? e.kind}</b> ${d}</div>`;
}

slider.oninput = () => { step = +slider.value; draw(); };
pick.onchange = () => setReport(+pick.value);
document.getElementById("showTarget").onchange = draw;
document.getElementById("showWs").onchange = () => { fitCamera(); draw(); };
document.getElementById("resetCam").onclick = fitCamera;
document.getElementById("play").onclick = () => {
  if (timer){ clearInterval(timer); timer = null; document.getElementById("play").textContent = "▶ 재생"; return; }
  step = 0; slider.value = 0; draw(); document.getElementById("play").textContent = "■ 멈춤";
  timer = setInterval(() => { if (step >= R.steps.length){ clearInterval(timer); timer = null; document.getElementById("play").textContent = "▶ 재생"; return; }
    step++; slider.value = step; draw(); }, 900);
};

// ---- 비교 화면 안의 한쪽 (iframe): 부모가 보내는 단계 · 시점 · 보기 설정을 따름, 사용자가 돌린 시점은 부모에 알림
let userCam = false, userCamT = null;
if (EMBED){
  controls.addEventListener("start", () => { userCam = true; clearTimeout(userCamT); });
  controls.addEventListener("end", () => { userCamT = setTimeout(() => userCam = false, 300); });
  controls.addEventListener("change", () => { if (userCam) parent.postMessage({ t:"cam", from:EMBED,
    p:camera.position.toArray(), tg:controls.target.toArray() }, "*"); });
  addEventListener("message", ev => {
    const m = ev.data || {};
    if (m.t === "step"){ step = Math.min(Math.max(m.step, 0), R.steps.length); slider.value = step; draw(); }
    else if (m.t === "cam"){ camera.position.fromArray(m.p); controls.target.fromArray(m.tg); controls.update(); }
    else if (m.t === "opt"){ document.getElementById("showTarget").checked = m.target; document.getElementById("showWs").checked = m.ws; fitCamera(); draw(); }
    else if (m.t === "reset") fitCamera();
  });
}

// ---- 비교 화면 (부모): 왼쪽 baseline · 오른쪽 LLM 을 같은 HTML 로 띄우고 단계 슬라이더 하나로 함께 움직임
const cSlider = document.getElementById("cSlider"), pairPick = document.getElementById("pairPick");
let P = null, cStep = 0, cTimer = null;
const both = q => q.baseline !== undefined && q.llm !== undefined;
const pairLabel = q => { const r = DATA[q.baseline ?? q.llm], j = r.judge || {};
  return `${q.key}${j.faults && j.faults !== "-" ? "  · 고장 " + j.faults : ""}${both(q) ? "" : "  (한쪽만)"}`; };
PAIRS.forEach((q, i) => { const o = document.createElement("option"); o.value = i; o.textContent = pairLabel(q); pairPick.appendChild(o); });

function nameOf(r, id, pid){ const inf = (r.items_info || {})[id] || {};
  return (NAMES[pid] ?? pid) + (["cold","frozen"].includes(inf.temperature) ? " ❄" : "") + (inf.valuable ? " ★" : ""); }
// 비교 지표: [이름, 값 함수, 비용 줄(항상 다름 → 강조 안 함)]
const METRICS = [
  ["고른 상자", r => r.box_id ? `${r.box_id}호 ${r.box_name ?? ""}` : "없음"],
  ["상자 흐름", r => (r.judge || {}).boxes ?? "-"],
  ["최소 상자 정답", r => { const j = r.judge || {}; return j.box_ok === undefined ? "-" : (j.box_ok ? "✓ 맞음" : "✗ 틀림") + ` (정답 ${j.gt ?? "없음"})`; }],
  ["완료", r => r.finished ? "✓" : "✗"],
  ["실제 조건 위반", r => r.rule_violations_actual.length],
  ["확인에서 잡은 고장", r => (r.judge || {}).verify_problems ?? "-"],
  ["다시 놓기", r => (r.judge || {}).retries ?? "-"],
  ["남은 물건 재계획", r => (r.judge || {}).replans ?? "-"],
  ["상자 시도 (try_pack)", r => (r.judge || {}).try_packs ?? "-"],
  ["단계 수", r => r.steps.length],
  ["움직임 예상", r => r.motion?.est_seconds != null ? r.motion.est_seconds + "s" : "-"],
  ["이동 거리", r => r.motion?.path_mm != null ? (r.motion.path_mm / 1000).toFixed(2) + "m" : "-"],
  ["손목 회전", r => r.motion?.wrist_deg != null ? r.motion.wrist_deg + "°" : "-"],
  ["세우기 · 눕히기", r => r.motion?.tips ?? "-"],
  ["바닥 채움", r => r.motion?.floor_fill != null ? Math.round(r.motion.floor_fill * 100) + "%" : "-"],
  ["걸린 시간", r => (r.judge || {}).sec != null ? r.judge.sec + "s" : "-", true],
  ["LLM 호출 · 토큰", r => (r.judge || {}).tool_calls ? `${r.judge.tool_calls}회 · ${r.judge.tokens}` : "-", true],
];
const RESULT_KEYS = ["고른 상자", "상자 흐름", "최소 상자 정답", "완료", "실제 조건 위반", "다시 놓기", "남은 물건 재계획", "움직임 예상"];
const orderSig = r => r.steps.map(s => s.instance_id + (s.tipped ? "^" : "") + (s.yaw_in_box_deg || 0)).join(",");
function pairDiffers(q){
  if (!both(q)) return false;
  const b = DATA[q.baseline], l = DATA[q.llm];
  return METRICS.some(([k, f]) => RESULT_KEYS.includes(k) && String(f(b)) !== String(f(l))) || orderSig(b) !== orderSig(l);
}

function frame(slot, idx, st){
  const host = document.getElementById(slot === "B" ? "paneB" : "paneL");
  if (idx === undefined){ host.innerHTML = `<div class="empty">${slot === "B" ? "baseline" : "LLM"} 결과 없음<br><span class="legend">eval.py --llm 으로 돌린 폴더를 view3d.py 에 주세요</span></div>`; return; }
  const base = location.href.split("#")[0].split("?")[0];
  host.innerHTML = `<iframe id="f${slot}" src="${base}?embed=${slot}&n=${idx}#${idx}/${st}"></iframe>`;
}
const frames = () => ["fB", "fL"].map(id => document.getElementById(id)).filter(Boolean);
const send = (m, except) => frames().forEach(f => { if (f.id !== "f" + except) f.contentWindow.postMessage(m, "*"); });

function openPair(i){
  P = PAIRS[i]; pairPick.value = i;
  const b = DATA[P.baseline], l = DATA[P.llm];
  const n = Math.max(b?.steps.length ?? 0, l?.steps.length ?? 0);
  cStep = n; cSlider.max = n; cSlider.value = n;
  frame("B", P.baseline, n); frame("L", P.llm, n);
  document.getElementById("phB").textContent = b ? `${b.steps.length}단계` : "";
  document.getElementById("phL").textContent = l ? `${l.steps.length}단계` : "";
  history.replaceState(null, "", "#cmp/" + i);
  renderCmp(); renderCmpAll();
}

function renderCmp(){
  const b = DATA[P.baseline], l = DATA[P.llm], g = (r, f) => r ? String(f(r)) : "-";
  document.getElementById("cmpTable").innerHTML = METRICS.map(([k, f, cost]) => {
    const vb = g(b, f), vl = g(l, f), d = !cost && b && l && vb !== vl;
    return `<tr class="${d ? "diff" : ""}"><td>${k}</td><td class="mB">${vb}</td><td class="mL">${vl}</td></tr>`;
  }).join("");
  // [제어 복사본] 두 방식의 결과 요약(method) · 방식 설명(why_box) 을 양쪽 다 보여 줌
  const explain = (r, cls, title) => r && (r.method || r.why_box)
    ? `<div class="legend" style="margin-top:6px"><b class="${cls}">${title}</b> ${r.method ?? ""}${r.why_box ? "<br>" + r.why_box : ""}</div>` : "";
  document.getElementById("cmpMethod").innerHTML = explain(b, "mB", "실제 모양") + explain(l, "mL", "계획 노드");
  const n = Math.max(b?.steps.length ?? 0, l?.steps.length ?? 0), rows = [];
  const cell = (r, k) => { const s = r?.steps[k]; if (!s) return "-";
    const [txt, cls] = STATE[s.state] ?? [s.state, ""];
    return `<span class="sw" style="background:${hex(colorOf(s.product_id))}"></span>${nameOf(r, s.instance_id, s.product_id)}` +
      `<br><span class="legend">${s.tipped ? "밀어서 세움" : (s.yaw_in_box_deg ? s.yaw_in_box_deg + "°" : "그대로")} · ` +
      `(${(s.actual_pos_mm ?? s.pos_mm).map(Math.round).join(", ")})</span> <span class="tag ${cls}">${txt}</span>`; };
  const sig = (r, k) => { const s = r?.steps[k]; return s ? `${s.instance_id}|${s.tipped}|${s.yaw_in_box_deg}|${s.pos_mm.map(Math.round)}` : ""; };
  for (let k = 0; k < n; k++){
    const d = b && l && sig(b, k) !== sig(l, k);
    rows.push(`<tr class="pick ${d ? "diff" : ""} ${k === cStep - 1 ? "cur" : ""} ${k >= cStep ? "later" : ""}" data-k="${k}"><td>${k + 1}</td><td>${cell(b, k)}</td><td>${cell(l, k)}</td></tr>`);
  }
  document.getElementById("cmpOrder").innerHTML = rows.join("") || '<tr><td colspan="3" class="legend">놓은 물건 없음</td></tr>';
  document.querySelectorAll("#cmpOrder tr.pick").forEach(tr => tr.onclick = () => setCStep(+tr.dataset.k + 1));
  document.getElementById("cmpEvB").innerHTML = b ? evHtml(b, Math.min(cStep, b.steps.length)) : "-";
  document.getElementById("cmpEvL").innerHTML = l ? evHtml(l, Math.min(cStep, l.steps.length)) : "-";
  document.getElementById("cLabel").textContent = `${cStep} / ${n} 단계`;
}

function renderCmpAll(){
  const v = (q, m, f) => q[m] === undefined ? "-" : f(DATA[q[m]], DATA[q[m]].judge || {});
  const two = (q, f) => `<span class="mB">${v(q, "baseline", f)}</span> / <span class="mL">${v(q, "llm", f)}</span>`;
  document.getElementById("cmpAll").innerHTML = PAIRS.map((q, i) => `<tr class="pick ${pairDiffers(q) ? "diff" : ""} ${q === P ? "sel" : ""}" data-i="${i}">
    <td>${q.key}${pairDiffers(q) ? ' <span class="tag warn">차이</span>' : ""}<br><span class="legend">${(DATA[q.baseline ?? q.llm].judge || {}).faults ?? ""}</span></td>
    <td class="nw">${two(q, r => r.box_id ?? "없음")}</td><td class="nw">${two(q, (r, j) => j.box_ok === undefined ? "-" : j.box_ok ? "✓" : "✗")}</td>
    <td class="num">${two(q, (r, j) => j.retries ?? "-")}</td><td class="num">${two(q, r => r.motion?.est_seconds ?? "-")}</td>
    <td class="legend">${q.llm === undefined ? "-" : (() => { const j = DATA[q.llm].judge || {}; return j.tool_calls ? `${j.tool_calls}회 · ${(j.tokens / 1000).toFixed(1)}k · ${j.sec}s` : "-"; })()}</td></tr>`).join("");
  document.querySelectorAll("#cmpAll tr.pick").forEach(tr => tr.onclick = () => openPair(+tr.dataset.i));
  const ps = PAIRS.filter(both), okB = ps.filter(q => DATA[q.baseline].judge?.box_ok).length, okL = ps.filter(q => DATA[q.llm].judge?.box_ok).length;
  const tok = ps.reduce((a, q) => a + (+DATA[q.llm].judge?.tokens || 0), 0);
  document.getElementById("cmpTotals").innerHTML = ps.length
    ? `짝 ${ps.length}개 · 결과가 다른 경우 ${ps.filter(pairDiffers).length}개 · 최소 상자 정답 <span class="mB">baseline ${okB}</span> / <span class="mL">LLM ${okL}</span> · LLM 토큰 합 ${(tok / 1000).toFixed(0)}k<br>` +
      `상자가 여러 개인 경우는 상자마다 한 줄 (같은 리포트라 정답 · 다시 놓기 · 비용은 두 줄이 같음)`
    : "baseline · llm 짝이 없음: eval.py --llm 으로 돌린 eval 폴더를 view3d.py 에 주세요";
}

function setCStep(s){ cStep = Math.min(Math.max(s, 0), +cSlider.max); cSlider.value = cStep; send({ t:"step", step:cStep }); renderCmp(); }
cSlider.oninput = () => setCStep(+cSlider.value);
pairPick.onchange = () => openPair(+pairPick.value);
const sendOpt = () => send({ t:"opt", target:document.getElementById("cTarget").checked, ws:document.getElementById("cWs").checked });
document.getElementById("cTarget").onchange = sendOpt;
document.getElementById("cWs").onchange = sendOpt;
document.getElementById("cReset").onclick = () => send({ t:"reset" });
document.getElementById("cPlay").onclick = () => {
  const btn = document.getElementById("cPlay");
  if (cTimer){ clearInterval(cTimer); cTimer = null; btn.textContent = "▶ 재생"; return; }
  setCStep(0); btn.textContent = "■ 멈춤";
  cTimer = setInterval(() => { if (cStep >= +cSlider.max){ clearInterval(cTimer); cTimer = null; btn.textContent = "▶ 재생"; return; } setCStep(cStep + 1); }, 900);
};
addEventListener("message", ev => {   // 한쪽에서 돌린 시점을 다른 쪽에 그대로
  const m = ev.data || {};
  if (!EMBED && m.t === "cam" && document.getElementById("cSync").checked) send(m, m.from);
});
// 새로 뜬 iframe 에 지금 보기 설정 전달 (기본값과 다를 때)
document.getElementById("panes").addEventListener("load", e => { if (e.target.tagName === "IFRAME") sendOpt(); }, true);

// ---- 그래프 화면: 한 줄 = 한 경우, 열 = 지표 (열마다 0 ~ 최댓값 눈금), 막대 2개 = baseline · LLM
const CH_METRICS = [   // [키, 이름, 단위, 값 함수(r, j), 기본 표시]
  ["sec", "걸린 시간", "s", (r, j) => num(j.sec), true],
  ["try", "상자 시도", "회", (r, j) => num(j.try_packs), true],
  ["calls", "도구 호출", "회", (r, j) => num(j.tool_calls), true],
  ["tok", "토큰", "k", (r, j) => j.tokens === "" || j.tokens == null ? null : +j.tokens / 1000, true],
  ["retry", "다시 놓기", "회", (r, j) => num(j.retries), true],
  ["replan", "재계획", "회", (r, j) => num(j.replans), false],
  ["verify", "확인에서 잡은 고장", "회", (r, j) => num(j.verify_problems), false],
  ["est", "움직임 예상", "s", (r, j) => num(r.motion?.est_seconds), false],
  ["path", "이동 거리", "m", (r, j) => r.motion?.path_mm != null ? r.motion.path_mm / 1000 : null, false],
];
const num = v => v === "" || v == null || isNaN(+v) ? null : +v;
const chOn = new Set(CH_METRICS.filter(m => m[4]).map(m => m[0]));
const fmtN = (v, u) => v == null ? "없음" : (Math.abs(v) >= 100 || Number.isInteger(v) ? Math.round(v * 10) / 10 : v.toFixed(u === "k" ? 1 : 2).replace(/\.?0+$/, "")) + (u === "k" ? "k" : u === "회" ? "회" : u);
// 상자가 여러 개인 경우는 리포트 하나 = 한 줄 (judge 가 같음) → 첫 상자 짝만 씀. 움직임은 상자별 합
function chRows(){
  const seen = new Map();
  PAIRS.forEach((q, i) => { const k = q.key.split(" · ")[0];
    if (!seen.has(k)) seen.set(k, { key:k, i, qs:[] }); seen.get(k).qs.push(q); });
  return [...seen.values()].map(g => {
    const side = m => { const rs = g.qs.map(q => DATA[q[m]]).filter(Boolean); if (!rs.length) return null;
      const r0 = rs[0], sum = f => rs.reduce((a, r) => a + (f(r) ?? 0), 0);
      return { r:r0, j:r0.judge || {}, motion:{ est_seconds: rs.some(r => r.motion) ? sum(r => r.motion?.est_seconds) : null,
                                              path_mm: rs.some(r => r.motion) ? sum(r => r.motion?.path_mm) : null } }; };
    return { key:g.key, pairIdx:g.i, B:side("baseline"), L:side("llm"), diff:g.qs.some(pairDiffers) };
  });
}
function val(side, m){ if (!side) return null; return m[3]({ ...side.r, motion:side.motion }, side.j); }

function renderCharts(){
  const rows = chRows(), cols = CH_METRICS.filter(m => chOn.has(m[0]));
  const ps = rows.filter(x => x.B && x.L);
  document.getElementById("chSub").textContent = `경우 ${rows.length}개 · baseline · LLM 둘 다 있는 경우 ${ps.length}개` +
    (rows.length > ps.length ? ` (나머지는 한쪽만: 평가가 아직 안 끝났거나 --llm 없이 돌림)` : "");
  // KPI: 결과는 같은 경우끼리만 센다
  const cnt = (s, f) => ps.filter(x => f(x[s])).length, tot = (s, f) => ps.reduce((a, x) => a + (f(x[s]) ?? 0), 0);
  const kpi = (k, b, l, note = "") => `<div class="kpi"><div class="k">${k}</div><div class="v"><span class="mB">${b}</span> <small>/</small> <span class="mL">${l}</span></div>${note ? `<div class="legend">${note}</div>` : ""}</div>`;
  const slower = ps.filter(x => (num(x.L.j.sec) ?? 0) > (num(x.B.j.sec) ?? 0)).length;
  document.getElementById("kpis").innerHTML = ps.length ? [
    kpi("최소 상자 정답", `${cnt("B", s => s.j.box_ok)}<small>/${ps.length}</small>`, `${cnt("L", s => s.j.box_ok)}<small>/${ps.length}</small>`, "baseline / LLM"),
    kpi("완료 (끝까지 넣음)", `${cnt("B", s => s.r.finished)}<small>/${ps.length}</small>`, `${cnt("L", s => s.r.finished)}<small>/${ps.length}</small>`),
    kpi("걸린 시간 합", fmtN(tot("B", s => num(s.j.sec)), "s"), fmtN(tot("L", s => num(s.j.sec)), "s"), `LLM 이 더 오래 걸린 경우 ${slower}/${ps.length}`),
    kpi("상자 시도 합", fmtN(tot("B", s => num(s.j.try_packs)), "회"), fmtN(tot("L", s => num(s.j.try_packs)), "회"),
        `LLM 이 더 많이 시도한 경우 ${ps.filter(x => (num(x.L.j.try_packs) ?? 0) > (num(x.B.j.try_packs) ?? 0)).length}/${ps.length}`),
    kpi("다시 놓기 합", fmtN(tot("B", s => num(s.j.retries)), "회"), fmtN(tot("L", s => num(s.j.retries)), "회")),
    `<div class="kpi"><div class="k">LLM 비용 합</div><div class="v"><span class="mL">${fmtN(tot("L", s => num(s.j.tokens)) / 1000, "k")}</span> <small>토큰</small></div>
      <div class="legend">도구 호출 ${fmtN(tot("L", s => num(s.j.tool_calls)), "회")} · 결과가 다른 경우 ${ps.filter(x => x.diff).length}/${ps.length}</div></div>`,
  ].join("") : '<div class="legend">baseline · LLM 둘 다 있는 경우가 없음</div>';
  // 막대 표
  const mx = cols.map(m => Math.max(1e-9, ...rows.flatMap(x => [val(x.B, m), val(x.L, m)]).filter(v => v != null)));
  const grid = `grid-template-columns: minmax(170px, 230px) repeat(${cols.length}, minmax(90px, 1fr))`;
  const head = `<div class="row hd" style="${grid}"><div class="hcell">경우</div>` + cols.map((m, c) =>
    `<div class="hcell">${m[1]}<div class="legend"><span>0</span><span>${fmtN(mx[c], m[2])}</span></div></div>`).join("") + `</div>`;
  const bar = (v, c, cls) => v == null ? `<div class="bar na"></div>` : `<div class="bar ${cls}" style="width:${Math.max(v / mx[c] * 100, v > 0 ? 1.5 : 0)}%"></div>`;
  const body = rows.map((x, ri) => {
    const any = x.B || x.L, j = any.j, st = s => !s ? "" : (s.j.box_ok === false ? " ✗" : "") + (s.r.finished ? "" : " ⚠");
    const flags = [x.B && st(x.B) ? `<span class="mB">B${st(x.B)}</span>` : "", x.L && st(x.L) ? `<span class="mL">L${st(x.L)}</span>` : ""].filter(Boolean).join(" ");
    return `<div class="row ${x.diff ? "diff" : ""}" style="${grid}" data-p="${x.pairIdx}">
      <div class="lab">${x.key}${x.diff ? ' <span class="tag warn">차이</span>' : ""}<br><span class="legend">${j.faults && j.faults !== "-" ? "고장 " + j.faults : "고장 없음"}${flags ? " · " + flags : ""}</span></div>` +
      cols.map((m, c) => `<div class="cell" data-r="${ri}" data-c="${c}">${bar(val(x.B, m), c, "b")}${bar(val(x.L, m), c, "l")}</div>`).join("") + `</div>`;
  }).join("");
  const bt = document.getElementById("bt"); bt.innerHTML = head + body;
  const tip = document.getElementById("tip");
  bt.querySelectorAll(".cell").forEach(el => {
    el.onmousemove = e => { const x = rows[+el.dataset.r], m = cols[+el.dataset.c], b = val(x.B, m), l = val(x.L, m);
      const d = b != null && l != null ? l - b : null;
      tip.innerHTML = `<b>${x.key}</b> · ${m[1]}<br><span class="sw" style="background:var(--cB)"></span>baseline ${fmtN(b, m[2])}<br>` +
        `<span class="sw" style="background:var(--cL)"></span>LLM ${fmtN(l, m[2])}` + (d != null && d !== 0 ? `<br>차이 (LLM − baseline) ${d > 0 ? "+" : "−"}${fmtN(Math.abs(d), m[2])}` : "");
      tip.style.display = "block"; tip.style.left = Math.min(e.clientX + 14, innerWidth - 330) + "px"; tip.style.top = (e.clientY + 14) + "px"; };
    el.onmouseleave = () => tip.style.display = "none";
  });
  bt.querySelectorAll(".row[data-p]").forEach(el => el.onclick = () => { tip.style.display = "none"; setView("cmp"); openPair(+el.dataset.p); });
}
document.getElementById("chMetrics").innerHTML = CH_METRICS.map(m =>
  `<label><input type="checkbox" data-k="${m[0]}" ${chOn.has(m[0]) ? "checked" : ""}> ${m[1]} (${m[2]})</label>`).join("");
document.querySelectorAll("#chMetrics input").forEach(cb => cb.onchange = () => { cb.checked ? chOn.add(cb.dataset.k) : chOn.delete(cb.dataset.k); renderCharts(); });

function setView(v){
  const cmp = v === "cmp", ch = v === "charts";
  document.body.classList.toggle("cmp", cmp);
  document.body.classList.toggle("charts", ch);
  document.getElementById("viewMode").value = v;
  document.getElementById("cmpAside").hidden = !cmp;
  document.getElementById("chAside").hidden = !ch;
  document.getElementById("oneAside").hidden = cmp || ch;
  if (cmp){ if (!P){ const i = Math.max(PAIRS.findIndex(both), 0); openPair(i); } else history.replaceState(null, "", "#cmp/" + PAIRS.indexOf(P)); }
  else if (ch){ history.replaceState(null, "", "#charts"); renderCharts(); }
  else { history.replaceState(null, "", "#" + pick.value); resize(); }
}
document.getElementById("viewMode").onchange = e => setView(e.target.value);

resize();
const [hc, hs] = location.hash.slice(1).split("/");          // #경우 · #경우/단계 · #cmp/짝번호
const h0 = Math.min(Math.max(+hc || 0, 0), DATA.length - 1); pick.value = h0; setReport(h0);
if (hs !== undefined && hc !== "cmp"){ step = Math.min(+hs || 0, R.steps.length); slider.value = step; draw(); }
if (!EMBED){
  if (hc === "cmp"){ setView("cmp"); if (hs !== undefined && PAIRS[+hs]) openPair(+hs); }
  else if (hc === "charts") setView("charts");
  else if (INIT_VIEW !== "one" && !location.hash) setView(INIT_VIEW);
}
(function loop(){ if (!document.body.classList.contains("cmp") && !document.body.classList.contains("charts")){ controls.update(); renderer.render(scene, camera); } requestAnimationFrame(loop); })();
</script>
</body></html>
"""

if __name__ == "__main__":
    main()

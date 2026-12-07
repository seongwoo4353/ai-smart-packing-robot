#!/usr/bin/env python3
"""강화학습 학습 현황 대시보드를 HTML 파일 하나로 (2026-12-03). 기록(loop_log · update_log · eval_log · auto_goal)을 파일 안에 넣는다.
  python3 demo/test/rl_dashboard_html.py                       → demo/runs/report/학습현황.html
  python3 demo/test/rl_dashboard_html.py --runs demo/runs_learner --out 병렬_학습현황.html --v6-from "2026-12-03 11:22"
d3 는 인터넷(cdnjs)에서 읽는다. 브라우저로 열기만 하면 됨 (서버 필요 없음)."""
import argparse, collections, json, socket, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
NAMES = {"P001": "빼빼로", "P002": "오레오", "P003": "마이쮸", "P004": "다이제", "P005": "초코송이", "P006": "초코비", "P007": "초코픽"}


def jsonl(f):
    out = []
    if f.is_file():
        for line in f.read_text(encoding="utf-8").splitlines():
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    return out


def s(v):
    return "" if v is None else str(v)


def build(runs: Path, v6_from: str, machine: str, goal_arg: str = ""):
    ver = lambda t: "v6" if t >= v6_from else "v4"
    loop = [r for r in jsonl(runs / "loop_log.jsonl") if not r.get("eval")]
    epochs, n = [], 0
    for r in loop:
        learned = bool(r.get("learned"))
        n += learned
        st = r.get("settings") if isinstance(r.get("settings"), dict) else {}
        epochs.append({"n": s(n if learned else ""), "time": s(r.get("time")), "version": ver(r.get("time", "")), "learned": "1" if learned else "0",
                       "all_loaded": s(int(bool(r.get("all_loaded")))) if learned else "", "reward": s(r.get("reward")) if learned else "",
                       "items": s(len(r.get("failed") or [])) if learned else "", "end": s(r.get("end")), "faults": s(st.get("faults"))})
    updates, k = [], 0
    for u in jsonl(runs / "update_log.jsonl"):
        if "value_loss" not in u:
            continue
        k += 1
        e = u.get("entropy") or [None, None]
        updates.append({"k": s(k), "time": s(u.get("time")), "version": ver(u.get("time", "")), "value_loss": s(u.get("value_loss")),
                        "entropy": s(e[1] if isinstance(e, list) else e), "mean_return": s(u.get("mean_return"))})
    ev, order = collections.defaultdict(list), []
    for r in jsonl(runs / "eval_log.jsonl"):
        if r.get("eval") not in ev:
            order.append(r.get("eval"))
        ev[r.get("eval")].append(r)
    evals = []
    for lab in order:
        rs = [r for r in ev[lab] if r.get("reward") is not None]
        if rs:
            st = rs[0].get("settings") if isinstance(rs[0].get("settings"), dict) else {}
            evals.append({"label": s(lab), "time": s(rs[0].get("time")), "faults": s(st.get("faults")), "epochs": s(len(rs)),
                          "mean_reward": s(round(sum(r["reward"] for r in rs) / len(rs), 1)),
                          "all_loaded_pct": s(round(100 * sum(bool(r.get("all_loaded")) for r in rs) / len(rs), 1))})
    cnt = collections.defaultdict(lambda: [0, 0])
    for r in loop:
        if r.get("learned"):
            for p, fl in zip(r.get("parts") or [], r.get("failed") or []):
                c = cnt[(ver(r.get("time", "")), p.get("product_id"))]
                c[0] += 1
                c[1] += bool(fl)
    products = [{"version": v, "product_id": pid, "product": NAMES.get(pid, s(pid)), "tries": s(t), "fails": s(f), "success_pct": s(round(100 * (t - f) / t, 1))}
                for (v, pid), (t, f) in sorted(cnt.items(), key=lambda kv: (kv[0][0], s(kv[0][1])))]
    goal = goal_arg
    for g in () if goal else (runs / "auto_goal", runs / "goal"):
        if g.is_file():
            goal = g.read_text().strip()
            break
    progress = [{"goal": goal, "exported_at": time.strftime("%Y-%m-%d %H:%M"), "machine": machine, "runs": str(runs)}]
    return {"epochs": epochs, "updates": updates, "evals": evals, "products": products, "progress": progress}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", type=Path, default=ROOT / "demo/runs")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--v6-from", default="2026-12-03 11:22", help="이 시각부터 v6 로 표시")
    ap.add_argument("--machine", default=socket.gethostname())
    ap.add_argument("--goal", default="", help="목표 에포크 (기록 폴더에 auto_goal · goal 이 없을 때, 예: 로컬 DB 사본 results/…)")
    a = ap.parse_args()
    out = a.out or a.runs / "report" / "학습현황.html"
    out.parent.mkdir(parents=True, exist_ok=True)
    data = build(a.runs, a.v6_from, a.machine, a.goal)
    html = PAGE.replace("__DATA__", json.dumps(data, ensure_ascii=False).replace("</", "<\\/"))
    out.write_text(html, encoding="utf-8")
    print(f"만듦: {out}  (배운 에포크 {sum(r['learned'] == '1' for r in data['epochs'])} · 갱신 {len(data['updates'])} · 평가 {len(data['evals'])})")


PAGE = r"""<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>강화학습 학습 현황</title>
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Noto+Sans+KR:wght@400;600&family=Noto+Serif+KR:wght@400&display=swap">
<script src="https://cdnjs.cloudflare.com/ajax/libs/d3/7.8.5/d3.min.js"></script>
<style>
  :root { --color-fg:#1d2430; --color-fg-muted:#5b6574; --color-bg:#f6f7f9; --color-panel:#ffffff; --color-border-line:#dfe3ea;
    --color-ok:#1f8a4c; --color-warn:#b7791f; --color-bad:#c0392b; --s1:#2a6fdb; --s2:#e07b39;
    --font-anthropic-sans:"Noto Sans KR",system-ui,sans-serif; --font-anthropic-serif:"Noto Serif KR",Georgia,serif;
    --cds-font-size-caption:12px; --cds-font-size-body:14px; --cds-font-size-heading:15px; --cds-font-size-title:26px; --cds-font-weight-medium:600;
    --cds-gap-xs:4px; --cds-gap-sm:8px; --cds-gap-md:12px; --cds-gap-lg:20px; --cds-pad-lg:16px; --cds-radius:10px;
    --cds-chart-muted:#b8c0cc; --cds-chart-grid:#e9ecf1; --cds-chart-axis:#c5ccd6; --cds-chart-reference:#8a94a3;
    --cds-text-secondary:#5b6574; --cds-surface-popover:#ffffff; --cds-border:#dfe3ea; --cds-shadow-popover:0 4px 14px rgba(20,30,50,.12); }
  @media (prefers-color-scheme: dark) { :root:not([data-theme="light"]) { --color-fg:#e6e9ef; --color-fg-muted:#9aa4b2; --color-bg:#12151b; --color-panel:#1a1e26;
    --color-border-line:#2b313c; --s1:#5b93ee; --s2:#f0955a; --cds-chart-muted:#4a5260; --cds-chart-grid:#252b35; --cds-chart-axis:#3a414d; --cds-chart-reference:#7b8494;
    --cds-text-secondary:#9aa4b2; --cds-surface-popover:#1f242d; --cds-border:#2b313c; color-scheme:dark; } }
  :root[data-theme="dark"] { --color-fg:#e6e9ef; --color-fg-muted:#9aa4b2; --color-bg:#12151b; --color-panel:#1a1e26; --color-border-line:#2b313c; --s1:#5b93ee; --s2:#f0955a;
    --cds-chart-muted:#4a5260; --cds-chart-grid:#252b35; --cds-chart-axis:#3a414d; --cds-chart-reference:#7b8494; --cds-text-secondary:#9aa4b2;
    --cds-surface-popover:#1f242d; --cds-border:#2b313c; color-scheme:dark; }
  body { margin:0; background:var(--color-bg); color:var(--color-fg); }
  .rl-page { max-width:1200px; margin:0 auto; padding:24px max(16px, env(safe-area-inset-left, 0px)) 40px max(16px, env(safe-area-inset-right, 0px)); }
  .dash-skeleton:empty::after { content:"…"; color:var(--color-fg-muted); }

  .rl { display: flex; flex-direction: column; gap: var(--cds-gap-lg); font-family: var(--font-anthropic-sans); color: var(--color-fg); }
  .rl-head h1 { font-family: var(--font-anthropic-serif); font-weight: 400; font-size: var(--cds-font-size-title); margin: 0; text-wrap: balance; }
  .rl-lede { margin: var(--cds-gap-xs) 0 0; color: var(--color-fg-muted); font-size: var(--cds-font-size-body); max-width: 70ch; }
  .rl-lede b { color: var(--color-fg); font-weight: var(--cds-font-weight-medium); }
  .rl-tiles { display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: var(--cds-gap-md); }
  .rl-tile, .rl-card { background: var(--color-panel); border: 1px solid var(--color-border-line); border-radius: var(--cds-radius); padding: var(--cds-pad-lg); min-width: 0; }
  .rl-tile .lab { font-size: var(--cds-font-size-caption); color: var(--color-fg-muted); letter-spacing: .02em; }
  .rl-tile .val { font-family: var(--font-anthropic-serif); font-weight: 400; font-size: var(--cds-font-size-title); font-variant-numeric: tabular-nums; margin-top: var(--cds-gap-xs); }
  .rl-tile .sub { font-size: var(--cds-font-size-caption); color: var(--color-fg-muted); margin-top: var(--cds-gap-xs); }
  .rl-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(320px, 1fr)); gap: var(--cds-gap-md); }
  .rl-card h2 { font-size: var(--cds-font-size-heading); font-weight: var(--cds-font-weight-medium); margin: 0; }
  .rl-card .note { font-size: var(--cds-font-size-caption); color: var(--color-fg-muted); margin: var(--cds-gap-xs) 0 var(--cds-gap-sm); }
  .rl-chart { position: relative; min-height: 220px; }
  .rl-chart svg { display: block; width: 100%; }
  .rl-chart text { fill: var(--cds-text-secondary); font-size: var(--cds-font-size-caption); font-family: var(--font-anthropic-sans); }
  .rl-chart .grid line { stroke: var(--cds-chart-grid); }
  .rl-chart .grid path, .rl-chart .axis path { stroke: var(--cds-chart-axis); }
  .rl-chart .axis line { stroke: var(--cds-chart-axis); }
  .rl-tip { position: absolute; pointer-events: none; background: var(--cds-surface-popover); border: 1px solid var(--cds-border); box-shadow: var(--cds-shadow-popover); border-radius: var(--cds-radius); padding: 6px 8px; font-size: var(--cds-font-size-caption); color: var(--color-fg); white-space: nowrap; font-variant-numeric: tabular-nums; }
  .rl-legend { display: flex; gap: var(--cds-gap-md); flex-wrap: wrap; font-size: var(--cds-font-size-caption); color: var(--color-fg-muted); margin-bottom: var(--cds-gap-xs); }
  .rl-legend i { display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 6px; vertical-align: -1px; }
  .rl-tablewrap { overflow-x: auto; }
  .rl-table { width: 100%; border-collapse: collapse; font-size: var(--cds-font-size-body); font-variant-numeric: tabular-nums; }
  .rl-table th { text-align: left; font-weight: var(--cds-font-weight-medium); color: var(--color-fg-muted); font-size: var(--cds-font-size-caption); padding: 6px 8px; border-bottom: 1px solid var(--color-border-line); }
  .rl-table td { padding: 6px 8px; border-bottom: 1px solid var(--color-border-line); }
  .rl-table td.num, .rl-table th.num { text-align: right; }
  .rl-foot { font-size: var(--cds-font-size-caption); color: var(--color-fg-muted); }
</style></head>
<body><div class="rl-page"><div class="rl">
  <header class="rl-head" id="summary">
    <h1>강화학습 학습 현황</h1>
    <p class="rl-lede">MuJoCo 적재 계획(PPO) 학습. 지금까지 <b data-draw="learned" data-source="kpi" data-field="learned" class="dash-skeleton"></b> 에포크를 배웠고, 최근 40 에포크에서 주문을 다 담은 비율은 <b data-draw="succ" data-source="kpi" data-field="success40" class="dash-skeleton"></b>, 평균 점수는 <b data-draw="rew" data-source="kpi" data-field="reward40" class="dash-skeleton"></b> 입니다.</p>
  </header>

  <section class="rl-tiles" id="tiles">
    <div class="rl-tile"><div class="lab">배운 에포크 / 목표</div><div class="val"><span data-draw="t-learned" data-source="kpi" data-field="learned" class="dash-skeleton"></span> / <span data-draw="t-goal" data-source="kpi" data-field="goal" class="dash-skeleton"></span></div><div class="sub">점수에 들어간 에포크만</div></div>
    <div class="rl-tile"><div class="lab">다 담은 비율 (최근 40)</div><div class="val dash-skeleton" data-draw="t-succ" data-source="kpi" data-field="success40"></div><div class="sub">주문의 모든 물건을 상자에</div></div>
    <div class="rl-tile"><div class="lab">평균 점수 (최근 40)</div><div class="val dash-skeleton" data-draw="t-rew" data-source="kpi" data-field="reward40"></div><div class="sub">에포크 점수 합 (item_v6)</div></div>
    <div class="rl-tile"><div class="lab">버려진 시도 (v6)</div><div class="val dash-skeleton" data-draw="t-waste" data-source="kpi" data-field="wasted_v6"></div><div class="sub">점수에 안 들어간 시도의 비율</div></div>
    <div class="rl-tile"><div class="lab">정책 갱신</div><div class="val dash-skeleton" data-draw="t-upd" data-source="kpi" data-field="updates"></div><div class="sub">10 에포크마다 한 번</div></div>
    <div class="rl-tile"><div class="lab">엔트로피 (마지막 갱신)</div><div class="val dash-skeleton" data-draw="t-ent" data-source="kpi" data-field="entropy"></div><div class="sub">낮을수록 정책이 한 선택에 모임</div></div>
  </section>

  <section class="rl-grid">
    <div class="rl-card" id="success-chart">
      <h2>다 담은 비율 추이</h2>
      <p class="note">최근 20 에포크 이동 비율. 세로선 = v6 시작 (조합 기준 · 지난 기록 다시 쓰기 · 갱신 강화)</p>
      <div class="rl-chart" data-draw="c-success" data-source="rolling"></div>
    </div>
    <div class="rl-card" id="reward-chart">
      <h2>에포크 점수</h2>
      <p class="note">점 = 에포크 하나, 선 = 최근 20 에포크 평균</p>
      <div class="rl-chart" data-draw="c-reward" data-source="rolling learned"></div>
    </div>
    <div class="rl-card" id="value-chart">
      <h2>가치망 오차 (갱신마다)</h2>
      <p class="note">점수 예측이 실제와 얼마나 다른지. 줄어들수록 이득 신호가 정확함</p>
      <div class="rl-chart" data-draw="c-value" data-source="updates"></div>
    </div>
    <div class="rl-card" id="entropy-chart">
      <h2>엔트로피 (갱신마다)</h2>
      <p class="note">순서 정책의 선택 고르기. 계속 내려가면 정책이 자리를 잡는 중</p>
      <div class="rl-chart" data-draw="c-entropy" data-source="updates"></div>
    </div>
    <div class="rl-card" id="product-chart">
      <h2>상품별 집기 성공률</h2>
      <div class="rl-legend"><span><i data-draw="sw0"></i>v4</span><span><i data-draw="sw1"></i>v6</span></div>
      <div class="rl-chart" data-draw="c-products" data-source="products"></div>
    </div>
    <div class="rl-card" id="waste-chart">
      <h2>점수에 안 들어간 시도 (v6)</h2>
      <p class="note">끝난 이유별 횟수</p>
      <div class="rl-chart" data-draw="c-waste" data-source="wasted"></div>
    </div>
  </section>

  <section class="rl-card" id="evals">
    <h2>평가 (배우지 않고 같은 장면으로)</h2>
    <p class="note">고장 주입 real 은 실제 로봇처럼 실패를 섞은 환경</p>
    <div class="rl-tablewrap">
      <table class="rl-table" data-source="evals" data-row-key="label">
        <thead><tr><th data-field="label">평가</th><th data-field="time">시각</th><th data-field="faults">고장 주입</th><th class="num" data-field="epochs">에포크</th><th class="num" data-field="mean_reward">평균 점수</th><th class="num" data-field="all_loaded_pct">다 담음 %</th></tr></thead>
        <tbody data-draw="t-evals"></tbody>
      </table>
    </div>
  </section>

  <p class="rl-foot">기록: <span data-draw="exported" data-source="progress" data-field="exported_at" data-row="0">—</span> · <span data-draw="machine" data-source="progress" data-field="machine" data-row="0">—</span>. 이 파일을 만들 때의 loop_log · update_log · eval_log 입니다 (다시 만들면 최신).</p>
</div>

</div>
<script>
// 대시보드 type 의 dash API 와 같은 모양 (이 파일 안 데이터만)
const DATA = __DATA__;
const dash = (() => {
  const calcs = {}, draws = [];
  const data = (id) => {
    if (DATA[id]) { const rows = DATA[id]; return { status: 'ok', data: rows, columns: rows[0] ? Object.keys(rows[0]) : [] }; }
    const c = calcs[id];
    if (!c) return { status: 'missing', data: [] };
    if (!('v' in c)) c.v = c.fn(...c.inputs.map((i) => data(i).data));
    return { status: 'ok', data: c.v };
  };
  const run = () => draws.forEach(([name, fn]) => document.querySelectorAll(`[data-draw="${name}"]`).forEach((el) => fn(el)));
  window.addEventListener('resize', () => { clearTimeout(run.t); run.t = setTimeout(run, 150); });
  document.addEventListener('DOMContentLoaded', run);
  return { data, colors: ['var(--s1)', 'var(--s2)'], calc: (id, o) => { calcs[id] = o; }, draw: (name, fn) => draws.push([name, fn]), onData: () => {} };
})();

const num = (v) => (v === null || v === undefined || v === '' ? null : +v);
const fmt1 = d3.format(',.1f'), fmtPct = (v) => (v == null ? '—' : d3.format('.0%')(v));

dash.calc('learned', {
  title: '배운 에포크', description: '점수에 들어간 에포크만, 숫자로 바꾼 것',
  inputs: ['epochs'],
  fn: (epochs) => epochs.filter((r) => r.learned === '1').map((r) => ({
    n: +r.n, time: r.time, version: r.version, all_loaded: +r.all_loaded, reward: +r.reward, items: +r.items }))
});

dash.calc('rolling', {
  title: '최근 20 에포크 이동값', description: '배운 에포크마다 앞 20 에포크의 다 담은 비율과 평균 점수',
  inputs: ['learned'],
  fn: (learned) => learned.map((r, i) => {
    const w = learned.slice(Math.max(0, i - 19), i + 1);
    return { n: r.n, version: r.version, success20: d3.mean(w, (x) => x.all_loaded), reward20: d3.mean(w, (x) => x.reward) };
  })
});

dash.calc('wasted', {
  title: '점수에 안 들어간 시도 (v6)', description: 'v6 구간에서 learned 가 아닌 시도의 끝난 이유별 횟수',
  inputs: ['epochs'],
  fn: (epochs) => d3.rollups(epochs.filter((r) => r.version === 'v6' && r.learned !== '1'), (v) => v.length, (r) => r.end)
    .map(([end, count]) => ({ end, count })).sort((a, b) => b.count - a.count)
});

dash.calc('kpi', {
  title: '요약 숫자', description: '배운 에포크 · 목표 · 최근 40 에포크 다 담은 비율과 평균 점수 · v6 버려진 비율 · 갱신 수 · 마지막 엔트로피',
  inputs: ['learned', 'epochs', 'updates', 'progress'],
  fn: (learned, epochs, updates, progress) => {
    const last = learned.slice(-40);
    const v6 = epochs.filter((r) => r.version === 'v6');
    const u = updates[updates.length - 1];
    return [{
      learned: learned.length,
      goal: progress[0] && progress[0].goal ? +progress[0].goal : null,
      success40: last.length ? d3.mean(last, (r) => r.all_loaded) : null,
      reward40: last.length ? d3.mean(last, (r) => r.reward) : null,
      wasted_v6: v6.length ? v6.filter((r) => r.learned !== '1').length / v6.length : null,
      updates: updates.length,
      entropy: u ? +u.entropy : null
    }];
  }
});

function kpiDraw(field, f) {
  return (el) => {
    const k = dash.data('kpi');
    if (k.status === 'loading') return;
    el.classList.remove('dash-skeleton');
    const v = k.status === 'ok' && k.data[0] ? k.data[0][field] : null;
    el.textContent = v == null ? '—' : f(v);
  };
}
const int = (v) => d3.format(',')(v);
dash.draw('learned', kpiDraw('learned', int));
dash.draw('succ', kpiDraw('success40', fmtPct));
dash.draw('rew', kpiDraw('reward40', fmt1));
dash.draw('t-learned', kpiDraw('learned', int));
dash.draw('t-goal', kpiDraw('goal', int));
dash.draw('t-succ', kpiDraw('success40', fmtPct));
dash.draw('t-rew', kpiDraw('reward40', fmt1));
dash.draw('t-waste', kpiDraw('wasted_v6', fmtPct));
dash.draw('t-upd', kpiDraw('updates', int));
dash.draw('t-ent', kpiDraw('entropy', (v) => d3.format('.2f')(v)));
dash.draw('sw0', (el) => { el.style.background = dash.colors[0]; });
dash.draw('sw1', (el) => { el.style.background = dash.colors[1]; });

function failed(el, msg) { el.replaceChildren(); const p = document.createElement('p'); p.className = 'note'; p.textContent = msg; el.appendChild(p); }

// 선 그래프 (x = 숫자, y = 값). opts: {rows, x, y, yFmt, yDomain, color, xLabel, refX, dots, dotsRows, dotsY, tip}
function lineChart(el, o) {
  const W = el.clientWidth || 320, H = 220, m = { t: 10, r: 12, b: 28, l: 44 };
  el.replaceChildren();
  const svg = d3.select(el).append('svg').attr('viewBox', `0 0 ${W} ${H}`).attr('role', 'img').attr('aria-label', o.label);
  const xs = d3.scaleLinear().domain(d3.extent(o.rows, o.x)).range([m.l, W - m.r]);
  const yv = o.dotsRows ? o.rows.map(o.y).concat(o.dotsRows.map(o.dotsY)) : o.rows.map(o.y);
  const ys = d3.scaleLinear().domain(o.yDomain || d3.extent(yv.filter((v) => v != null))).nice().range([H - m.b, m.t]);
  svg.append('g').attr('class', 'grid').attr('transform', `translate(${m.l},0)`).call(d3.axisLeft(ys).ticks(4).tickSize(-(W - m.l - m.r)).tickFormat(o.yFmt)).call((g) => g.select('.domain').remove());
  svg.append('g').attr('class', 'axis').attr('transform', `translate(0,${H - m.b})`).call(d3.axisBottom(xs).ticks(Math.max(2, Math.floor(W / 80))).tickFormat(d3.format('d')));
  if (o.refX != null) {
    svg.append('line').attr('x1', xs(o.refX)).attr('x2', xs(o.refX)).attr('y1', m.t).attr('y2', H - m.b).style('stroke', 'var(--cds-chart-reference)').attr('stroke-dasharray', '4 3');
    svg.append('text').attr('x', xs(o.refX) + 4).attr('y', m.t + 10).text('v6');
  }
  if (o.dotsRows) svg.append('g').selectAll('circle').data(o.dotsRows).join('circle').attr('cx', (d) => xs(o.x(d))).attr('cy', (d) => ys(o.dotsY(d))).attr('r', 2.2).style('fill', 'var(--cds-chart-muted)');
  svg.append('path').datum(o.rows.filter((d) => o.y(d) != null)).attr('fill', 'none').style('stroke', o.color).attr('stroke-width', 2)
    .attr('d', d3.line().x((d) => xs(o.x(d))).y((d) => ys(o.y(d))));
  const last = o.rows[o.rows.length - 1];
  if (last && o.y(last) != null) svg.append('circle').attr('cx', xs(o.x(last))).attr('cy', ys(o.y(last))).attr('r', 4).style('fill', o.color);
  const tip = d3.select(el).append('div').attr('class', 'rl-tip').attr('hidden', true);
  const dot = svg.append('circle').attr('r', 4).style('fill', o.color).attr('visibility', 'hidden');
  svg.append('rect').attr('x', m.l).attr('y', m.t).attr('width', W - m.l - m.r).attr('height', H - m.t - m.b).attr('fill', 'transparent')
    .on('pointermove', (ev) => {
      const [px] = d3.pointer(ev);
      const xv = xs.invert(px), i = d3.bisector(o.x).center(o.rows, xv), d = o.rows[i];
      if (!d || o.y(d) == null) return;
      dot.attr('cx', xs(o.x(d))).attr('cy', ys(o.y(d))).attr('visibility', 'visible');
      const tx = Math.min(Math.max(xs(o.x(d)) + 10, 0), W - 150);
      tip.attr('hidden', null).style('left', `${tx}px`).style('top', `${Math.max(ys(o.y(d)) - 40, 0)}px`).text(o.tip(d));
    })
    .on('pointerleave', () => { tip.attr('hidden', true); dot.attr('visibility', 'hidden'); });
}

dash.draw('c-success', (el) => {
  const r = dash.data('rolling');
  if (r.status === 'error') return failed(el, '기록을 불러오지 못했습니다');
  if (r.status !== 'ok' || !r.data.length) return;
  const v6 = r.data.find((d) => d.version === 'v6');
  lineChart(el, { rows: r.data, x: (d) => d.n, y: (d) => d.success20, yDomain: [0, 1], yFmt: d3.format('.0%'), color: dash.colors[0],
    refX: v6 ? v6.n : null, label: '최근 20 에포크 다 담은 비율 추이', tip: (d) => `${d.n} 에포크 · ${d.version} · 다 담음 ${d3.format('.0%')(d.success20)}` });
});

dash.draw('c-reward', (el) => {
  const r = dash.data('rolling'), l = dash.data('learned');
  if (r.status === 'error' || l.status === 'error') return failed(el, '기록을 불러오지 못했습니다');
  if (r.status !== 'ok' || l.status !== 'ok' || !r.data.length) return;
  const v6 = r.data.find((d) => d.version === 'v6');
  lineChart(el, { rows: r.data, x: (d) => d.n, y: (d) => d.reward20, yFmt: d3.format('d'), color: dash.colors[0], refX: v6 ? v6.n : null,
    dotsRows: l.data, dotsY: (d) => d.reward, label: '에포크 점수와 최근 20 에포크 평균', tip: (d) => `${d.n} 에포크 · 평균 ${fmt1(d.reward20)}` });
});

function updChart(field, label, yFmt) {
  return (el) => {
    const u = dash.data('updates');
    if (u.status === 'error') return failed(el, '갱신 기록을 불러오지 못했습니다');
    if (u.status !== 'ok' || !u.data.length) return;
    const rows = u.data.map((d) => ({ k: +d.k, v: num(d[field]), version: d.version, time: d.time }));
    const v6 = rows.find((d) => d.version === 'v6');
    lineChart(el, { rows, x: (d) => d.k, y: (d) => d.v, yFmt, color: dash.colors[0], refX: v6 ? v6.k : null, label,
      tip: (d) => `갱신 ${d.k} · ${d.time.slice(5, 16)} · ${d3.format('.2f')(d.v)}` });
  };
}
dash.draw('c-value', updChart('value_loss', '갱신마다 가치망 오차', d3.format('.0f')));
dash.draw('c-entropy', updChart('entropy', '갱신마다 엔트로피', d3.format('.1f')));

dash.draw('c-products', (el) => {
  const p = dash.data('products');
  if (p.status === 'error') return failed(el, '상품 기록을 불러오지 못했습니다');
  if (p.status !== 'ok' || !p.data.length) return;
  const prods = [...new Set(p.data.map((d) => d.product))], vers = ['v4', 'v6'];
  const W = el.clientWidth || 320, rowH = 46, m = { t: 4, r: 48, b: 22, l: 64 }, H = m.t + m.b + prods.length * rowH;
  el.replaceChildren();
  const svg = d3.select(el).append('svg').attr('viewBox', `0 0 ${W} ${H}`).attr('role', 'img').attr('aria-label', '상품별 집기 성공률 v4 와 v6');
  const xs = d3.scaleLinear().domain([0, 100]).range([m.l, W - m.r]);
  const y0 = d3.scaleBand().domain(prods).range([m.t, H - m.b]).padding(0.2), y1 = d3.scaleBand().domain(vers).range([0, y0.bandwidth()]).padding(0.1);
  svg.append('g').attr('class', 'grid').attr('transform', `translate(0,${H - m.b})`).call(d3.axisBottom(xs).ticks(4).tickSize(-(H - m.t - m.b)).tickFormat((v) => v + '%')).call((g) => g.select('.domain').remove());
  svg.append('g').attr('class', 'axis').attr('transform', `translate(${m.l},0)`).call(d3.axisLeft(y0).tickSize(0)).call((g) => g.select('.domain').remove());
  const tip = d3.select(el).append('div').attr('class', 'rl-tip').attr('hidden', true);
  const rows = p.data.map((d) => ({ ...d, pct: +d.success_pct, tries: +d.tries, fails: +d.fails }));
  svg.append('g').selectAll('rect').data(rows).join('rect')
    .attr('x', m.l).attr('y', (d) => y0(d.product) + y1(d.version)).attr('height', y1.bandwidth()).attr('width', (d) => xs(d.pct) - m.l)
    .attr('rx', 2).style('fill', (d) => dash.colors[vers.indexOf(d.version)])
    .on('pointermove', (ev, d) => { const [px, py] = d3.pointer(ev, el); tip.attr('hidden', null).style('left', `${Math.min(px + 10, W - 170)}px`).style('top', `${py - 30}px`).text(`${d.product} ${d.version} · ${d.pct}% (${d.tries - d.fails}/${d.tries})`); })
    .on('pointerleave', () => tip.attr('hidden', true));
  svg.append('g').selectAll('text.v').data(rows).join('text').attr('x', (d) => xs(d.pct) + 4).attr('y', (d) => y0(d.product) + y1(d.version) + y1.bandwidth() / 2 + 4).text((d) => d.pct + '%');
});

dash.draw('c-waste', (el) => {
  const w = dash.data('wasted');
  if (w.status === 'error') return failed(el, '기록을 불러오지 못했습니다');
  if (w.status !== 'ok') return;
  if (!w.data.length) return failed(el, 'v6 구간에 버려진 시도가 없습니다');
  const W = el.clientWidth || 320, rowH = 26, m = { t: 4, r: 36, b: 22, l: 150 }, H = m.t + m.b + w.data.length * rowH;
  el.replaceChildren();
  const svg = d3.select(el).append('svg').attr('viewBox', `0 0 ${W} ${H}`).attr('role', 'img').attr('aria-label', 'v6 점수에 안 들어간 시도의 끝난 이유별 횟수');
  const xs = d3.scaleLinear().domain([0, d3.max(w.data, (d) => d.count)]).nice().range([m.l, W - m.r]);
  const ys = d3.scaleBand().domain(w.data.map((d) => d.end)).range([m.t, H - m.b]).padding(0.25);
  svg.append('g').attr('class', 'axis').attr('transform', `translate(${m.l},0)`).call(d3.axisLeft(ys).tickSize(0)).call((g) => g.select('.domain').remove());
  svg.append('g').selectAll('rect').data(w.data).join('rect').attr('x', m.l).attr('y', (d) => ys(d.end)).attr('height', ys.bandwidth())
    .attr('width', (d) => xs(d.count) - m.l).attr('rx', 2).style('fill', dash.colors[0]);
  svg.append('g').selectAll('text.v').data(w.data).join('text').attr('x', (d) => xs(d.count) + 4).attr('y', (d) => ys(d.end) + ys.bandwidth() / 2 + 4).text((d) => d.count);
});

dash.draw('t-evals', (tb) => {
  const e = dash.data('evals');
  tb.replaceChildren();
  if (e.status === 'error') { const tr = tb.insertRow(); const td = tr.insertCell(); td.colSpan = 6; td.textContent = '평가 기록을 불러오지 못했습니다'; return; }
  if (e.status !== 'ok') return;
  for (const r of e.data) {
    const tr = tb.insertRow();
    [r.label, r.time.slice(5, 16), r.faults, r.epochs, r.mean_reward, r.all_loaded_pct].forEach((v, i) => {
      const td = tr.insertCell(); td.textContent = v; if (i >= 3) td.className = 'num';
    });
  }
});

dash.draw('exported', (el) => { const p = dash.data('progress'); el.textContent = p.status === 'ok' && p.data[0] ? p.data[0].exported_at : '—'; });
dash.draw('machine', (el) => { const p = dash.data('progress'); el.textContent = p.status === 'ok' && p.data[0] ? p.data[0].machine : '—'; });
</script>
</body></html>
"""

if __name__ == "__main__":
    main()

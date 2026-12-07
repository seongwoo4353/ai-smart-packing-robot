// 구조 화면: 구현 구조(IMPL) + 세부 흐름도(SUB) 그리기 · 지금 동작 칸 빛내기 · 가상 데모 (2026-12-01)
// 그리기(render · el)는 diagram.js, 데이터(IMPL · SUB)는 structure_data.js — 둘 다 설계 문서 복사본
'use strict';
const $ = s => document.querySelector(s);
const reduceMotion = matchMedia('(prefers-reduced-motion: reduce)').matches;
const PAST_MS = 2000;                 // 방금 지나간 칸은 2초 동안 옅게

// 칸 → 열 세부 흐름도 (설계 3-1 표). 그 밖은 IMPL 칸의 open 값
const OPEN = {
  obsn: ['sense', 'perc', 'wm'], cworld: ['perc', 'wm'], cams: ['sense'],
  orchn: ['orch'], corch: ['orch'], llm: ['orch'],
  cplan: ['plan', 'packing'], motn: ['mot'], cmot: ['mot'],
};
window.OPEN_SUB = OPEN;               // diagram.js 가 '세부 있음' 테두리를 그릴 때 봄
const SUB_NAME = {sense: '① 센서', perc: '② 인식 · 추적', wm: '③ 세계 모델', plan: '④ 계획', packing: '④ 적재 알고리즘',
  mot: '⑤ 동작', orch: 'LLM 오케스트라'};
const STAGE_NAME = {scan: '훑기', match: '짝짓기', plan: '계획', confirm: '확인', skill: '스킬 실행', measure: '놓은 자리 재기',
  event: '사건', decision: '판단', plan_version: '새 계획', done: '끝', ros: '실물 토픽'};
const BY = {code: '코드 규칙', llm: 'LLM', fallback: '안전 기본값'};

let LAST = null;                      // 마지막 struct
let LAST_SKILL = null;
let SUB_KEYS = [], SUB_KEY = null, SUB_FROM = null;
const timers = new WeakMap();
const clock = t => new Date(t * 1000).toLocaleTimeString('en-GB', {hour12: false});

// ───────────────────────────── 빛내기
function glow(host, ids) {
  const on = new Set(ids || []);
  host.querySelectorAll('.v2-node').forEach(g => {
    const now = on.has(g.dataset.id);
    if (now) {
      clearTimeout(timers.get(g));
      g.classList.remove('past');
      g.classList.add('now');
    } else if (g.classList.contains('now')) {
      g.classList.remove('now');
      g.classList.add('past');
      timers.set(g, setTimeout(() => g.classList.remove('past'), PAST_MS));
    }
  });
  host.querySelectorAll('path.v2-e').forEach(p => p.classList.toggle('now', on.has(p.dataset.f) && on.has(p.dataset.t)));
}

// ───────────────────────────── 세부 흐름도
function toast(msg) {
  const t = $('#toast');
  t.textContent = msg;
  t.hidden = false;
  clearTimeout(toast.t);
  toast.t = setTimeout(() => { t.hidden = true; }, 2200);
}
function subKeysFor(id) {
  if (OPEN[id]) return OPEN[id];
  const n = IMPL.nodes.find(x => x.id === id);
  return n && n.open && SUB[n.open] ? [n.open] : [];
}
function openSub(id, key) {
  const keys = subKeysFor(id);
  if (!keys.length) {
    const n = IMPL.nodes.find(x => x.id === id);
    toast(`${n ? n.label.replace(/\n/g, ' ') : id}: 세부 흐름도 없음`);
    return;
  }
  SUB_KEYS = keys;
  SUB_FROM = id;
  showSub(key && keys.includes(key) ? key : keys[0]);
  const card = $('#sub-card');
  card.hidden = false;
  history.replaceState(null, '', `?${new URLSearchParams({...Object.fromEntries(new URLSearchParams(location.search)), open: id})}${location.hash}`);
  if (!reduceMotion) card.scrollIntoView({behavior: 'smooth', block: 'nearest'});
}
function showSub(key) {
  if (!SUB_KEYS.includes(key)) SUB_KEYS = [...SUB_KEYS, key];       // 세부 칸이 다른 세부 흐름도를 엶 (계획 → 적재)
  SUB_KEY = key;
  const tabs = $('#sub-tabs');
  tabs.replaceChildren(...SUB_KEYS.map(k => {
    const b = document.createElement('button');
    b.setAttribute('role', 'tab');
    b.setAttribute('aria-selected', k === key);
    b.dataset.key = k;
    b.textContent = SUB_NAME[k] || SUB[k].title;
    b.addEventListener('click', () => showSub(k));
    return b;
  }));
  $('#sub-h').textContent = SUB[key].title;
  render(SUB[key], $('#sub'), n => {
    if (n.open && SUB[n.open] && n.open !== key) showSub(n.open);
  });
  markTabs();
  glow($('#sub'), LAST && LAST.sub ? LAST.sub[key] : []);
}
function markTabs() {
  $('#sub-tabs').querySelectorAll('button').forEach(b => {
    b.classList.toggle('live', !!(LAST && LAST.sub && (LAST.sub[b.dataset.key] || []).length));
  });
}
function closeSub() {
  $('#sub-card').hidden = true;
  SUB_KEY = null;
  const q = new URLSearchParams(location.search);
  q.delete('open');
  history.replaceState(null, '', (q.toString() ? '?' + q : location.pathname) + location.hash);
}

// ───────────────────────────── 지금 하는 일 · 기록
function onStruct(ev, log = true) {
  LAST = ev;
  glow($('#impl'), ev.impl);
  if (SUB_KEY) glow($('#sub'), (ev.sub || {})[SUB_KEY] || []);
  markTabs();
  $('#now-stage').textContent = STAGE_NAME[ev.stage] || ev.stage || '';
  $('#now-text').textContent = ev.text || '';
  const vals = [];
  if (ev.item) vals.push(['물건', ev.item]);
  if (ev.by) vals.push(['판단', BY[ev.by] || ev.by]);
  if (typeof ev.t === 'number') vals.push(['가상 시각', ev.t.toFixed(1) + ' s']);
  $('#now-vals').replaceChildren(...vals.flatMap(([k, v]) => {
    const dt = document.createElement('dt'), dd = document.createElement('dd');
    dt.textContent = k; dd.textContent = v;
    return [dt, dd];
  }));
  const skill = ev.stage === 'skill' ? `${ev.kind}|${ev.item || ''}` : null;
  if (log && ev.stage !== 'done' && (ev.stage !== 'skill' || skill !== LAST_SKILL)) {   // 끝은 order_done 이 한 줄 씀       // 스킬은 시작할 때 한 줄만 (구간마다 쓰면 너무 많음)
    const txt = ev.stage === 'skill' ? ev.text.replace(/ · [^·]*$/, ' 시작') : ev.text;
    logLine(ev.ts, txt, ev.stage === 'event' ? 'warn' : ev.stage === 'done' ? 'end' : '');
  }
  if (ev.stage === 'skill') LAST_SKILL = skill;
}
function logLine(ts, text, cls = '') {
  const ol = $('#log');
  const li = document.createElement('li');
  if (cls) li.className = cls;
  const b = document.createElement('time');
  b.textContent = clock(ts || Date.now() / 1000);
  li.append(b, ' ', text);
  ol.prepend(li);
  while (ol.children.length > 200) ol.lastElementChild.remove();
}
function onResidual(ev) {
  const d = ev.data || {};
  if (d.found === false) { logLine(ev.ts, `${d.item || ''} 놓은 물건을 상자 안에서 못 찾음`, 'warn'); return; }
  const how = d.within ? '허용치 안' : '허용치 밖';
  const dxy = d.dxy_mm ?? Math.hypot(+d.dx || 0, +d.dy || 0);          // 지휘 기록은 dx · dy (mm)
  logLine(ev.ts, `${d.item || ''} 놓기 잔차 ${dxy.toFixed(1)} mm (허용 ${(+d.tol_xy || 0).toFixed(1)}) · ${how}`, d.within ? 'ok' : 'warn');
}
function onDone(ev) {
  const d = ev.data || {};
  const st = d.stage_s || {};
  logLine(ev.ts, `주문 ${d.success ? '완료' : '멈춤 (' + d.reason + ')'} · ${(+d.t || 0).toFixed(1)} s (훑기 ${st.scan} · 계획 ${st.plan} · 집고 놓기 ${st.pick_place} · 고치기 ${st.fix})`, d.success ? 'end' : 'warn');
}

// ───────────────────────────── 데모
async function post(url, body = {}) {
  const r = await fetch(url, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)});
  const j = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(j.detail || `요청 실패 (${r.status})`);
  return j;
}
function setRunning(on) {
  $('#demo-start').disabled = on;
  $('#demo-stop').disabled = !on;
  $('#demo-case').disabled = on;
}
async function buildDemo(allowed) {
  $('#demo').hidden = !allowed;
  $('#real-note').hidden = allowed;
  if (!allowed) return;
  const j = await (await fetch('api/demo_cases')).json();
  $('#demo-case').replaceChildren(...j.cases.map(c => Object.assign(document.createElement('option'), {value: c.key, textContent: c.name})));
  const speed = $('#demo-speed');
  const show = () => { $('#demo-speed-out').textContent = (+speed.value).toFixed(1).replace(/\.0$/, '') + '×'; };
  show();
  speed.addEventListener('input', () => { show(); post('api/sim/speed', {speed: +speed.value}).catch(() => {}); });
  $('#demo-start').addEventListener('click', async () => {
    try {
      const r = await post('api/sim/start', {case: $('#demo-case').value, speed: +speed.value});
      $('#log').replaceChildren();
      $('#demo-hint').textContent = `${r.name} — 시작했습니다.`;
      setRunning(true);
    } catch (e) { $('#demo-hint').textContent = e.message; }
  });
  $('#demo-stop').addEventListener('click', () => post('api/sim/stop').catch(() => {}));
}

// ───────────────────────────── 연결
function connect() {
  const es = new EventSource('api/events');
  es.onopen = () => { $('#conn').className = 'conn on'; $('#conn span').textContent = '연결됨'; };
  es.onerror = () => { $('#conn').className = 'conn off'; $('#conn span').textContent = '끊김 · 다시 연결 중'; };
  es.addEventListener('snapshot', m => {
    const s = JSON.parse(m.data);
    setRunning(!!(s.context || {}).demo);          // 'running' 은 실물 피드도 씀 → 데모는 'demo'
    if (s.struct) onStruct(s.struct, false);
  });
  es.onmessage = m => {
    const ev = JSON.parse(m.data);
    if (ev.type === 'struct') onStruct(ev);
    else if (ev.type === 'residual') onResidual(ev);
    else if (ev.type === 'order_done') onDone(ev);
    else if (ev.type === 'context') { if ('demo' in (ev.data || {})) setRunning(!!ev.data.demo); }
    else if (ev.type === 'log' && ev.node === 'alert') logLine(ev.ts, '알림: ' + ((ev.data || {}).text || JSON.stringify(ev.data)), 'warn');
  };
}

// ───────────────────────────── 시작
(async function main() {
  if (new URLSearchParams(location.search).has('embed')) document.body.classList.add('embed');
  render(IMPL, $('#impl'), n => openSub(n.id));
  $('#sub-close').addEventListener('click', closeSub);
  let st = {};
  try { st = await (await fetch('api/state')).json(); } catch (e) { st = {}; }
  await buildDemo(!!st.allow_demo).catch(e => console.warn('데모', e));
  if (st.struct) onStruct(st.struct, false);
  const open = new URLSearchParams(location.search).get('open');
  if (open) openSub(open);
  connect();
})();

/* 2026-12-01 주석 처리: 구조 화면 개편, 다시 쓰려면 이 주석을 푼다
   (조정 값 · 최적점 찾기 화면. 서버 API /api/params · /api/tune 은 그대로 있음. 풀 때 index.html 의 주석 · style.css 의 주석도 같이 푼다)

// 흐름도 그리기 · 지금 노드 빛내기 · 엣지 따라 빛 알갱이 · 개발자 화면 (조정 값 → DB)
'use strict';
const $ = s => document.querySelector(s);
const NS = 'http://www.w3.org/2000/svg';
const reduceMotion = matchMedia('(prefers-reduced-motion: reduce)').matches;

const LABEL = {
  mode: '보는 방식', rate_hz: '주기 (Hz)', why: '자주 보는 이유', d_mm: '남은 거리 (mm)', v: '속도 (mm/s)',
  side_mm: '옆 오차 (mm)', phase: '단계', z: '높이 (mm)', status: '물건 상태', blobs: '침입 덩어리',
  action: '고른 행동', by: '판단', waited_s: '기다린 시간 (s)', shift_mm: '밀린 거리 (mm)',
  residual_drop: '잔차 감소율', found: '윗면 찾음', attempt: '시도', changed: '바뀐 비율', ok: '결과',
  reason: '이유', item: '물건', of: '전체', fault: '넣은 고장', t_sim: '가상 시각 (s)', result: '결과',
  frames: '손목 본 횟수', box: '상자', items: '물건 수', left: '남은 물건',
};
const WORD = {
  OPEN: '가끔 (구간 끝에서만)', CLOSED: '자주', FIXED: '고정 주기', APPROACH: '내려가며 맞춤', HOLD: '옆 오차 맞추는 중',
  COMMIT: '마지막 구간 (옆 고정)', ARRIVED: '도착', ok: '그대로', moved: '밀림', gone: '없어짐', unseen: '안 보임',
  code: '코드 규칙', llm: 'AI', fallback: '안전 기본값', true: '예', false: '아니오', missed: '헛집기',
  target_gone: '물건 없음', changed_during_commit: '마지막 구간에서 바뀜', wait: '기다림',
  update_target: '목표 고침', reobserve_region: '그 자리 다시 인식', skip_item: '건너뜀', ask_human: '사람에게 물음',
};
const FAULT = { random: '무작위', none: '고장 없음', push: '옆에서 밂', remove: '치움', hand: '손 들어옴',
  late_push: '마지막 구간에서 밂' };
const SKIP_VALS = new Set(['item', 'of', 'results', 'fault']);

let FLOW = null;
const NODE = {}, EDGE = {};
let cur = null, ctx = {}, dots = 0;

const fmt = v => {
  if (v === null || v === undefined) return '—';
  if (typeof v === 'boolean') return WORD[v];
  if (typeof v === 'number') return Number.isInteger(v) ? String(v) : v.toFixed(Math.abs(v) < 1 ? 2 : 1);
  return WORD[v] ?? String(v);
};
const el = (tag, attrs = {}, parent) => {
  const e = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (parent) parent.appendChild(e);
  return e;
};
const partColor = p => getComputedStyle(document.documentElement).getPropertyValue('--' + p).trim();
const clock = t => new Date(t * 1000).toLocaleTimeString('en-GB', { hour12: false });   // 19:15:03

// ───────────────────────────── 흐름도
async function buildFlow() {
  FLOW = await (await fetch('api/flow')).json();
  const svg = $('#flow');
  const [x0, y0, w, h] = FLOW.viewBox;
  svg.setAttribute('viewBox', `${x0} ${y0} ${w} ${h}`);
  const defs = el('defs', {}, svg);
  const mk = el('marker', { id: 'ah', viewBox: '0 0 10 10', refX: 9, refY: 5, markerWidth: 7, markerHeight: 7,
    orient: 'auto-start-reverse' }, defs);
  el('path', { d: 'M0,0 L10,5 L0,10 z', fill: '#5a6674' }, mk);
  [['주문 흐름', 40], ['마지막 몇 cm 감시', 345], ['물건 하나 집기 (계속 반복)', 590], ['생긴 일 → 대처', 915]]
    .forEach(([t, x]) => { el('text', { x, y: 16, class: 'colhead' }, svg).textContent = t; });
  const root = el('g', { transform: `translate(0,${FLOW.offsetY})` }, svg);
  const gEdges = el('g', {}, root), gConn = el('g', {}, root), gNodes = el('g', {}, root);
  FLOW.dotLayer = el('g', {}, root);

  for (const [id, s] of Object.entries(FLOW.segments)) {
    const p = el('path', { d: s.d, class: 'edge' + (s.dashed ? ' dash' : ''), 'data-seg': id }, gEdges);
    if (s.arrow) p.setAttribute('marker-end', 'url(#ah)');
    s.el = p;
    if (s.label) {
      const pt = p.getPointAtLength(Math.min(12, p.getTotalLength() / 2));
      el('text', { x: pt.x + 5, y: pt.y - 4, class: 'elabel' }, gEdges).textContent = s.label;
    }
  }
  for (const c of FLOW.connectors) {
    const g = el('g', { class: 'conn-c' }, gConn);
    el('circle', { cx: c.x, cy: c.y, r: 11 }, g);
    el('text', { x: c.x, y: c.y + 4, 'text-anchor': 'middle' }, g).textContent = c.label;
  }
  for (const n of FLOW.nodes) {
    const g = el('g', { class: 'node', 'data-id': n.id, tabindex: 0, role: 'button',
      'aria-label': `${n.title}: 입력 · 하는 일 · 출력 보기` }, gNodes);
    g.style.setProperty('--c', partColor(n.part));
    if (n.shape === 'diamond') {
      const cx = n.x + n.w / 2, cy = n.y + n.h / 2;
      el('polygon', { class: 'shape', points: `${cx},${n.y} ${n.x + n.w},${cy} ${cx},${n.y + n.h} ${n.x},${cy}` }, g);
      el('text', { x: cx, y: cy + (n.body.length ? -1 : 5), 'text-anchor': 'middle', class: 't' }, g).textContent = n.title;
      n.body.forEach((b, i) => { el('text', { x: cx, y: cy + 15 + i * 14, 'text-anchor': 'middle', class: 'b' }, g).textContent = b; });
    } else {
      el('rect', { class: 'shape', x: n.x, y: n.y, width: n.w, height: n.h, rx: n.shape === 'pill' ? n.h / 2 : 10 }, g);
      if (n.shape === 'pill') {
        el('text', { x: n.x + n.w / 2, y: n.y + n.h / 2 + 5, 'text-anchor': 'middle', class: 't' }, g).textContent = n.title;
      } else {
        el('text', { x: n.x + 14, y: n.y + 21, class: 't' }, g).textContent = n.title;
        n.body.forEach((b, i) => { el('text', { x: n.x + 14, y: n.y + 40 + i * 17, class: 'b' }, g).textContent = b; });
      }
    }
    g.addEventListener('click', () => showIO(n.id));
    g.addEventListener('keydown', e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); showIO(n.id); } });
    NODE[n.id] = { ...n, el: g };
  }
  for (const e of FLOW.edges) EDGE[e.from + '>' + e.to] = e;
  $('#legend').replaceChildren(...Object.entries(FLOW.parts).map(([k, p]) => {
    const li = document.createElement('li');
    li.innerHTML = `<i style="background:${partColor(k)}"></i>`;
    li.append(p.name);
    return li;
  }), Object.assign(document.createElement('li'), { textContent: 'A = 얼마나 자주 볼지 정하기로 · C = ④ 다음 물건으로' }));
}

function showIO(id) {
  const n = NODE[id]; if (!n) return;
  document.querySelectorAll('.node.sel').forEach(x => x.classList.remove('sel'));
  n.el.classList.add('sel');
  const io = $('#io');
  io.hidden = false;
  io.style.setProperty('--c', partColor(n.part));
  $('#io-title').textContent = n.title;
  const fill = (ul, xs) => ul.replaceChildren(...xs.map(x => Object.assign(document.createElement('li'), { textContent: x })));
  fill($('#io-in'), n.io.in);
  $('#io-fn').textContent = n.io.fn;
  fill($('#io-out'), n.io.out);
  $('#io-code').textContent = n.io.code ? '코드: ' + n.io.code : '';
}

function activate(id, data, animate = true) {
  const n = NODE[id];
  if (!n) return;
  if (cur && cur !== id && NODE[cur]) {
    const p = NODE[cur];
    p.el.classList.remove('on');
    p.el.classList.add('trail');
    clearTimeout(p.tt);
    p.tt = setTimeout(() => p.el.classList.remove('trail'), 1500);
    if (animate) flowAlong(cur, id);
  }
  n.el.classList.remove('trail');
  n.el.classList.add('on');
  cur = id;
  showNow(n, data || {});
}

function flowAlong(a, b) {
  const e = EDGE[a + '>' + b];
  if (!e) return;
  const color = partColor(NODE[b].part);
  const segs = e.segs.map(s => FLOW.segments[s].el);
  segs.forEach(p => {
    p.style.setProperty('--c', color);
    p.classList.add('lit');
    clearTimeout(p._t);
    p._t = setTimeout(() => p.classList.remove('lit'), 700);
  });
  if (reduceMotion || dots > 48) return;
  const lens = segs.map(p => p.getTotalLength());
  const total = lens.reduce((x, y) => x + y, 0);
  const dur = Math.max(220, Math.min(900, total / 0.75));
  const comet = [3.4, 2.4, 1.6].map((r, i) => {
    const c = el('circle', { r, class: 'dot', fill: color, opacity: 1 - i * 0.3 }, FLOW.dotLayer);
    c.style.setProperty('--c', color);
    return c;
  });
  dots += 1;
  const t0 = performance.now();
  const at = d => {
    d = Math.max(0, Math.min(total, d));
    let k = 0;
    while (k < lens.length - 1 && d > lens[k]) { d -= lens[k]; k += 1; }
    return segs[k].getPointAtLength(d);
  };
  const step = now => {
    const u = Math.min(1, (now - t0) / dur);
    const ease = 1 - Math.pow(1 - u, 2);
    comet.forEach((c, i) => { const p = at(ease * total - i * 7); c.setAttribute('cx', p.x); c.setAttribute('cy', p.y); });
    if (u < 1) requestAnimationFrame(step);
    else { comet.forEach(c => c.remove()); dots -= 1; }
  };
  requestAnimationFrame(step);
}

function showNow(n, data) {
  const now = $('.now');
  now.style.setProperty('--c', partColor(n.part));
  $('#now-part').textContent = FLOW.parts[n.part].name;
  $('#now-title').textContent = n.title;
  const it = ctx.item && ctx.running ? `물건 ${ctx.item} / ${ctx.items}` : '';
  const fl = ctx.fault && ctx.item ? ` · 넣은 고장: ${FAULT[ctx.fault] ?? ctx.fault}` : '';
  $('#now-item').textContent = (it + fl) || (ctx.running ? '주문 준비' : '');
  const dl = $('#now-vals');
  dl.replaceChildren();
  for (const [k, v] of Object.entries(data)) {
    if (SKIP_VALS.has(k) || v === null || v === '' || (k === 'why' && !v)) continue;
    dl.append(Object.assign(document.createElement('dt'), { textContent: LABEL[k] ?? k }),
      Object.assign(document.createElement('dd'), { textContent: fmt(v) }));
  }
}

function logLine(ev) {
  const ol = $('#log');
  const li = document.createElement('li');
  const node = NODE[ev.node];
  const d = ev.data || {};
  let title, rest = '';
  if (ev.node === 'fault') { title = '고장 넣음'; rest = `${FAULT[d.kind] ?? d.kind} (${d.what})`; li.style.setProperty('--c', partColor('orch')); }
  else {
    title = node ? node.title : ev.node;
    if (node) li.style.setProperty('--c', partColor(node.part));
    const keys = ['action', 'by', 'result', 'reason', 'status', 'shift_mm', 'fault', 'box', 'frames'];
    rest = keys.filter(k => d[k] !== undefined && d[k] !== null).map(k => `${LABEL[k]} ${fmt(d[k])}`).join(', ');
    if (ev.node === 'done' && d.results) rest = d.results.map(r => `${r.item}: ${fmt(r.reason)}`).join(' · ');
  }
  li.innerHTML = '<time></time><div><b></b> <span></span></div>';
  li.querySelector('time').textContent = clock(ev.wall).slice(0, 8);
  li.querySelector('b').textContent = title;
  li.querySelector('span').textContent = rest;
  ol.prepend(li);
  while (ol.children.length > 80) ol.lastChild.remove();
}

// ───────────────────────────── 데모 조작
function buildFaults() {
  const n = +$('#demo-items').value, box = $('#demo-faults');
  const old = [...box.querySelectorAll('select')].map(s => s.value);
  box.replaceChildren();
  for (let i = 0; i < n; i++) {
    const lab = Object.assign(document.createElement('label'), { textContent: `물건 ${i + 1}`, htmlFor: `f${i}` });
    const sel = Object.assign(document.createElement('select'), { id: `f${i}` });
    for (const [k, v] of Object.entries(FAULT)) sel.append(new Option(v, k));
    sel.value = old[i] ?? 'random';
    box.append(lab, sel);
  }
}
async function post(url, body = {}, dev = false) {
  const headers = { 'Content-Type': 'application/json' };
  if (dev) headers['X-Dev-Pin'] = $('#pin').value;
  const r = await fetch(url, { method: 'POST', headers, body: JSON.stringify(body) });
  const j = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(j.detail || `요청 실패 (${r.status})`);
  return j;
}
function setRunning(on) {
  $('#demo-start').disabled = on;
  $('#demo-stop').disabled = !on;
}

// ───────────────────────────── 연결
function connect() {
  const es = new EventSource('api/events');
  es.onopen = () => { $('#conn').className = 'conn on'; $('#conn span').textContent = '연결됨'; };
  es.onerror = () => { $('#conn').className = 'conn off'; $('#conn span').textContent = '끊김 · 다시 연결 중'; };
  es.addEventListener('snapshot', m => {
    const s = JSON.parse(m.data);
    ctx = s.context || {};
    setRunning(!!ctx.running);
    if (s.node) activate(s.node, s.data, false);
  });
  es.onmessage = m => {
    const ev = JSON.parse(m.data);
    if (ev.type === 'node') activate(ev.node, ev.data);
    else if (ev.type === 'log') logLine(ev);
    else if (ev.type === 'context') { Object.assign(ctx, ev.data); setRunning(!!ctx.running); }
    else if (ev.type === 'tune') onTune(ev);
    else if (ev.type === 'decision' && window.onDecision) window.onDecision(ev);
  };
}

// ───────────────────────────── 개발자 화면
const GROUP_NOTE = {
  tune: '최적점 찾기가 움직이는 값입니다. 잠그면 튜너가 건드리지 않습니다.',
  target: '실행 결과를 보고 사람이 정하는 기준입니다. 튜너는 이 기준을 지키는 값만 받아들입니다.',
  weight: '목적 = 손목 본 횟수 + 가중치 × (시간 · AI 호출 · 다시 인식). 작을수록 좋습니다.',
  safety: '제안값보다 엄하게만 바꿀 수 있습니다. 헛집기 0 · 충돌 0 은 바꿀 수 없습니다.',
  measured: '자가 측정이 채웁니다. 여기서는 보기만 합니다.',
  fixed: '작업대 평면도 홈 18개로 정한 작업 공간입니다. 로봇은 이 밖으로 가지 않습니다.',
};
const KIND_ORDER = ['tune', 'target', 'weight', 'safety', 'measured', 'fixed'];
let PARAMS = {};

async function loadParams() {
  const j = await (await fetch('api/params')).json();
  PARAMS = Object.fromEntries(j.params.map(p => [p.key, p]));
  const where = $('#where');
  where.textContent = j.where.startsWith('JSON') ? `DB 에 연결되지 않아 ${j.where} 에 저장 중입니다. db/.env 의 MONGO_URI 를 확인하세요.` : `저장 위치: ${j.where}`;
  where.classList.toggle('json', j.where.startsWith('JSON'));
  $('#pin-warn').hidden = j.pin_set;
  const groups = $('#groups');
  groups.replaceChildren();
  for (const kind of KIND_ORDER) {
    const rows = j.params.filter(p => p.kind === kind);
    if (!rows.length) continue;
    const sec = document.createElement('section');
    sec.className = 'group';
    sec.innerHTML = `<h3></h3><p class="gnote"></p><table class="params"><thead><tr><th>항목</th><th>값</th><th>단위</th><th>범위</th>${kind === 'tune' ? '<th>잠금</th>' : ''}<th>누가 · 언제</th></tr></thead><tbody></tbody></table>`;
    sec.querySelector('h3').textContent = rows[0].group;
    sec.querySelector('.gnote').textContent = GROUP_NOTE[kind];
    const tb = sec.querySelector('tbody');
    for (const p of rows) {
      const tr = document.createElement('tr');
      tr.dataset.key = p.key;
      const ro = kind === 'measured' || kind === 'fixed' || (kind === 'safety' && !p.stricter);
      const range = kind === 'safety' ? (p.stricter === 'lower' ? `${fmt(p.default)} 이하로만` : p.stricter === 'higher' ? `${fmt(p.default)} 이상으로만` : '고정')
        : (p.lo !== null && p.hi !== null ? `${fmt(p.lo)} ~ ${fmt(p.hi)}` : '');
      const when = p.updated_at ? `${p.source} · ${new Date(p.updated_at * 1000).toLocaleString('ko-KR', { hour12: false })}` : p.source;
      tr.innerHTML = `<td><span class="lbl"></span><span class="errmsg"></span></td><td class="num"></td><td class="ro"></td><td class="range"></td>${kind === 'tune' ? '<td><input type="checkbox" class="lock"></td>' : ''}<td class="src"></td>`;
      tr.querySelector('.lbl').textContent = p.label;
      tr.querySelector('.lbl').title = p.note;
      const td = tr.querySelector('.num');
      if (ro) td.textContent = fmt(p.value);
      else {
        const inp = Object.assign(document.createElement('input'), { type: 'number', step: 'any', value: p.value });
        inp.setAttribute('aria-label', p.label);
        inp.addEventListener('input', () => tr.classList.toggle('changed', +inp.value !== p.value || lockChanged(tr, p)));
        td.append(inp);
      }
      tr.cells[2].textContent = p.unit;
      tr.querySelector('.range').textContent = range;
      tr.querySelector('.src').textContent = when;
      const lock = tr.querySelector('.lock');
      if (lock) {
        lock.checked = p.locked;
        lock.setAttribute('aria-label', `${p.label} 잠금`);
        lock.addEventListener('change', () => {
          const inp = tr.querySelector('.num input');
          tr.classList.toggle('changed', (inp && +inp.value !== p.value) || lockChanged(tr, p));
        });
      }
      tb.append(tr);
    }
    groups.append(sec);
  }
  $('#changes').replaceChildren(...j.changes.map(c => {
    const li = document.createElement('li');
    const name = PARAMS[c.key]?.label ?? c.key;
    li.textContent = `${new Date(c.at * 1000).toLocaleString('ko-KR', { hour12: false })} · ${c.source} (${c.by}) · ${name}: ${fmt(c.from)} → ${fmt(c.to)}${c.locked ? ' · 잠금' : ''}`;
    return li;
  }));
}
const lockChanged = (tr, p) => { const l = tr.querySelector('.lock'); return !!l && l.checked !== p.locked; };

async function saveParams(e) {
  e.preventDefault();
  const updates = {};
  document.querySelectorAll('#groups tr.changed').forEach(tr => {
    const inp = tr.querySelector('.num input'), lock = tr.querySelector('.lock');
    updates[tr.dataset.key] = { value: inp ? +inp.value : PARAMS[tr.dataset.key].value, ...(lock ? { locked: lock.checked } : {}) };
  });
  const msg = $('#save-msg');
  if (!Object.keys(updates).length) { msg.className = ''; msg.textContent = '고친 칸이 없습니다.'; return; }
  document.querySelectorAll('#groups tr.err').forEach(tr => { tr.classList.remove('err'); tr.querySelector('.errmsg').textContent = ''; });
  try {
    const r = await post('api/params', { updates }, true);
    if (r.ok) {
      msg.className = 'ok';
      msg.textContent = `${Object.keys(updates).length}칸을 저장했습니다. 다음 데모 · 최적점 찾기부터 씁니다.`;
      await loadParams();
    } else {
      msg.className = 'bad';
      msg.textContent = '저장하지 않았습니다. 빨간 칸을 고친 뒤 다시 저장하세요.';
      for (const [k, err] of Object.entries(r.errors)) {
        const tr = document.querySelector(`#groups tr[data-key="${CSS.escape(k)}"]`);
        if (tr) { tr.classList.add('err'); tr.querySelector('.errmsg').textContent = err; }
      }
    }
  } catch (err) { msg.className = 'bad'; msg.textContent = err.message; }
}

async function resetParams() {
  const keys = Object.values(PARAMS).filter(p => ['tune', 'target', 'weight', 'safety'].includes(p.kind) && (p.value !== p.default || p.locked)).map(p => p.key);
  const msg = $('#save-msg');
  if (!keys.length) { msg.className = ''; msg.textContent = '이미 모두 제안값입니다.'; return; }
  if (!confirm(`${keys.length}칸을 제안값으로 되돌리고 잠금을 풉니다.`)) return;
  try { await post('api/params/reset', { keys }, true); msg.className = 'ok'; msg.textContent = `${keys.length}칸을 제안값으로 되돌렸습니다.`; await loadParams(); }
  catch (err) { msg.className = 'bad'; msg.textContent = err.message; }
}

const TUNE_PTS = [];
let reloadT = null;
function onTune(ev) {
  const ol = $('#tune-log');
  const d = ev.data || {};
  const li = document.createElement('li');
  li.className = ev.state;
  const b = document.createElement('b');
  const txt = { start: '시작', accept: '받아들임', revert: '되돌림', progress: '진행', end: '끝' }[ev.state] ?? ev.state;
  b.textContent = txt;
  li.append(b, ' ', d.event ? `${d.i}번째 · ${d.event}` : d.i ? `${d.i}번째 에피소드` : '');
  if (ev.state === 'progress') { const last = ol.firstElementChild; if (last?.classList.contains('progress')) last.remove(); }
  ol.prepend(li);
  if (ev.state === 'accept' || ev.state === 'revert') {
    TUNE_PTS.push({ x: d.false_alarm, y: d.frames, ok: d.safe && d.feasible, acc: ev.state === 'accept' });
    drawPareto();
  }
  $('#tune-start').disabled = !['end', '오류'].includes(ev.state);
  if (ev.state === 'accept' || ev.state === 'end') { clearTimeout(reloadT); reloadT = setTimeout(loadParams, 400); }
}
function drawPareto() {
  const svg = $('#pareto');
  const W = 360, H = 240, L = 44, B = 30;
  svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
  svg.replaceChildren();
  const xmax = Math.max(0.1, ...TUNE_PTS.map(p => p.x)), ymax = Math.max(5, ...TUNE_PTS.map(p => p.y)) * 1.1;
  const X = x => L + (x / xmax) * (W - L - 12), Y = y => H - B - (y / ymax) * (H - B - 12);
  el('line', { x1: L, y1: H - B, x2: W - 8, y2: H - B, stroke: '#4a5663' }, svg);
  el('line', { x1: L, y1: 8, x2: L, y2: H - B, stroke: '#4a5663' }, svg);
  el('text', { x: L, y: H - 8 }, svg).textContent = '오경보 0';
  el('text', { x: W - 8, y: H - 8, 'text-anchor': 'end' }, svg).textContent = `${(xmax * 100).toFixed(0)} %`;
  el('text', { x: L - 6, y: 16, 'text-anchor': 'end' }, svg).textContent = ymax.toFixed(0);
  el('text', { x: L - 6, y: H - B, 'text-anchor': 'end' }, svg).textContent = '0';
  el('text', { x: L + 6, y: 18 }, svg).textContent = '손목 본 횟수 (작을수록 가벼움)';
  for (const p of TUNE_PTS) {
    el('circle', { cx: X(p.x), cy: Y(p.y), r: p.acc ? 5 : 3.2, fill: p.ok ? partColor('plan') : partColor('orch'),
      opacity: p.acc ? 1 : 0.55 }, svg);
  }
}

// (옛 loadEnv 중 조정 값 화면 부분)
// ───────────────────────────── 실행 환경
let STATE = {};
async function loadEnv() {
  STATE = await (await fetch('api/state')).json();
  for (const id of STATE.unavailable_nodes || []) {
    const n = NODE[id];
    if (n) { n.el.classList.add('na'); n.el.setAttribute('aria-label', `${n.title}: 이 환경에 없음`); }
  }
  const ros = STATE.source === 'ros';
  $('#demo').hidden = ros;
  $('#real-note').hidden = !ros;
  if (ros) { $('#now-item').textContent = '실물 시스템 신호를 기다립니다.'; }
  const pr = await (await fetch('api/profile')).json();
  const box = $('#profile');
  const sim = pr.name === 'sim';
  box.hidden = sim && !(pr.warnings || []).length;
  $('#profile-title').textContent = sim ? '실행 환경: 가상' : `실행 환경: 실물${pr.moves ? '' : ' (움직이지 않음 · dry_run)'}`;
  $('#profile-warns').replaceChildren(...(pr.warnings || []).map(w => Object.assign(document.createElement('li'), { textContent: w })));
  $('#profile-notes').replaceChildren(...(pr.notes || []).map(n => {
    const tr = document.createElement('tr');
    if (!n.changed) tr.className = 'same';
    tr.innerHTML = '<td></td><td></td><td></td><td class="why"></td>';
    [n.key, fmt(n.seed), fmt(n.value), n.reason].forEach((t, i) => { tr.cells[i].textContent = t; });
    return tr;
  }));
  if (!sim || STATE.source !== 'sim') {
    $('#tune-start').disabled = true;
    $('#tune-start').title = '실물 환경에서는 가상 에피소드로 찾지 않습니다';
    document.querySelector('.tune .hint').textContent = '실물 환경에서는 가상 에피소드로 최적점을 찾지 않습니다 (가상에서 찾은 값이 실물 값을 덮지 않게, 저장소도 따로). 실물 기록으로 찾는 기능은 새 구조 제어(pack_ros)를 연결한 뒤에 켭니다.';
  }
}

*/

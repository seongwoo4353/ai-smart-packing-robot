// plan-agents 에이전트 기록 다시 보기 (2026-12-01 구조 화면 안 두 번째 보기)
// 옛 LLM 지휘 화면(orchestra.js)의 에이전트 부분을 옮김. 하네스 사다리 · 사건 넣어 보기는 옮기지 않음 (구조도 오케스트라 세부 흐름도가 대신)
// 그리기 도구 el · $ 는 diagram.js · app.js 것을 씀
'use strict';
(function () {
  const cssVar = v => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
  const GROUP_VAR = {see: '--world', plan: '--plan', act: '--mot', end: '--keep'};
  const ATOOL = {};
  let ORCH = null, RUN = null, cursor = -1, playing = null, ready = false;

  function drawAgent(A) {
    const svg = $('#agent');
    const [x0, y0, w, h] = A.viewBox;
    svg.setAttribute('viewBox', `${x0} ${y0} ${w} ${h}`);
    svg.replaceChildren();
    const mk = el('marker', {id: 'aah', viewBox: '0 0 10 10', refX: 9, refY: 5, markerWidth: 7, markerHeight: 7, orient: 'auto-start-reverse'}, el('defs', {}, svg));
    el('path', {d: 'M0,0 L10,5 L0,10 z', fill: 'var(--arrow)'}, mk);
    A.gLink = el('g', {}, svg);
    const a = A.agent;
    const ga = el('g', {class: 'anode', id: 'agent-node'}, svg);
    ga.style.setProperty('--c', cssVar('--llm'));
    el('rect', {class: 'shape', x: a.x, y: a.y, width: a.w, height: a.h, rx: 14}, ga);
    el('text', {x: a.x + a.w / 2, y: a.y + 26, 'text-anchor': 'middle', class: 't'}, ga).textContent = a.title;
    a.body.forEach((b, i) => { el('text', {x: a.x + a.w / 2, y: a.y + 46 + i * 16, 'text-anchor': 'middle', class: 'b'}, ga).textContent = b; });
    const g = A.guard;
    const gg = el('g', {class: 'anode', id: 'guard-node'}, svg);
    gg.style.setProperty('--c', cssVar('--mot'));
    el('rect', {class: 'shape', x: g.x, y: g.y, width: g.w, height: g.h, rx: 10}, gg);
    el('text', {x: g.x + 14, y: g.y + 22, class: 't'}, gg).textContent = g.title;
    g.rules.forEach((r, i) => { el('text', {x: g.x + 14 + (i % 2) * 470, y: g.y + 42 + Math.floor(i / 2) * 17, class: 'b'}, gg).textContent = '· ' + r; });
    for (const col of A.groups) el('text', {x: col.x, y: 250, class: 'colhead'}, svg).textContent = col.title;
    for (const t of A.tools) {
      const gt = el('g', {class: 'anode tool', 'data-id': t.id}, svg);
      gt.style.setProperty('--c', cssVar(GROUP_VAR[t.group] || '--keep'));
      el('rect', {class: 'shape', x: t.x, y: t.y, width: t.w, height: t.h, rx: 8}, gt);
      el('text', {x: t.x + 10, y: t.y + 19, class: 't mono'}, gt).textContent = t.title;
      el('text', {x: t.x + 10, y: t.y + 36, class: 'b'}, gt).textContent = t.body;
      el('text', {x: t.x + t.w - 8, y: t.y + 19, 'text-anchor': 'end', class: 'cnt'}, gt).textContent = '';
      ATOOL[t.id] = {...t, el: gt};
    }
    $('#agent-note').textContent = A.note + ' 코드: ' + A.code_path;
  }

  function linkTo(tool) {
    const A = ORCH.agent, a = A.agent, t = ATOOL[tool];
    A.gLink.replaceChildren();
    if (!t) return;
    const sx = a.x + a.w / 2, sy = a.y + a.h, tx = t.x + t.w / 2, ty = t.y;
    const p = el('path', {d: `M${sx},${sy} C${sx},${sy + 80} ${tx},${ty - 90} ${tx},${ty}`, class: 'alink', 'marker-end': 'url(#aah)'}, A.gLink);
    p.style.setProperty('--c', cssVar(GROUP_VAR[t.group] || '--keep'));
    $('#guard-node').classList.add('pulse');
    setTimeout(() => $('#guard-node').classList.remove('pulse'), 450);
  }

  function evText(ev) {
    if (!ev) return [];
    return Object.entries(ev).filter(([k]) => k !== 't' && k !== 'kind')
      .map(([k, v]) => [k, typeof v === 'object' ? JSON.stringify(v) : String(v)]);
  }
  const dl = (host, rows) => host.replaceChildren(...rows.flatMap(([k, v]) => [
    Object.assign(document.createElement('dt'), {textContent: k}), Object.assign(document.createElement('dd'), {textContent: String(v)})]));

  function showStep(i) {
    const steps = RUN.steps, counts = {};
    steps.slice(0, i + 1).forEach(s => { counts[s.tool] = (counts[s.tool] || 0) + 1; });
    Object.values(ATOOL).forEach(t => {
      t.el.classList.remove('on');
      t.el.classList.toggle('trail', !!counts[t.id]);
      t.el.querySelector('.cnt').textContent = counts[t.id] ? `×${counts[t.id]}` : '';
    });
    const s = steps[i];
    if (!s) return;
    const t = ATOOL[s.tool];
    if (t) { t.el.classList.remove('trail'); t.el.classList.add('on'); }
    linkTo(s.tool);
    $('#agent-count').textContent = `${i + 1} / ${steps.length} 번째 ${RUN.llm ? 'tool 호출' : '단계 (규칙 정책)'}`;
    $('#agent-tool').textContent = s.tool;
    $('#agent-desc').textContent = t ? t.body : '';
    const vals = [];
    if (s.input && s.input !== '{}') vals.push(['LLM 이 넘긴 값', s.input]);
    dl($('#agent-vals'), [...vals, ...evText(s.event)]);
    document.querySelectorAll('#agent-calls li').forEach((li, k) => { li.classList.toggle('cur', k === i); li.classList.toggle('done', k < i); });
    document.querySelector('#agent-calls li.cur')?.scrollIntoView({block: 'nearest'});
  }

  async function loadRun(name) {
    stopPlay();
    RUN = await (await fetch('api/agent/runs/' + encodeURIComponent(name))).json();
    cursor = -1;
    Object.values(ATOOL).forEach(t => { t.el.classList.remove('on', 'trail'); t.el.querySelector('.cnt').textContent = ''; });
    ORCH.agent.gLink.replaceChildren();
    $('#agent-calls').replaceChildren(...RUN.steps.map((s, i) => {
      const li = document.createElement('li');
      const t = ATOOL[s.tool];
      if (t) li.style.setProperty('--c', cssVar(GROUP_VAR[t.group] || '--keep'));
      const b = document.createElement('b'), sp = document.createElement('span');
      b.textContent = s.tool;
      sp.textContent = s.event ? evText(s.event).slice(0, 3).map(([k, v]) => `${k} ${v}`).join(' · ') : '';
      li.append(b, ' ', sp);
      li.addEventListener('click', () => { stopPlay(); cursor = i; showStep(i); });
      return li;
    }));
    const f = RUN.final || {};
    dl($('#agent-final'), [['상자', RUN.box_name || RUN.box_id], ['정리 방법', f.packing_method], ['넣는 순서', (f.order || []).join(' → ')],
      ['움직임', f.motion], ['이 상자인 이유', f.why_this_box], ['걸린 시간 (s)', RUN.seconds],
      ['토큰 (입력 / 출력)', RUN.tokens ? `${RUN.tokens.input} / ${RUN.tokens.output}` : null]]
      .filter(([, v]) => v !== undefined && v !== null && v !== ''));
    $('#agent-tool').textContent = '재생을 누르세요';
    $('#agent-count').textContent = `${RUN.steps.length} 단계 · ${RUN.llm ? 'LLM 에이전트' : '규칙 정책 (LLM 없음, 비교 기준)'}`;
    $('#agent-desc').textContent = '';
    $('#agent-vals').replaceChildren();
    $('#run-hint').textContent = RUN.llm
      ? '이 기록은 LLM 이 실제로 부른 tool 순서입니다. 다시 볼 때 LLM 을 부르지 않습니다.'
      : '규칙 정책(baseline) 기록입니다. 같은 tool 을 LLM 없이 코드가 부른 순서 — LLM 기록과 비교해 보세요.';
  }
  function stopPlay() { clearInterval(playing); playing = null; $('#run-play').textContent = '재생'; }
  function next() {
    if (!RUN) return false;
    if (cursor >= RUN.steps.length - 1) { stopPlay(); return false; }
    cursor += 1; showStep(cursor); return true;
  }

  async function init() {             // 처음 에이전트 보기를 열 때 한 번
    if (ready) return;
    ready = true;
    ORCH = await (await fetch('api/orchestra')).json();
    drawAgent(ORCH.agent);
    const runs = (await (await fetch('api/agent/runs')).json()).runs;
    const sel = $('#run-sel');
    if (!runs.length) {
      sel.replaceChildren(new Option('기록 없음', ''));
      $('#run-hint').textContent = ORCH.runs_found ? '실행 기록이 없습니다.' : '저장소 위치를 못 찾아 plan-agents/test/runs 를 읽지 못했습니다 (repo_root 인자 또는 COBOT2_ROOT).';
      ['#run-play', '#run-step', '#run-reset'].forEach(s => { $(s).disabled = true; });
      return;
    }
    runs.sort((a, b) => (b.llm - a.llm) || (a.name < b.name ? 1 : -1));
    sel.replaceChildren(...runs.map(r => new Option(`${r.llm ? 'LLM' : '규칙'} · ${r.name.replace(/^\d{8}_\d{6}_/, '')} · ${r.n_tool_calls || ''}${r.llm ? '회' : ''}`.replace(/ · $/, ''), r.name)));
    sel.addEventListener('change', () => loadRun(sel.value));
    const speed = () => 1100 / +$('#run-speed').value;
    $('#run-play').addEventListener('click', () => {
      if (playing) { stopPlay(); return; }
      if (RUN && cursor >= RUN.steps.length - 1) cursor = -1;
      $('#run-play').textContent = '멈춤';
      next();
      playing = setInterval(next, speed());
    });
    $('#run-step').addEventListener('click', () => { stopPlay(); next(); });
    $('#run-reset').addEventListener('click', () => loadRun(sel.value));
    $('#run-speed').addEventListener('input', () => {
      $('#run-speed-out').textContent = `${$('#run-speed').value}×`;
      if (playing) { clearInterval(playing); playing = setInterval(next, speed()); }
    });
    await loadRun(sel.value);
  }

  function view(which) {
    $('#seg-struct').setAttribute('aria-pressed', which === 'struct');
    $('#seg-agent').setAttribute('aria-pressed', which === 'agent');
    $('#pane-struct').hidden = which !== 'struct';
    $('#pane-agent').hidden = which !== 'agent';
    document.body.classList.toggle('agent-view', which === 'agent');
    if (which === 'agent') init().catch(e => { $('#run-hint').textContent = '기록을 읽지 못했습니다: ' + e.message; });
    else if (playing) stopPlay();
    const q = new URLSearchParams(location.search);
    if (which === 'agent') q.set('view', 'agent'); else q.delete('view');
    history.replaceState(null, '', (q.toString() ? '?' + q : location.pathname) + location.hash);
  }
  $('#seg-struct').addEventListener('click', () => view('struct'));
  $('#seg-agent').addEventListener('click', () => view('agent'));
  // 주소: ?view=agent 또는 #agent (web_ui 예전 주소 #flow-agent · #llm-agent 가 넘겨 줌)
  const want = () => (new URLSearchParams(location.search).get('view') === 'agent' || location.hash === '#agent') ? 'agent' : null;
  if (want()) view('agent');
  window.addEventListener('hashchange', () => { if (want()) view('agent'); });
})();

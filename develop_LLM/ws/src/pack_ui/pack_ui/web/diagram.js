/* 구조 화면 그리기 — 복사본 (2026-12-01). 원본: docs/설계/새구조_설계.html <script> 의 geom · el · port · route · wrap · render.
   바꾼 것: 칸 <g> 에 data-id, 선 <path> 에 data-f · data-t (빛내기용), 상태 배지 · ⧉ 표시 · 입출력 팝업 뺌. 원본을 고치면 여기도 맞춘다. */
'use strict';
const HAS_SUB = (id) => !!(window.OPEN_SUB && window.OPEN_SUB[id]);
/* ───────── 그리기: 노드 {id, c, r | x, y, w, h, t: p(처리) d(판단) s(시작·끝), part, label, sub, st, io, open}
             연결 {f, t, l(글자), o / i (나가는 · 들어오는 쪽 t b l r), po / pi (쪽 위치 어긋남 px), dash, lane} */
const GX = 215, GY = 98, PADX = 24, PADY = 20, NW = 184, NH = 58, DW = 170, DH = 76;
let OX = 0;
function geom(n) {
  const w = n.w || (n.t === 'd' ? DW : NW), h = n.h || (n.t === 'd' ? DH : NH);
  const x = n.x !== undefined ? n.x : OX + PADX + n.c * GX + (GX - 10 - w) / 2;
  const y = n.y !== undefined ? n.y : PADY + n.r * GY + (GY - 22 - h) / 2;
  return {x, y, w, h, cx: x + w / 2, cy: y + h / 2};
}
const NS = 'http://www.w3.org/2000/svg';
function el(tag, attrs, parent) {
  const e = document.createElementNS(NS, tag);
  for (const k in attrs) e.setAttribute(k, attrs[k]);
  if (parent) parent.appendChild(e);
  return e;
}
function port(g, side, off) {
  off = off || 0;
  if (side === 't') return [g.cx + off, g.y];
  if (side === 'b') return [g.cx + off, g.y + g.h];
  if (side === 'l') return [g.x, g.cy + off];
  return [g.x + g.w, g.cy + off];
}
function route(a, b, e, lanes) {
  let o = e.o, i = e.i;
  if (!o || !i) {
    if (b.y >= a.y + a.h - 1) { o = o || 'b'; i = i || 't'; }
    else if (b.y + b.h <= a.y + 1) { o = o || 'r'; i = i || 'r'; }
    else if (b.x >= a.x + a.w) { o = o || 'r'; i = i || 'l'; }
    else { o = o || 'l'; i = i || 'r'; }
  }
  const P = port(a, o, e.po), Q = port(b, i, e.pi);
  const V = s => s === 't' || s === 'b';
  let pts;
  if (V(o) && V(i)) {
    if (o === 'b' && i === 't' && Q[1] > P[1]) {
      const my = e.my !== undefined ? e.my : (P[0] === Q[0] ? P[1] : Q[1] - 16);
      pts = P[0] === Q[0] ? [P, Q] : [P, [P[0], my], [Q[0], my], Q];
    } else if (o === 't' && i === 'b' && Q[1] < P[1]) {
      const my = e.my !== undefined ? e.my : Q[1] + 16;
      pts = P[0] === Q[0] ? [P, Q] : [P, [P[0], my], [Q[0], my], Q];
    } else {
      const ly = (o === 'b' ? Math.max(P[1], Q[1]) + 22 : Math.min(P[1], Q[1]) - 22) + (e.lane || 0);
      pts = [P, [P[0], ly], [Q[0], ly], Q];
    }
  } else if (!V(o) && !V(i)) {
    if ((o === 'r' && i === 'l' && Q[0] > P[0]) || (o === 'l' && i === 'r' && Q[0] < P[0])) {
      const mx = e.mx !== undefined ? e.mx : (P[0] + Q[0]) / 2;
      pts = P[1] === Q[1] ? [P, Q] : [P, [mx, P[1]], [mx, Q[1]], Q];
    } else {
      const k = o === 'r' ? 'R' : 'L';
      lanes[k] = (lanes[k] || 0) + 1;
      const base = o === 'r' ? Math.max(P[0], Q[0]) + 14 + 12 * lanes[k] : Math.min(P[0], Q[0]) - 14 - 12 * lanes[k];
      const lx = e.lx !== undefined ? e.lx + OX : base + (e.lane || 0);
      pts = [P, [lx, P[1]], [lx, Q[1]], Q];
    }
  } else if (V(o)) {
    pts = [P, [P[0], Q[1]], Q];
  } else {
    pts = [P, [Q[0], P[1]], Q];
  }
  return pts;
}
const PART = {keep: 'keep', orch: 'orch', world: 'world', plan: 'plan', mot: 'mot', db: 'db', hw: 'hw'};
function wrap(txt) { return String(txt).split('\n'); }
function render(diag, host, onNode) {
  host.replaceChildren();
  OX = diag.ox || 0;
  const gs = {};
  let W = 0, H = 0;
  diag.nodes.forEach(n => { const g = geom(n); gs[n.id] = g; W = Math.max(W, g.x + g.w); H = Math.max(H, g.y + g.h); });
  (diag.bands || []).forEach(b => { W = Math.max(W, b.x + b.w); H = Math.max(H, b.y + b.h); });
  W += 110; H += 40;
  const svg = el('svg', {viewBox: `0 0 ${W} ${H}`, role: 'img', 'aria-label': diag.title || ''}, host);
  svg.style.minWidth = Math.min(W, 1000) + 'px';
  svg.style.maxWidth = Math.round(W * 1.12) + 'px';
  const mid = 'ah' + Math.random().toString(36).slice(2, 8);
  const defs = el('defs', {}, svg);
  const mk = el('marker', {id: mid, viewBox: '0 0 10 10', refX: 9, refY: 5, markerWidth: 7, markerHeight: 7, orient: 'auto-start-reverse'}, defs);
  el('path', {d: 'M0,0 L10,5 L0,10 z', fill: 'var(--arrow)'}, mk);
  (diag.bands || []).forEach(b => {
    el('rect', {x: b.x, y: b.y, width: b.w, height: b.h, rx: 14, class: 'v2-band b-' + (b.part || 'keep'), 'fill-opacity': .35}, svg);
    const t = el('text', {x: b.x + 14, y: b.y + 20, class: 'v2-band-t c-' + (b.part || 'keep')}, svg);
    t.textContent = b.label;
  });
  const lanes = {};
  const labels = [];
  (diag.edges || []).forEach(e => {
    const a = gs[e.f], b = gs[e.t];
    if (!a || !b) { console.warn('연결 오류', e); return; }
    const pts = route(a, b, e, lanes);
    el('path', {d: 'M' + pts.map(p => p.join(',')).join(' L'), class: 'v2-e' + (e.dash ? ' dash' : ''), 'data-f': e.f, 'data-t': e.t, 'marker-end': `url(#${mid})`}, svg);
    if (e.l) {
      let best = 0, bi = 0;
      for (let k = 0; k < pts.length - 1; k++) {
        const d = Math.abs(pts[k + 1][0] - pts[k][0]) + Math.abs(pts[k + 1][1] - pts[k][1]);
        if (d > best) { best = d; bi = k; }
      }
      const s = e.ls !== undefined ? e.ls : bi;
      labels.push([(pts[s][0] + pts[s + 1][0]) / 2, (pts[s][1] + pts[s + 1][1]) / 2, e.l]);
    }
  });
  diag.nodes.forEach(n => {
    const g = gs[n.id];
    const part = PART[n.part] || 'keep';
    const grp = el('g', {class: 'v2-node' + (n.open || HAS_SUB(n.id) ? ' has-sub' : ''), tabindex: 0, role: 'button', 'data-id': n.id,
      'aria-label': n.label.replace(/\n/g, ' ') + ': 세부 흐름도 열기'}, svg);
    let shape;
    if (n.t === 'd') {
      shape = el('polygon', {points: `${g.cx},${g.y} ${g.x + g.w},${g.cy} ${g.cx},${g.y + g.h} ${g.x},${g.cy}`}, grp);
    } else {
      shape = el('rect', {x: g.x, y: g.y, width: g.w, height: g.h, rx: n.t === 's' ? g.h / 2 : 10}, grp);
    }
    shape.setAttribute('class', 'v2-shape box b-' + part);
    const lines = wrap(n.label), subs = n.sub ? wrap(n.sub) : [];
    const total = lines.length * 16 + subs.length * 14;
    let y = g.cy - total / 2 + 12;
    lines.forEach(s => { const t = el('text', {x: g.cx, y, 'text-anchor': 'middle', class: 'v2-n-t'}, grp); t.textContent = s; y += 16; });
    subs.forEach(s => { const t = el('text', {x: g.cx, y: y - 1, 'text-anchor': 'middle', class: 'v2-n-s'}, grp); t.textContent = s; y += 14; });
    const go = () => onNode(n);
    grp.addEventListener('click', go);
    grp.addEventListener('keydown', ev => { if (ev.key === 'Enter' || ev.key === ' ') { ev.preventDefault(); go(); } });
  });
  labels.forEach(([x, y, s]) => {
    const t = el('text', {x, y: y + 4, 'text-anchor': 'middle', class: 'v2-e-l'}, svg);
    t.textContent = s;
    let bw = 0;
    try { bw = t.getBBox().width; } catch (err) { bw = 0; }
    if (!bw) bw = [...s].reduce((a, ch) => a + (ch.charCodeAt(0) > 0x2e80 ? 11 : 6.4), 0);
    const r = el('rect', {x: x - bw / 2 - 4, y: y - 8, width: bw + 8, height: 16, rx: 4, class: 'v2-e-bg'}, svg);
    svg.insertBefore(r, t);
  });
  return svg;
}

// packing_looping 화면: /api/events(SSE) 로 상태를 받아 그리고, 버튼은 /api/* 로 보낸다.
"use strict";
const $ = (id) => document.getElementById(id);
const esc = (s) => String(s ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));

const FLOW = [["READY", "주문"], ["PERCEIVE", "관측"], ["PLAN", "계획"], ["WAIT_CONFIRM", "확인"],
              ["CHECK_NEXT", "위치 확인"], ["EXECUTE", "집어 놓기"], ["VERIFY", "놓임 확인"],
              ["BOX_CHECK", "상자 확인"], ["DONE", "완료"]];
const EXC = { PAUSED: "일시 정지", REOBSERVE: "재관측", REPLAN: "재계획", SAFETY_STOP: "안전 정지",
              CANCELLED: "취소", FAILED: "멈춤" };
const MODE_KO = { CONTINUE: "계속", SLOW: "감속", PAUSE_AND_OBSERVE: "멈추고 다시 보기", REPLAN: "재계획",
                  SAFETY_STOP: "안전 정지", NO_SIGNAL: "신호 끊김 → 정지", IDLE: "대기 (작업 없음)" };
const ITEM_KO = { wait: "대기", now: "집으러 감", held: "들고 감", verify: "확인 중", done: "놓임", fixed: "놓임(잠금)", bad: "실패",
                  unconfirmed: "위치 확인 불가" };
const KIND_KO = { stage: "단계", verdict: "감시", decision: "정책", step: "동작", alert: "알림", preview: "계획",
                  mode: "모드", safety: "안전", ui: "화면", info: "연결" };

let S = null;            // 마지막 상태
let lastStage = "READY"; // 예외 단계 표시용: 예외 직전의 정상 단계
let nowKey = "";
const qty = {};          // 주문 수량 (다시 그려도 유지)

// ------------------------------------------------------------------ 서버
async function post(path, body) {
  try {
    const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}) });
    const d = await r.json().catch(() => ({}));
    if (!r.ok) toast(d.detail || `실패 (${r.status})`);
    return r.ok ? d : null;
  } catch (e) { toast("서버에 닿지 않습니다"); return null; }
}
function toast(t) { const el = $("toast"); el.textContent = t; el.classList.add("on"); clearTimeout(toast.h); toast.h = setTimeout(() => el.classList.remove("on"), 2600); }

function connect() {
  const es = new EventSource("api/events");
  es.onmessage = (m) => render(JSON.parse(m.data));
  es.onerror = () => { $("linkChip").className = "chip error"; $("linkChip").lastElementChild.textContent = "화면 서버 끊김"; };
}

// ------------------------------------------------------------------ 그리기
function render(s) {
  S = s;
  if (FLOW.some(([k]) => k === s.stage)) lastStage = s.stage;
  header(s); stages(s); now(s); box(s); mode(s); safety(s); log(s.log || []); talk(s.talk);
  for (const f of window.onLoopState) { try { f(s); } catch (e) { console.error(e); } }
}
window.onLoopState = [];   // 구조 · 개발자 탭이 상태를 받아 감 (flow.js · dev.js)

// ------------------------------------------------------------------ 음성 대화
let talkKey = "";
function talk(t) {
  if (!t) return;
  const key = (t.lines || []).map((l) => l.wall).join(",") + "|" + (t.listen_at || "");
  if (key === talkKey) return;
  talkKey = key;
  if (t.listen) {
    const age = t.listen_at ? Math.max(0, Date.now() / 1000 - t.listen_at) : 0;
    const m = /점수 최대 ([\d.]+) \(기준 ([\d.]+)\)/.exec(t.listen);
    const near = m && +m[1] >= +m[2] * 0.5;
    $("talkListen").textContent = (age > 6 ? "(멈춤?) " : "") + t.listen;
    $("talkListen").className = "talklisten" + (near ? " near" : "") + (age > 6 ? " stale" : "");
  }
  const ol = $("talkLines");
  if (!(t.lines || []).length) return;
  const cls = (l) => l.who === "me" ? "me" : l.who === "log" ? `log ${l.level || ""}` : "bot";
  ol.innerHTML = t.lines.map((l) => `<li class="${cls(l)}">${esc(l.text)}</li>`).join("");
  ol.scrollTop = ol.scrollHeight;
  $("talkAge").textContent = t.at ? new Date(t.at * 1000).toLocaleTimeString("ko-KR", { hour12: false }) : "";
}

// ------------------------------------------------------------------ 탭
let tab = "work";
function goTab(v) {
  tab = v;
  for (const b of document.querySelectorAll("nav button[data-tab]")) {
    if (b.dataset.tab === v) b.setAttribute("aria-current", "page"); else b.removeAttribute("aria-current");
  }
  for (const k of ["work", "struct", "dev"]) $("tab-" + k).hidden = k !== v;
  location.hash = v;
  window.dispatchEvent(new CustomEvent("looptab", { detail: v }));
}
for (const b of document.querySelectorAll("nav button[data-tab]")) b.onclick = () => goTab(b.dataset.tab);
window.currentTab = () => tab;

function header(s) {
  const p = $("worldPill"), i = s.info;
  if (!i) { p.className = "pill"; p.innerHTML = "<b>-</b><span>노드 기다리는 중 (/looping/info)</span>"; }
  else if (i.world === "real") { p.className = i.armed ? "pill real" : "pill dry"; p.innerHTML = `<b>REAL</b><span>${i.armed ? "실제 로봇 움직임" : "armed=false · speedl 안 보냄"}</span>`; }
  else { p.className = "pill sim"; p.innerHTML = "<b>SIM</b><span>가상 로봇</span>"; }
  $("stopBtn").classList.toggle("real", !!(i && i.world === "real" && i.armed));
  $("cancelBtn").disabled = !(s.actions || {}).cancel;
  const c = $("linkChip"), m = s.mode || {};
  c.className = m.alive ? "chip ok" : "chip error";
  c.lastElementChild.textContent = m.alive ? "모드 신호 정상" : (m.age_s == null ? "모드 신호 없음" : `모드 신호 끊김 ${m.age_s}s`);
  const tc = $("teachChip"), mn = s.manual || {};
  tc.hidden = !mn.teach && !mn.busy;
  tc.className = mn.teach ? "chip warn" : "chip";
  tc.lastElementChild.textContent = mn.teach ? "직접교시 중" : (mn.busy ? `수동 조작: ${mn.busy}` : "");
}

function stages(s) {
  const idx = FLOW.findIndex(([k]) => k === lastStage);
  const done = s.stage === "DONE";
  const exc = EXC[s.stage];
  const html = FLOW.map(([k, ko], i) => {
    let c = i < idx || done ? "done" : (i === idx && !exc ? "now" : "");
    if (k === "READY" && s.stage !== "READY") c = "done";
    const n = c === "done" ? "✓" : i + 1;
    const loop = k === "VERIFY" ? `<li class="loop" aria-hidden="true">⇄</li>` : "";
    return (k === "VERIFY" ? loop : "") + `<li class="${c}"><span class="n">${n}</span>${ko}</li>`;
  });
  if (exc) {
    const err = ["SAFETY_STOP", "FAILED"].includes(s.stage);
    html.splice(idx + 1, 0,`<li class="exc ${err ? "err" : ""}"><span class="n">!</span>${EXC[s.stage]}</li>`);
  }
  $("stages").innerHTML = html.join("");
}

function now(s) {
  const a = s.actions || {}, pr = s.progress || {};
  const key = [s.stage, s.phase, s.needs_human, s.release_on_resume, a.order, a.confirm, a.resume, a.box_ok, s.plan_version, pr.current, pr.done, s.stage_why, !!s.info].join("|");
  if (key === nowKey) return;
  nowKey = key;
  const el = $("now"), plan = s.plan;
  const items = plan ? plan.items.filter((i) => !i.fixed) : [];
  let cls = "now", html;
  if (s.stage === "WAIT_CONFIRM") {
    html = `<p class="eyebrow">지금 할 일 · 계획 v${s.plan_version}</p><h2>이대로 담을까요?</h2>
      <p class="sub"><b>${esc(plan?.box_id || "-")}</b> 상자에 ${items.length}개를 아래 순서로 놓습니다. 상자를 작업 위치에 놓아 주세요.</p>
      <div class="row"><button class="btn ok" onclick="post('api/confirm',{ok:true})">확인 · 시작</button>
      <button class="btn danger" onclick="post('api/confirm',{ok:false})">취소</button></div>`;
  } else if (s.stage === "EXECUTE" || s.stage === "VERIFY" || s.stage === "CHECK_NEXT" || s.stage === "BOX_CHECK") {
    const cur = items.find((i) => i.item_id === pr.current);
    html = `<p class="eyebrow">${esc(s.phase_ko || "지금 담는 물건")} · ${pr.done + 1} / ${pr.total}</p>
      <h2>${esc(cur ? cur.product : pr.current || "-")}</h2><p class="sub">${esc(s.stage_why)}</p>`;
  } else if (s.stage === "SAFETY_STOP") {
    cls = "now err";
    html = `<p class="eyebrow">안전 정지</p><h2>로봇이 멈췄습니다</h2><p class="sub">${esc(s.stage_why)}</p>
      <p class="sub">원인을 없앤 뒤 오른쪽 '해제' → '재개 승인' 순서로 누르세요. 재개하면 먼저 다시 보고 계획이 아직 맞는지 확인합니다.</p>`;
  } else if (["PAUSED", "REOBSERVE", "REPLAN"].includes(s.stage)) {
    cls = "now warn";
    html = `<p class="eyebrow">${EXC[s.stage]}</p><h2>${s.needs_human ? "사람 확인이 필요합니다" : "잠시 멈추고 다시 보는 중…"}</h2>
      <p class="sub">${esc(s.stage_why)}</p>
      ${s.needs_human ? `${s.release_on_resume ? `<p class="sub"><b>재개하면 그리퍼가 열립니다.</b> 들고 있는 물건이 있으면 먼저 손으로 받아 주세요.</p>` : ""}
      <div class="row"><button class="btn primary" onclick="post('api/resume')">확인했습니다 · 재개</button>
      ${a.box_ok ? `<button class="btn primary" onclick="post('api/box_ok')" title="상자 안 물건이 계획대로 놓여 있음 (인식만 못 함) → 다음 동작">있음</button>` : ""}
      <button class="btn danger" onclick="post('api/cancel')">주문 취소</button></div>` : ""}`;
  } else if (["PERCEIVE", "PLAN"].includes(s.stage)) {
    cls = "now idle";
    html = `<p class="eyebrow">주문 받음 · ${esc(s.order_id)}</p><h2>${s.stage === "PERCEIVE" ? "물건을 보는 중…" : "상자와 놓는 순서를 정하는 중…"}</h2>`;
  } else {
    const fin = s.finished;
    cls = s.stage === "DONE" ? "now ok" : (s.stage === "FAILED" ? "now err" : (s.stage === "CANCELLED" ? "now warn" : "now idle"));
    const unc = Object.entries((fin && fin.unconfirmed) || {});
    const head = s.stage === "DONE" && unc.length
      ? `<p class="eyebrow">부분 완료</p><h2>일부 물건은 위치를 확인하지 못해 담지 않았습니다</h2>
         <p class="sub">${unc.map(([i, w]) => `<b>${esc(i)}</b> — ${esc(w)}`).join("<br>")}</p>`
      : s.stage === "DONE" ? `<p class="eyebrow" style="color:var(--ok)">완료</p><h2>포장을 모두 마쳤습니다</h2>`
      : s.stage === "FAILED" ? `<p class="eyebrow">주문 멈춤</p><h2>이 주문을 끝내지 못했습니다</h2><p class="sub">${esc(fin?.why)}</p>`
      : s.stage === "CANCELLED" ? `<p class="eyebrow">취소됨</p><h2>주문을 취소했습니다</h2><p class="sub">${esc(fin?.why)}</p>`
      : `<p class="eyebrow">지금 할 일</p><h2>무엇을 담을까요?</h2>`;
    html = head + (s.info ? orderForm(s.info) : `<p class="sub">노드(/looping/info)를 기다리는 중입니다. <code>ros2 run packing_looping node</code></p>`);
  }
  el.className = cls;
  el.innerHTML = html;
}

function orderForm(info) {
  const prods = info.products.map((p) => {
    const q = qty[p.product_id] || 0;
    return `<div class="prod ${q ? "on" : ""}"><div class="nm">${esc(p.name)}<small>${p.dims_mm.map(Math.round).join("×")} mm${p.valuable ? " · 귀중품" : ""}</small></div>
      <button aria-label="${esc(p.name)} 빼기" onclick="setQ('${esc(p.product_id)}',-1)">−</button><span class="q">${q}</span>
      <button aria-label="${esc(p.name)} 더하기" onclick="setQ('${esc(p.product_id)}',1)">+</button></div>`;
  }).join("");
  const n = Object.values(qty).reduce((a, b) => a + b, 0);
  return `<p class="sub">물건과 개수를 고르세요. 상자는 계획이 골라 알려 줍니다. (주문 토픽 <code>${esc(info.order_topic)}</code>)</p>
    <div class="prods">${prods}</div>
    <div class="row"><button class="btn primary" onclick="sendSceneOrder()">보이는 물건 포장</button>
    <span class="sub">로봇이 작업대를 보고 있는 물건을 세어 주문합니다</span></div>
    <div class="row"><button class="btn" ${n ? "" : "disabled"} onclick="sendOrder()">고른 물건 주문 (${n}개)</button>
    <button class="btn ghost" onclick="clearQ()">비우기</button></div>`;
}
function setQ(pid, d) { qty[pid] = Math.max(0, (qty[pid] || 0) + d); nowKey = ""; now(S); }
function clearQ() { for (const k in qty) delete qty[k]; nowKey = ""; now(S); }
async function sendSceneOrder() {
  const r = await post("api/order_scene", {});
  if (r) toast(`보이는 물건 주문: ${r.order_id} — 작업대를 보고 셉니다`);
}
async function sendOrder() {
  const items = Object.entries(qty).filter(([, n]) => n > 0).map(([product_id, quantity]) => ({ product_id, quantity }));
  const r = await post("api/order", { items });
  if (r) { toast(`주문 보냄: ${r.order_id}`); clearQ(); }
}

// 상자 배치 3D (캔버스 · 외부 라이브러리 없음). 상자 좌표: 원점 = 안쪽 왼쪽 아래 바닥, x 길이 · y 폭 · z 높이 (mm).
// 재계획이 나오면 노드가 /looping/preview 를 다시 보내 최신 배치로 바뀐다 (12-02).
const ITEM_RGB = { wait: [205, 209, 215], now: [224, 123, 31], held: [224, 123, 31], verify: [47, 95, 179],
                   done: [111, 174, 136], fixed: [111, 174, 136], bad: [180, 35, 24] };
const view3 = { yaw: -0.6, pitch: 0.75, last: null, drag: null };
function box(s) {
  const plan = s.plan, pr = s.progress || {};
  $("planTag").textContent = plan ? `${plan.box_id} · v${plan.version}` : "계획 없음";
  $("progressTxt").textContent = plan ? `놓음 ${pr.done} / ${pr.total}` : "";
  $("items").innerHTML = plan ? plan.items.map((it, i) => `<li class="${it.state}"><b>${i + 1}</b> ${esc(it.product)} <span class="hint">${esc(it.item_id)}</span><span class="st">${ITEM_KO[it.state] || it.state}</span></li>`).join("") : "";
  view3.last = s;
  draw3d();
  boxLog(s.box_log);
}
// 상자 찾기 기록 (docs/2026-12-03-상자찾기-설계.md E): 상자 계획 옆 로그. DB 저장 상태는 5 초마다 따로 물음.
const BOX_KO = { same: "그대로", follow: "따라감", too_far: "크게 밀림", not_found: "못 찾음", wrong_box: "다른 상자",
                 tilted: "기울어짐", out_of_reach: "범위 밖" };
const WHEN_KO = { start: "빈 상자", box_check: "", hover_check: "내려놓기 전", monitor: "감시" };
const boxDb = { text: "" };
const pose = (p) => (p ? `(${p[0].toFixed(0)}, ${p[1].toFixed(0)}, ${p[2].toFixed(1)}°)` : "-");
function boxLog(b) {
  if (!b) return;
  const n = b.moves || 0;
  $("boxLogLines").innerHTML = b.lines.length ? b.lines.map((l) => {
    const head = `${esc(l.t)} ${l.step != null ? `${l.step}번 뒤` : ""} ${esc(WHEN_KO[l.when] || "")}`;
    const d = l.delta ? `Δ ${l.delta[2].toFixed(0)} mm · ${l.delta[3].toFixed(1)}°` : "";
    const body = l.decision === "follow" ? `${pose(l.from)} → ${pose(l.to)}<br>${d}` : (l.decision === "same" ? d : esc(l.why || ""));
    return `<li class="${esc(l.decision)}"><b>${head}</b> <span class="st">${BOX_KO[l.decision] || esc(l.decision)}</span><div>${body}</div></li>`;
  }).join("") : `<li class="empty">기록 없음</li>`;
  $("boxLogFoot").textContent = `이번 주문 이동 ${n}회${boxDb.text ? " · " + boxDb.text : ""}`;
}
async function pollBoxDb() {
  try {
    const r = await fetch("api/dev/box_events");
    const st = (await r.json()).db_status || {};
    boxDb.text = st.ok === true ? "DB 저장 ✓" : st.ok === false ? `DB 저장 ✗ ${st.why || ""}` : (st.why || "");
  } catch (e) { boxDb.text = "DB 상태 모름"; }
}
pollBoxDb();
setInterval(pollBoxDb, 5000);
function draw3d() {
  const cv = $("boxCanvas"), s = view3.last;
  if (!cv || !s) return;
  const dpr = window.devicePixelRatio || 1, Wc = cv.clientWidth || 400, Hc = cv.clientHeight || 320;
  if (cv.width !== Math.round(Wc * dpr) || cv.height !== Math.round(Hc * dpr)) { cv.width = Math.round(Wc * dpr); cv.height = Math.round(Hc * dpr); }
  const g = cv.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, Wc, Hc);
  g.font = "12px sans-serif"; g.textAlign = "center"; g.fillStyle = "#6b737e";
  const plan = s.plan;
  if (!plan) { g.fillText("계획이 나오면 상자 안 배치를 3D 로 보여 줍니다", Wc / 2, Hc / 2); return; }
  const inner = plan.box_inner || (s.info?.boxes.find((b) => b.box_id === plan.box_id) || {}).inner_mm;
  if (!inner) { g.fillText("상자 크기를 모릅니다", Wc / 2, Hc / 2); return; }
  const items = plan.items.map((it, i) => ({ ...it, n: i + 1 })).filter((it) => it.pos_mm && it.size_mm && it.pos_mm.length >= 3 && it.size_mm.length >= 3);
  const L = inner[0], W = inner[1];
  const H = inner[2] || Math.max(50, ...items.map((it) => it.pos_mm[2] + it.size_mm[2]));
  const cy = Math.cos(view3.yaw), sy = Math.sin(view3.yaw), cp = Math.cos(view3.pitch), sp = Math.sin(view3.pitch);
  // 상자 가운데를 돌림 중심으로. 화면 위 = z·cos + y'·sin (pitch 90° = 위에서), 깊이(클수록 앞) = −y'·cos + z·sin
  const P = (x, y, z) => { x -= L / 2; y -= W / 2; z -= H / 2;
    const x1 = x * cy - y * sy, y1 = x * sy + y * cy;
    return [x1, z * cp + y1 * sp, -y1 * cp + z * sp]; };
  const corners = [];
  for (const x of [0, L]) for (const y of [0, W]) for (const z of [0, H]) corners.push(P(x, y, z));
  const xs = corners.map((c) => c[0]), ys = corners.map((c) => c[1]);
  const sc = Math.min((Wc - 90) / (Math.max(...xs) - Math.min(...xs)), (Hc - 60) / (Math.max(...ys) - Math.min(...ys)));
  const mx = (Math.max(...xs) + Math.min(...xs)) / 2, my = (Math.max(...ys) + Math.min(...ys)) / 2;
  const S = (p) => [Wc / 2 + (p[0] - mx) * sc, Hc / 2 - (p[1] - my) * sc];
  const poly = (pts, fill, stroke) => { g.beginPath(); pts.forEach((p, k) => { const q = S(p); k ? g.lineTo(q[0], q[1]) : g.moveTo(q[0], q[1]); });
    g.closePath(); if (fill) { g.fillStyle = fill; g.fill(); } if (stroke) { g.strokeStyle = stroke; g.stroke(); } };
  // 바닥 + 뒤쪽 벽(보는 쪽에서 먼 면)
  poly([P(0, 0, 0), P(L, 0, 0), P(L, W, 0), P(0, W, 0)], "#f3f4f6", "#4d5560");
  const walls = [[[0, 0, 0], [L, 0, 0], [L, 0, H], [0, 0, H], [0, -1, 0]], [[0, W, 0], [L, W, 0], [L, W, H], [0, W, H], [0, 1, 0]],
                 [[0, 0, 0], [0, W, 0], [0, W, H], [0, 0, H], [-1, 0, 0]], [[L, 0, 0], [L, W, 0], [L, W, H], [L, 0, H], [1, 0, 0]]];
  const facing = (n) => { const y1 = n[0] * sy + n[1] * cy; return -y1 * cp + n[2] * sp; };
  g.lineWidth = 1;
  for (const w of walls) if (facing(w[4]) < 0) poly(w.slice(0, 4).map((c) => P(...c)), "rgba(230,232,235,0.55)", "#9aa1aa");
  // 물건: 중심 깊이 순서(먼 것 먼저)로, 보이는 면만 음영
  const faces = (x0, y0, z0, x1, y1, z1) => [
    [[[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], [0, 0, 1], 1.0],
    [[[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]], [0, -1, 0], 0.78],
    [[[x0, y1, z0], [x1, y1, z0], [x1, y1, z1], [x0, y1, z1]], [0, 1, 0], 0.78],
    [[[x0, y0, z0], [x0, y1, z0], [x0, y1, z1], [x0, y0, z1]], [-1, 0, 0], 0.66],
    [[[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]], [1, 0, 0], 0.66]];
  items.sort((a, b) => P(a.pos_mm[0] + a.size_mm[0] / 2, a.pos_mm[1] + a.size_mm[1] / 2, a.pos_mm[2] + a.size_mm[2] / 2)[2]
                     - P(b.pos_mm[0] + b.size_mm[0] / 2, b.pos_mm[1] + b.size_mm[1] / 2, b.pos_mm[2] + b.size_mm[2] / 2)[2]);
  for (const it of items) {
    const [x, y, z] = it.pos_mm, [w, d, h] = it.size_mm, rgb = ITEM_RGB[it.state] || ITEM_RGB.wait;
    const alpha = it.state === "wait" ? 0.75 : 0.95;
    for (const [pts, n, k] of faces(x, y, z, x + w, y + d, z + h)) {
      if (facing(n) <= 0) continue;
      poly(pts.map((c) => P(...c)), `rgba(${rgb.map((v) => Math.round(v * k)).join(",")},${alpha})`, "rgba(255,255,255,0.9)");
    }
    const t = S(P(x + w / 2, y + d / 2, z + h));
    g.fillStyle = it.state === "wait" ? "#1f242b" : "#fff"; g.font = "bold 12px sans-serif";
    g.fillText(String(it.n), t[0], t[1] + 4);
  }
  // 앞쪽 벽(보는 쪽) 테두리만 물건 위에 · 윗선
  g.lineWidth = 1.5;
  for (const w of walls) if (facing(w[4]) >= 0) poly(w.slice(0, 4).map((c) => P(...c)), null, "#4d5560");
  poly([P(0, 0, H), P(L, 0, H), P(L, W, H), P(0, W, H)], null, "#4d5560");
  // 원점 · 축 이름: 바닥 가운데에서 바깥쪽으로 밀어 물건과 안 겹치게
  const c0 = S(P(L / 2, W / 2, 0));
  const label = (txt, q) => { let dx = q[0] - c0[0], dy = q[1] - c0[1]; const n = Math.hypot(dx, dy) || 1;
    const tx = q[0] + dx / n * 18, ty = q[1] + dy / n * 18 + 4;
    g.lineWidth = 3; g.strokeStyle = "#fff"; g.strokeText(txt, tx, ty); g.fillText(txt, tx, ty); };
  g.fillStyle = "#6b737e"; g.font = "11px sans-serif";
  label("원점", S(P(0, 0, 0)));
  label(`x ${Math.round(L)} mm`, S(P(L / 2, 0, 0)));
  label(`y ${Math.round(W)} mm`, S(P(0, W / 2, 0)));
}
(() => {
  const cv = $("boxCanvas");
  if (!cv) return;
  cv.addEventListener("pointerdown", (e) => { view3.drag = [e.clientX, e.clientY, view3.yaw, view3.pitch]; cv.setPointerCapture(e.pointerId); });
  cv.addEventListener("pointermove", (e) => {
    const d = view3.drag; if (!d) return;
    view3.yaw = d[2] + (e.clientX - d[0]) * 0.01;
    view3.pitch = Math.max(0.05, Math.min(Math.PI / 2, d[3] + (e.clientY - d[1]) * 0.01));
    draw3d();
  });
  const up = () => { view3.drag = null; };
  cv.addEventListener("pointerup", up); cv.addEventListener("pointercancel", up);
  $("box3dTop").onclick = () => { view3.yaw = 0; view3.pitch = Math.PI / 2; draw3d(); };
  $("box3dIso").onclick = () => { view3.yaw = -0.6; view3.pitch = 0.75; draw3d(); };
  window.addEventListener("resize", draw3d);
})();

function mode(s) {
  const m = s.mode || {}, eff = s.effective_mode || "NO_SIGNAL";
  const b = $("bigMode");
  b.className = `bigmode ${eff}`;
  b.innerHTML = `${MODE_KO[eff] || eff}<small>${esc(eff)}${s.moving_ok ? " · 움직여도 됨" : " · 동작 멈춤"}</small>`;
  const sp = m.alive && eff !== "NO_SIGNAL" ? (["CONTINUE", "SLOW"].includes(eff) ? m.max_speed ?? 1 : 0) : 0;
  $("speedBar").style.width = `${Math.round(sp * 100)}%`;
  $("speedBar").style.background = sp >= 1 ? "var(--ok)" : sp > 0 ? "var(--warn)" : "var(--err)";
  $("speedTxt").textContent = `속도 상한 ${Math.round(sp * 100)}%`;
  $("modeAge").textContent = m.age_s == null ? "" : `ttl ${m.ttl ?? "-"}s · ${m.age_s}s 전`;
  const v = s.verdict;
  $("verdictTxt").textContent = v ? `마지막 판정: ${MODE_KO[v.mode] || v.mode}${v.reason ? " — " + v.reason : ""}${v.item_id ? ` (${v.item_id})` : ""}` : "판정 기록 없음";
  const d = s.decision;
  $("decisionTxt").textContent = d ? `정책 판단: ${d.action} (${d.by || "?"})${d.reason ? " — " + d.reason : ""}` : "";
}

function safety(s) {
  const a = s.actions || {}, sf = s.safety || {};
  const on = sf.stage || sf.input === "stop";
  $("safetyCard").classList.toggle("on", on);
  $("safetyTxt").textContent = sf.input === "release" && sf.stage ? "해제됨 · 재개 승인을 기다립니다"
    : on ? "안전 정지가 걸려 있습니다" : s.needs_human ? "사람 확인 · 재개 승인을 기다립니다" : "걸린 안전 정지 없음";
  $("safeRelease").disabled = !a.release;
  $("resumeBtn").disabled = !a.resume;
  $("boxOkBtn").disabled = !a.box_ok;
}

let shown = 0;
function log(entries) {
  const ol = $("log");
  for (const e of entries) {
    if (e.seq <= shown) continue;
    shown = e.seq;
    const li = document.createElement("li");
    li.className = e.level;
    const t = new Date(e.wall * 1000).toLocaleTimeString("ko-KR", { hour12: false });
    li.innerHTML = `<time>${t}</time><span class="k">${KIND_KO[e.kind] || e.kind}</span><span>${esc(e.text)}</span>`;
    ol.prepend(li);
  }
  while (ol.children.length > 300) ol.lastChild.remove();
}

// ------------------------------------------------------------------ 버튼
$("stopBtn").onclick = () => post("api/pause").then((r) => r && toast("일시 정지: speedl 0 · 재개 승인을 기다립니다"));
$("cancelBtn").onclick = () => { if (confirm("이 주문을 취소할까요? (다시 하려면 새 주문)")) post("api/cancel").then((r) => r && toast("주문 취소")); };
$("safeStop").onclick = () => post("api/safety", { cmd: "stop" });
$("safeRelease").onclick = () => post("api/safety", { cmd: "release" });
$("resumeBtn").onclick = () => post("api/resume");
$("boxOkBtn").onclick = () => post("api/box_ok");
$("logClear").onclick = () => { $("log").innerHTML = ""; };
connect();
if (["work", "struct", "dev"].includes(location.hash.slice(1))) goTab(location.hash.slice(1));

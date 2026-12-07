// 개발자 탭: 원인 카드 (멈춤 사건 · MongoDB) · 부분별(인식 · 상황판단 · 계획 · 동작 · 자원) 숫자 타일 + 60 s 그래프 · 수동 조작.
// 진단은 노드 /looping/diag (0.5 s) 를 화면 서버가 쌓은 것 (/api/dev/diag). 기준선은 튜닝 값.
"use strict";
(() => {
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
  const get = (d, p) => p.split(".").reduce((o, k) => (o == null ? undefined : o[k]), d);
  const num = (v, n = 2) => (typeof v === "number" && isFinite(v) ? v.toFixed(n) : "-");
  const hms = (t) => new Date(t * 1000).toLocaleTimeString("ko-KR", { hour12: false });
  const len3 = (v) => (Array.isArray(v) && v.every((x) => typeof x === "number") ? Math.hypot(v[0], v[1], v[2]) : null);

  // 부분별 [이름, 값 꺼내기, 단위, 나쁨 기준(넘으면 빨강) | null, 그래프?]
  const PARTS = {
    perc: [
      ["장면 나이", (d) => get(d, "perc.scene_age_s"), "s", 0.5, true],
      ["지연 (찍음→판단)", (d) => get(d, "perc.latency_s"), "s", null, true],
      ["장면 넣기 최대", (d) => get(d, "perc.feed_max_ms"), "ms", 67, true],
      ["프레임 (0.5 s)", (d) => get(d, "perc.frames"), "", null, true],
      ["오래돼 버림", (d) => get(d, "perc.skipped_old"), "", null, false],
      ["덮어씀 (밀림)", (d) => get(d, "perc.overwritten"), "", null, true],
      ["추적 수", (d) => get(d, "perc.tracks"), "", null, false],
    ],
    judge: [
      ["로봇 자세 나이", (d) => get(d, "judge.pose_age_s"), "s", 0.2, true],
      ["지휘 주기 최대", (d) => get(d, "loop.tick_max_ms"), "ms", 200, true],
      ["단계", (d) => get(d, "judge.stage"), "", null, false],
      ["판정", (d) => get(d, "judge.mode"), "", null, false],
      ["내려가는 중", (d) => get(d, "judge.descending"), "", null, false],
    ],
    plan: [
      ["계획 판", (d) => get(d, "plan.version"), "", null, false],
      ["지금 물건", (d) => get(d, "plan.item"), "", null, false],
      ["시점 이동 (주문)", (d) => get(d, "plan.looks_order"), "", null, true],
      ["위치 확인 불가", (d) => (get(d, "plan.unconfirmed") || []).length, "", 0.5, false],
    ],
    motion: [
      ["목표까지", (d) => get(d, "motion.dist"), "mm", null, true],
      ["요청 속도", (d) => len3(get(d, "motion.v_req")), "mm/s", null, true],
      ["보낸 속도", (d) => len3(get(d, "motion.v_sent")), "mm/s", null, true],
      ["손끝 z", (d) => (get(d, "motion.tip") || [])[2], "mm", null, true],
      ["그리퍼 읽기", (d) => get(d, "motion.grip_read_ms"), "ms", 200, true],
      ["기술 · 구간", (d) => [get(d, "motion.skill"), get(d, "motion.seg")].filter(Boolean).join(" · ") || "-", "", null, false],
      ["제어권", (d) => get(d, "motion.owner"), "", null, false],
      ["멈춤 래치", (d) => get(d, "motion.stopped"), "", null, false],
      ["듦 · 폭", (d) => `${get(d, "motion.holding") ? "듦" : "빔"} · ${num(get(d, "motion.width"), 0)}`, "", null, false],
    ],
    res: [
      ["CPU", (d) => d.cpu, "%", 90, true],
      ["메모리", (d) => d.mem, "%", 90, true],
      ["GPU", (d) => get(d, "gpu.util"), "%", 95, true],
      ["GPU 메모리", (d) => get(d, "gpu.mem_used_mb"), "MB", null, true],
      ["루프 노드 CPU", (d) => d.node_cpu, "%", null, true],
      ["루프 노드 메모리", (d) => d.node_rss_mb, "MB", null, false],
    ],
  };

  let sub = "perc", pin = sessionStorage.getItem("loopDevPin") || "", authed = false;
  let diag = [], res = [], lastT = 0, lastR = 0, selInc = null, incCache = null;

  async function getJ(path) {
    const r = await fetch(path, { headers: pin ? { "X-Dev-Pin": pin } : {} });
    if (!r.ok) throw new Error(r.status);
    return r.json();
  }

  async function auth() {
    try {
      const a = await getJ("api/dev/auth");
      if (!a.pin_required) { authed = true; return; }
      if (pin) {
        const r = await fetch("api/dev/login", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ pin }) });
        authed = r.ok;
      }
    } catch (e) { authed = false; }
  }

  // ---------------------------------------------------------------- 그래프
  function plot(cv, rows, f, bad) {
    const w = cv.clientWidth || 400, h = cv.clientHeight || 110, dpr = window.devicePixelRatio || 1;
    if (cv.width !== w * dpr) { cv.width = w * dpr; cv.height = h * dpr; }
    const c = cv.getContext("2d");
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.clearRect(0, 0, w, h);
    const now = Date.now() / 1000, t0 = now - 60;
    const pts = rows.map((d) => [d.t, f(d)]).filter(([t, v]) => t >= t0 && typeof v === "number" && isFinite(v));
    let hi = Math.max(bad || 0, ...pts.map((p) => p[1]), 1e-6) * 1.1, lo = Math.min(0, ...pts.map((p) => p[1]));
    const X = (t) => ((t - t0) / 60) * w, Y = (v) => h - 4 - ((v - lo) / (hi - lo || 1)) * (h - 8);
    c.strokeStyle = "#e4e7eb"; c.lineWidth = 1;
    for (let k = 1; k < 6; k++) { c.beginPath(); c.moveTo((w * k) / 6, 0); c.lineTo((w * k) / 6, h); c.stroke(); }
    if (bad != null && bad < hi) {
      c.strokeStyle = "#b42318"; c.setLineDash([4, 4]); c.beginPath(); c.moveTo(0, Y(bad)); c.lineTo(w, Y(bad)); c.stroke(); c.setLineDash([]);
    }
    for (const it of incMarks()) {   // 멈춤 사건 시각
      if (it < t0) continue;
      c.strokeStyle = "#e07b1f"; c.beginPath(); c.moveTo(X(it), 0); c.lineTo(X(it), h); c.stroke();
    }
    c.strokeStyle = "#2f5fb3"; c.lineWidth = 1.8; c.beginPath();
    pts.forEach(([t, v], i) => (i ? c.lineTo(X(t), Y(v)) : c.moveTo(X(t), Y(v))));
    c.stroke();
    c.fillStyle = "#6b737e"; c.font = "11px ui-monospace, monospace";
    c.fillText(num(hi, hi < 10 ? 2 : 0), 4, 12); c.fillText("-60 s", 4, h - 6);
  }
  function incMarks() { return ((incCache && incCache.memory) || []).map((i) => i.wall_time); }

  function drawPart() {
    const rows = sub === "res" ? res : diag;
    const last = rows[rows.length - 1];
    $("devHint").hidden = !!last;
    $("devHint").textContent = sub === "res" ? "자원 측정 없음 (psutil · nvidia-smi)" :
      "진단 없음 — 실물 노드(world:=real, diag:=true)에서 /looping/diag 가 옵니다.";
    const items = PARTS[sub];
    $("tiles").innerHTML = items.map(([k, f, u, bad]) => {
      const v = last ? f(last) : undefined;
      const isBad = bad != null && typeof v === "number" && v > bad;
      const txt = typeof v === "number" ? num(v, Math.abs(v) >= 100 ? 0 : 2) : (v === true ? "예" : v === false ? "아니오" : esc(v ?? "-"));
      return `<div class="tile ${isBad ? "bad" : ""}"><div class="k">${esc(k)}${bad != null ? ` (기준 ${bad}${u})` : ""}</div><div class="v${typeof v === "number" ? "" : " txt"}">${txt}<small> ${u}</small></div></div>`;
    }).join("");
    const g = items.filter((x) => x[4]);
    const box = $("graphs");
    if (box.dataset.sub !== sub) {
      box.dataset.sub = sub;
      box.innerHTML = g.map(([k, , u], i) => `<div class="graph"><div class="k">${esc(k)} (${u || "개"})<b id="gv${i}"></b></div><canvas id="gc${i}"></canvas></div>`).join("");
    }
    g.forEach(([, f, , bad], i) => {
      plot($("gc" + i), rows, f, bad);
      const v = last ? f(last) : null;
      $("gv" + i).textContent = typeof v === "number" ? num(v) : "";
    });
  }

  // ---------------------------------------------------------------- 원인 카드
  function causeHtml(inc) {
    if (!inc) return `<span class="hint">아직 멈춤 기록이 없습니다.</span>`;
    const tr = inc.trigger || {};
    const sus = inc.suspect;
    const rank = (inc.ranked || []).map((r, i) =>
      `<li>${i + 1}. ${esc(r.label)} — 처음 ${r.first_t ? hms(r.first_t) : "-"} (${(r.first_t && inc.wall_time) ? (r.first_t - inc.wall_time).toFixed(1) + " s" : "-"}) · 값 ${esc(typeof r.value === "number" ? r.value.toFixed(2) : r.value)}</li>`).join("");
    return `<div class="hint">${hms(inc.wall_time)} · 주문 ${esc(inc.order_id || "-")} · 물건 ${esc(inc.item_id || "-")} · 계기 ${esc(tr.kind)} → ${esc(tr.to)} ${esc(tr.why)}</div>
      <div class="suspect">${sus ? "가장 먼저 나빠짐: " + esc(sus.label) : "직전 진단에서 기준을 넘은 값이 없음 (진단 없음이거나 다른 원인)"}</div>
      ${rank ? `<ol class="hint" style="margin:6px 0 0;padding-left:0;list-style:none">${rank}</ol>` : ""}`;
  }

  async function incidents() {
    try { incCache = await getJ("api/dev/incidents"); } catch (e) { return; }
    const st = incCache.db_status || {};
    const chip = $("dbChip");
    chip.hidden = st.ok !== false;
    chip.className = "chip error";
    $("dbTag").textContent = st.ok === true ? `DB 저장됨 ${st.saved}건` : st.ok === false ? `DB 안 됨: ${st.why}` : `DB: ${st.why || "-"}`;
    const mem = incCache.memory || [], dbRows = (incCache.db || []).filter((r) => !mem.some((m) => m.incident_id === r.incident_id));
    const all = [...mem.map((r) => ({ ...r, src: "지금" })), ...dbRows.map((r) => ({ ...r, src: "DB" }))];
    if (!selInc && all.length) selInc = all[0].incident_id;
    const cur = all.find((r) => r.incident_id === selInc);
    $("causeNow").innerHTML = causeHtml(cur);
    $("incList").innerHTML = all.slice(0, 70).map((r) => `<li data-id="${esc(r.incident_id)}" class="${r.incident_id === selInc ? "sel" : ""}">
      <span class="t">${hms(r.wall_time)}</span><span class="hint">${r.src}</span>
      <span>${esc((r.trigger || {}).to)} · ${esc((r.suspect || {}).label || "원인 못 찾음")}</span></li>`).join("");
    for (const li of $("incList").children) li.onclick = () => { selInc = li.dataset.id; incidents(); };
  }

  // ---------------------------------------------------------------- 수동 조작
  async function manual(cmd) {
    const msg = { home: "홈 [0, 0, 90, 0, 90, 0] 으로 움직입니다. 주변을 비웠나요?", teach_on: "로봇을 멈추고 수동 모드로 바꿉니다. 계속할까요?", teach_off: "자동 모드로 돌아갑니다." }[cmd];
    if (cmd !== "teach_off" && !confirm(msg)) return;
    const r = await fetch("api/dev/manual", { method: "POST", headers: { "Content-Type": "application/json", ...(pin ? { "X-Dev-Pin": pin } : {}) }, body: JSON.stringify({ cmd }) });
    const d = await r.json().catch(() => ({}));
    if (typeof toast === "function") toast(r.ok ? `보냄: ${cmd}` : (d.detail || `실패 (${r.status})`));
  }
  $("homeBtn").onclick = () => manual("home");
  $("teachOnBtn").onclick = () => manual("teach_on");
  $("teachOffBtn").onclick = () => manual("teach_off");
  $("openBtn").onclick = () => manual("open");
  window.onLoopState.push((s) => {
    const a = s.actions || {}, m = s.manual || {};
    $("homeBtn").disabled = !a.home; $("teachOnBtn").disabled = !a.teach_on; $("teachOffBtn").disabled = !a.teach_off; $("openBtn").disabled = !a.open;
    const latched = (s.safety || {}).input === "stop";
    $("manualTxt").textContent = latched ? "안전 정지 걸림 — 작업 탭 '안전' 칸의 해제를 먼저 누르세요"
      : m.last ? `${m.ok ? "됨" : "안 됨"} · ${m.last}` : "";
    $("homeBtn").title = latched ? "안전 정지 해제 뒤에 누를 수 있습니다" : "관절 [0, 0, 90, 0, 90, 0] 로 movej (낮으면 먼저 위로)";
  });

  // ---------------------------------------------------------------- 돌리기
  for (const b of document.querySelectorAll(".subtabs button")) {
    b.onclick = () => {
      sub = b.dataset.sub;
      for (const x of document.querySelectorAll(".subtabs button")) x.toggleAttribute("aria-current", x === b);
      b.setAttribute("aria-current", "page");
      drawPart();
    };
  }
  $("pinBtn").onclick = async () => { pin = $("pinIn").value; sessionStorage.setItem("loopDevPin", pin); await auth(); show(); };

  function show() {
    $("devLogin").hidden = authed;
    $("devBody").hidden = !authed;
  }

  async function poll() {
    try {
      if (window.currentTab() === "dev" && authed) {
        const d = await getJ(`api/dev/diag?since=${lastT}`);
        diag = diag.concat(d.series || []).filter((x) => x.t > Date.now() / 1000 - 65);
        if (diag.length) lastT = diag[diag.length - 1].t;
        const r = await getJ(`api/dev/resources?since=${lastR}`);
        res = res.concat(r.series || []).filter((x) => x.t > Date.now() / 1000 - 65);
        if (res.length) lastR = res[res.length - 1].t;
        drawPart();
        if (!poll.n || poll.n % 3 === 0) incidents();
        poll.n = (poll.n || 0) + 1;
      }
    } catch (e) { /* 서버 끊김: 다음 주기에 */ }
    setTimeout(poll, 1000);
  }

  window.addEventListener("looptab", async (e) => {
    if (e.detail !== "dev") return;
    await auth(); show(); poll.n = 0;
  });
  auth().then(show);
  poll();
})();

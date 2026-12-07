// 구조 탭: /api/flow 정의(ui/flow.py)로 지휘 단계 SVG 를 그리고, 상태(stage) · 기록(stage 사건)으로 불을 켠다.
"use strict";
(() => {
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
  const W = 116, H = 46;
  let F = null, lastKey = "", hotEdge = "", seen = 0;
  const trans = [];   // 최근 단계 바뀜 {wall, text}
  const recent = [];  // 최근 기록 문장 (사다리 칸 고르기)

  async function load() {
    try { F = await (await fetch("api/flow")).json(); draw(); } catch (e) { setTimeout(load, 3000); }
  }

  function anchor(a, b) {        // a 상자 가장자리에서 b 쪽으로
    const dx = b.x - a.x, dy = b.y - a.y;
    const sx = Math.abs(dx) * H > Math.abs(dy) * W ? W / 2 / Math.abs(dx || 1) : H / 2 / Math.abs(dy || 1);
    return [a.x + dx * sx, a.y + dy * sx];
  }

  function draw(stage) {
    if (!F) return;
    const N = Object.fromEntries(F.nodes.map((n) => [n.id, n]));
    const pairs = new Set();
    const edges = F.edges.map((e) => {
      const a = N[e.from], b = N[e.to];
      const back = pairs.has(`${e.to}>${e.from}`); pairs.add(`${e.from}>${e.to}`);
      const [x1, y1] = anchor(a, b), [x2, y2] = anchor(b, a);
      const mx = (x1 + x2) / 2 + (back ? 0 : (y2 - y1) * 0.12), my = (y1 + y2) / 2 + (back ? 18 : -(x2 - x1) * 0.12);
      const hot = hotEdge === `${e.from}>${e.to}` ? " hot" : "";
      return `<g class="edge${hot}"><path d="M${x1},${y1} Q${mx},${my} ${x2},${y2}"/><text x="${mx}" y="${my - 4}">${esc(e.label)}</text></g>`;
    });
    const nodes = F.nodes.map((n) => `<g class="node ${n.group}${n.id === stage ? " now" : ""}">
      <rect x="${n.x - W / 2}" y="${n.y - H / 2}" width="${W}" height="${H}" rx="10"/>
      <text x="${n.x}" y="${n.y - 7}">${esc(n.label)}</text>
      <text x="${n.x}" y="${n.y + 12}" style="font-size:10px;fill:#6b737e">${n.id}</text></g>`);
    $("flowSvg").innerHTML = `<defs><marker id="arr" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="#9aa1ab"/></marker></defs>` + edges.join("") + nodes.join("");
  }

  function ladder(s) {
    if (!F) return;
    const notes = recent.join(" ");
    const on = s.stage === F.ladder_at;
    $("ladder").innerHTML = `<b class="hint">다시 찾기 사다리 (${F.ladder_at})</b>` +
      F.ladder.map((l) => `<span class="${on && notes.includes(l.match) ? "on" : ""}">${esc(l.label)}</span>`).join("<span class=hint>→</span>");
  }

  function onState(s) {
    for (const e of s.log || []) {
      if (e.seq <= seen) continue;
      seen = e.seq;
      recent.push(e.text || ""); if (recent.length > 8) recent.shift();
      const m = e.kind === "stage" && /^(\w+) → (\w+)/.exec(e.text || "");
      if (m) {
        hotEdge = `${m[1]}>${m[2]}`;
        trans.unshift({ wall: e.wall, text: e.text });
        if (trans.length > 30) trans.pop();
      }
    }
    if (window.currentTab() !== "struct") return;
    const key = `${s.stage}|${hotEdge}|${trans.length ? trans[0].wall : 0}`;
    if (key !== lastKey) {
      lastKey = key;
      draw(s.stage);
      $("flowNow").textContent = s.stage + (s.stage_why ? ` · ${s.stage_why}` : "");
      $("flowLog").innerHTML = trans.map((t) => `<li><time>${new Date(t.wall * 1000).toLocaleTimeString("ko-KR", { hour12: false })}</time><span>${esc(t.text)}</span></li>`).join("");
    }
    ladder(s);
  }

  window.onLoopState.push(onState);
  window.addEventListener("looptab", () => { lastKey = ""; });
  load();
})();

// 손목 카메라(MJPEG) · BASE 포인트클라우드 보기. 보기만 하고 아무것도 보내지 않는다.
// 클라우드 데이터: /api/cloud → {t, n, table_z, tcp, labels, data(base64)}, 점마다 10 byte
//   (x, y, z int16 mm, r, g, b uint8, label int8 — packing_looping/vision/cloud.py REC)
(() => {
  const $ = (id) => document.getElementById(id);
  const LABEL_COLORS = [[80, 200, 80], [60, 160, 255], [255, 200, 60], [255, 90, 200], [40, 220, 200], [160, 90, 255]];

  // ---------------------------------------------------------------- 카메라
  const img = $("camImg"), empty = $("camEmpty"), camTag = $("camTag"), toggle = $("camToggle");
  let camOn = true, camRetry = 0;
  function startCam() { img.src = "api/camera.mjpg?" + Date.now(); }
  function stopCam() { img.removeAttribute("src"); }
  img.addEventListener("load", () => { img.hidden = false; empty.hidden = true; });
  img.addEventListener("error", () => { img.hidden = true; empty.hidden = false; if (camOn) setTimeout(startCam, 2000); });
  toggle.addEventListener("click", () => {
    camOn = !camOn; toggle.textContent = camOn ? "멈춤" : "다시 보기";
    camOn ? startCam() : stopCam();
  });

  // ---------------------------------------------------------------- 포인트클라우드
  const cv = $("cloudCv"), ctx = cv.getContext("2d"), cloudTag = $("cloudTag"), info = $("cloudInfo");
  let pts = null, meta = null, lastT = null;
  let yaw = -0.6, pitch = 0.9, zoom = 1.0, colorMode = "rgb";
  const VIEWS = { top: [0, Math.PI / 2 - 0.001], side: [0, 0.05], iso: [-0.6, 0.9] };

  function decode(p) {
    const bin = atob(p.data), n = p.n, dv = new DataView(new ArrayBuffer(bin.length));
    for (let i = 0; i < bin.length; i++) dv.setUint8(i, bin.charCodeAt(i));
    const out = new Array(n);
    for (let i = 0; i < n; i++) {
      const o = i * 10;
      out[i] = [dv.getInt16(o, true), dv.getInt16(o + 2, true), dv.getInt16(o + 4, true),
                dv.getUint8(o + 6), dv.getUint8(o + 7), dv.getUint8(o + 8), dv.getInt8(o + 9)];
    }
    return out;
  }

  function center() {
    if (!pts || !pts.length) return [500, 0, meta ? meta.table_z : 0];
    let sx = 0, sy = 0, sz = 0;
    for (const p of pts) { sx += p[0]; sy += p[1]; sz += p[2]; }
    return [sx / pts.length, sy / pts.length, sz / pts.length];
  }

  function project(c, cy, sy, cp, sp, s, W, H) {
    // BASE (mm) → 화면: z 축 둘레 yaw, 그다음 수평축 둘레 pitch (위에서 내려다보는 쪽이 +)
    return (x, y, z) => {
      const dx = x - c[0], dy = y - c[1], dz = z - c[2];
      const rx = dx * cy - dy * sy, ry = dx * sy + dy * cy;
      const u = rx, v = ry * sp - dz * cp, depth = ry * cp + dz * sp;
      return [W / 2 + u * s, H / 2 + v * s, depth];
    };
  }

  function draw() {
    const W = cv.width, H = cv.height;
    ctx.fillStyle = "#1d2126"; ctx.fillRect(0, 0, W, H);
    if (!pts) return;
    const c = center(), s = 0.9 * zoom;
    const P = project(c, Math.cos(yaw), Math.sin(yaw), Math.cos(pitch), Math.sin(pitch), s, W, H);
    // 작업대 판 (설정 높이)
    if (meta) {
      const z = meta.table_z, r = 250;
      const q = [[c[0] - r, c[1] - r], [c[0] + r, c[1] - r], [c[0] + r, c[1] + r], [c[0] - r, c[1] + r]].map(([x, y]) => P(x, y, z));
      ctx.fillStyle = "rgba(160,170,180,0.12)"; ctx.strokeStyle = "rgba(160,170,180,0.5)";
      ctx.beginPath(); q.forEach(([u, v], i) => (i ? ctx.lineTo(u, v) : ctx.moveTo(u, v))); ctx.closePath(); ctx.fill(); ctx.stroke();
      // BASE 축 (x 빨강 · y 초록, 100 mm)
      const o = P(c[0], c[1], z);
      [[[100, 0], "#e05a4f"], [[0, 100], "#5fbf6a"]].forEach(([[ax, ay], col]) => {
        const e = P(c[0] + ax, c[1] + ay, z);
        ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(e[0], e[1]); ctx.stroke();
      });
      ctx.lineWidth = 1;
    }
    // 점 (먼 것부터)
    const proj = pts.map((p) => [P(p[0], p[1], p[2]), p]);
    proj.sort((a, b) => a[0][2] - b[0][2]);
    for (const [[u, v], p] of proj) {
      let r = p[3], g = p[4], b = p[5];
      if (colorMode === "label") {
        if (p[6] >= 0) [r, g, b] = LABEL_COLORS[p[6] % LABEL_COLORS.length];
        else { const k = Math.max(0, Math.min(1, (p[2] - meta.table_z) / 120)); r = g = b = 90 + 120 * k; }
      } else if (colorMode === "height") {
        const k = Math.max(0, Math.min(1, (p[2] - meta.table_z) / 120));
        r = 40 + 215 * k; g = 120 + 80 * (1 - Math.abs(k - 0.5) * 2); b = 255 - 215 * k;
      }
      ctx.fillStyle = `rgb(${r | 0},${g | 0},${b | 0})`;
      ctx.fillRect(u - 1, v - 1, p[6] >= 0 ? 3 : 2, p[6] >= 0 ? 3 : 2);
    }
    // 손끝 (TCP)
    if (meta && meta.tcp) {
      const [u, v] = P(meta.tcp[0], meta.tcp[1], meta.tcp[2]);
      ctx.fillStyle = "#e07b1f"; ctx.beginPath(); ctx.arc(u, v, 5, 0, 2 * Math.PI); ctx.fill();
    }
  }

  async function pull() {
    try {
      const r = await fetch("api/cloud", { cache: "no-store" });
      if (r.ok) {
        const p = await r.json();
        if (p.t !== lastT) {
          lastT = p.t; meta = p; pts = decode(p);
          const names = (p.labels || []).map((l, i) => `${i}:${l.name} ${l.conf}${l.ok ? "" : " (뺌)"}`).join(" · ");
          info.textContent = `점 ${p.n}개 · 손끝 (${p.tcp.map((v) => v.toFixed(0)).join(", ")}) · 검출 ${names || "없음"}`;
          draw();
        }
      }
      const st = await (await fetch("api/vision", { cache: "no-store" })).json();
      const tag = (el, has, age) => {
        el.className = "tag " + (has ? (age < 3 ? "live" : "old") : "");
        el.textContent = has ? (age < 3 ? "실시간" : `${age.toFixed(0)} s 전`) : "없음";
      };
      tag(camTag, st.image, st.image_age_s); tag(cloudTag, st.cloud, st.cloud_age_s);
      // 영상이 없을 때 연 MJPEG 연결은 load · error 둘 다 안 나고 빈 채로 남는다 → 서버에 영상이 생겼는데
      // 화면이 아직 비어 있으면 다시 연결 (5 s 에 한 번까지)
      if (camOn && st.image && st.image_age_s < 3 && img.hidden && Date.now() - camRetry > 5000) {
        camRetry = Date.now(); startCam();
      }
    } catch (e) { /* 서버 재시작 중: 다음 주기에 다시 */ }
  }

  // 끌어서 돌리기 · 휠 확대
  let drag = null;
  cv.addEventListener("pointerdown", (e) => { drag = [e.clientX, e.clientY, yaw, pitch]; cv.setPointerCapture(e.pointerId); });
  cv.addEventListener("pointermove", (e) => {
    if (!drag) return;
    yaw = drag[2] + (e.clientX - drag[0]) * 0.01;
    pitch = Math.max(0.02, Math.min(Math.PI / 2 - 0.001, drag[3] + (e.clientY - drag[1]) * 0.01));
    draw();
  });
  cv.addEventListener("pointerup", () => { drag = null; });
  cv.addEventListener("wheel", (e) => { e.preventDefault(); zoom = Math.max(0.2, Math.min(8, zoom * (e.deltaY < 0 ? 1.15 : 1 / 1.15))); draw(); }, { passive: false });
  document.querySelectorAll("[data-view]").forEach((b) => b.addEventListener("click", () => { [yaw, pitch] = VIEWS[b.dataset.view]; draw(); }));
  const MODES = [["rgb", "색: 영상"], ["label", "색: 검출"], ["height", "색: 높이"]];
  $("cloudColor").addEventListener("click", (e) => {
    const i = (MODES.findIndex(([m]) => m === colorMode) + 1) % MODES.length;
    colorMode = MODES[i][0]; e.target.textContent = MODES[i][1]; draw();
  });

  startCam();
  pull();
  setInterval(pull, 1000);
})();

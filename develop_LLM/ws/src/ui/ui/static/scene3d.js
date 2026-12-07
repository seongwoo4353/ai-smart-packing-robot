// UI 3D 화면 (2026-11-29 통합, 1단계): 인식 장면(포인트클라우드 · YOLO 3D 상자) + 적재 계획 + 개략 경로
// 좌표: 로봇 BASE mm, z 위. 데이터: /api/state 의 scene · plan.view3d · progress, 점은 /api/scene/points
// three.js r160 (MIT, static/THREE_LICENSE.txt). index.html 의 importmap 이 "three" 를 /static/three.module.min.js 로 연결
import * as THREE from "three";
import { OrbitControls } from "/static/OrbitControls.js";

const CLASS_TO_PID = { pepero_almond: "P001", peppero_almond: "P001", OREO_original: "P002", jelly_red: "P003", pie: "P004" };
const PID_COLOR = { P001: 0xc8463a, P002: 0x2f55a4, P003: 0xd9609a, P004: 0xa8783c, icepack: 0x4fb3c8 };
const NAMES = { P001: "빼빼로", P002: "오레오", P003: "마이쮸", P004: "몽쉘", icepack: "아이스팩" };
const colorOf = (pid) => PID_COLOR[pid] ?? 0x5a9a5a;

const el = document.getElementById("view3d");
const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(window.devicePixelRatio || 1);
el.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xeceef1);   // 밝은 회색 (2026-12-01 구조 화면 개편, 예전 0x151b22)
const camera = new THREE.PerspectiveCamera(45, 1, 5, 20000);
camera.up.set(0, 0, 1);
camera.position.set(-250, -650, 650);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(500, -100, 40);
controls.enableDamping = true;
scene.add(new THREE.AmbientLight(0xffffff, 0.85));
const sun = new THREE.DirectionalLight(0xffffff, 0.6);
sun.position.set(-300, -400, 900);
scene.add(sun);

// 바닥 격자 (작업면, 100 mm 칸) · 로봇 베이스 축
const grid = new THREE.GridHelper(1400, 14, 0x9aa1ab, 0xd0d4d9);
grid.rotation.x = Math.PI / 2;
grid.position.set(500, 0, 0);
scene.add(grid);
const axes = new THREE.AxesHelper(120);
scene.add(axes);

const layers = {
  points: new THREE.Group(), objects: new THREE.Group(), plan: new THREE.Group(), path: new THREE.Group(),
};
Object.values(layers).forEach((g) => scene.add(g));

function label(text, color = "#1c2430", size = 26) {
  const c = document.createElement("canvas"), ctx = c.getContext("2d");
  ctx.font = `bold ${size}px sans-serif`;
  const w = Math.ceil(ctx.measureText(text).width) + 16;
  c.width = w; c.height = size + 14;
  ctx.font = `bold ${size}px sans-serif`;
  ctx.fillStyle = "rgba(255,255,255,0.85)"; ctx.fillRect(0, 0, w, c.height);
  ctx.fillStyle = color; ctx.textBaseline = "middle"; ctx.fillText(text, 8, c.height / 2);
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthTest: false }));
  s.scale.set(w * 0.9, c.height * 0.9, 1);
  s.renderOrder = 10;
  return s;
}

function clear(g) {
  while (g.children.length) {
    const o = g.children.pop();
    o.traverse((m) => { m.geometry?.dispose?.(); if (m.material) { m.material.map?.dispose?.(); m.material.dispose?.(); } });
  }
}

// 바닥 중심 (x, y, z_bottom), 크기 (sx, sy, sz), yaw 도 → 상자 메시 · 테두리
function boxAt(bottom, size, yawDeg, color, { opacity = 0.55, wire = false, dashed = false } = {}) {
  const geo = new THREE.BoxGeometry(size[0], size[1], size[2]);
  const grp = new THREE.Group();
  if (!wire) {
    grp.add(new THREE.Mesh(geo, new THREE.MeshLambertMaterial({ color, transparent: opacity < 1, opacity })));
  }
  const edgeMat = dashed ? new THREE.LineDashedMaterial({ color, dashSize: 8, gapSize: 6 })
                         : new THREE.LineBasicMaterial({ color: wire ? color : 0x5a636e });
  const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geo), edgeMat);
  if (dashed) edges.computeLineDistances();
  grp.add(edges);
  grp.position.set(bottom[0], bottom[1], bottom[2] + size[2] / 2);
  grp.rotation.z = THREE.MathUtils.degToRad(yawDeg || 0);
  return grp;
}

// ---------------------------------------------------------------- 인식 장면
let sceneSeq = null;
async function loadPoints(meta) {
  clear(layers.points);
  if (!meta || !meta.n_points) return;
  const r = await fetch("/api/scene/points");
  if (!r.ok) return;
  const buf = await r.arrayBuffer(), n = meta.n_points;
  if (buf.byteLength !== n * 15) return;
  const xyz = new Float32Array(buf, 0, n * 3);
  const rgb = new Uint8Array(buf, n * 12, n * 3);
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(xyz), 3));
  g.setAttribute("color", new THREE.BufferAttribute(new Uint8Array(rgb), 3, true));
  layers.points.add(new THREE.Points(g, new THREE.PointsMaterial({ size: 3.2, vertexColors: true, sizeAttenuation: true })));
}

function drawObjects(meta) {
  clear(layers.objects);
  for (const o of meta?.objects || []) {
    const pid = CLASS_TO_PID[o.class_name] || o.product_id;
    const col = o.accepted ? 0x1e8a4c : 0xc2372f;
    layers.objects.add(boxAt(o.center_mm, o.size_mm, o.yaw_deg, col, { wire: true }));
    const name = NAMES[pid] || o.class_name;
    const t = label(`${name} ${(o.confidence || 0).toFixed(2)}${o.accepted ? "" : " ✘ " + (o.reason || "")}`,
                    o.accepted ? "#1e6a3c" : "#b0302a", 22);
    t.position.set(o.center_mm[0], o.center_mm[1], o.center_mm[2] + o.size_mm[2] + 28);
    layers.objects.add(t);
  }
}

// ---------------------------------------------------------------- 적재 계획 · 경로
let planKey = null, planItems = [], pathLines = [], mover = null, playing = null;
function drawPlan(plan, hasScene) {
  clear(layers.plan); clear(layers.path); pathLines = []; mover = null;
  const v = plan?.view3d;
  planItems = v ? v.items : [];
  if (!v) return;
  const b = v.box, inner = b.inner_mm;
  // 상자: 안쪽 크기 테두리 (원점 = 안쪽 바닥 최소 꼭짓점, yaw)
  const boxGrp = new THREE.Group();
  const shell = boxAt([inner[0] / 2, inner[1] / 2, 0], inner, 0, 0x8fb4f5, { wire: true });
  boxGrp.add(shell);
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(inner[0], inner[1]),
                               new THREE.MeshBasicMaterial({ color: 0xc9a46b, transparent: true, opacity: 0.35, side: THREE.DoubleSide }));
  floor.position.set(inner[0] / 2, inner[1] / 2, 0.5);
  boxGrp.add(floor);
  boxGrp.position.set(...b.origin_mm);
  boxGrp.rotation.z = THREE.MathUtils.degToRad(b.yaw_deg);
  layers.plan.add(boxGrp);
  const tag = label(`${plan.box_label} 상자 ${inner.map(Math.round).join("×")}`, "#4a525c", 22);
  const tp = new THREE.Vector3(inner[0] / 2, inner[1] / 2, inner[2] + 40).applyAxisAngle(new THREE.Vector3(0, 0, 1),
                                                                                         THREE.MathUtils.degToRad(b.yaw_deg));
  tag.position.set(b.origin_mm[0] + tp.x, b.origin_mm[1] + tp.y, b.origin_mm[2] + tp.z);
  layers.plan.add(tag);

  for (const it of v.items) {
    const col = colorOf(it.product_id);
    const placed = boxAt(it.place_mm, it.place_size_mm, it.place_yaw_deg, col, { opacity: 0.75 });
    placed.userData = { seq: it.seq, id: it.instance_id, kind: "placed" };
    layers.plan.add(placed);
    const n = label(String(it.seq), "#" + col.toString(16).padStart(6, "0"), 30);
    n.position.set(it.place_mm[0], it.place_mm[1], it.place_mm[2] + it.place_size_mm[2] + 18);
    layers.plan.add(n);
    // 집을 자리: 인식 장면이 없을 때만 점선 상자로 (있으면 인식 상자가 보임)
    if (it.pick_mm && !hasScene) {
      const bottom = [it.pick_mm[0], it.pick_mm[1], it.pick_mm[2] - it.pick_size_mm[2] / 2];
      layers.plan.add(boxAt(bottom, it.pick_size_mm, it.pick_yaw_deg, col, { wire: true, dashed: true }));
    }
    if (it.path_mm?.length) {
      const g = new THREE.BufferGeometry().setFromPoints(it.path_mm.map((p) => new THREE.Vector3(...p)));
      const line = new THREE.Line(g, new THREE.LineDashedMaterial({ color: col, dashSize: 14, gapSize: 8 }));
      line.computeLineDistances();
      line.userData = { seq: it.seq };
      layers.path.add(line);
      pathLines.push({ seq: it.seq, pts: it.path_mm.map((p) => new THREE.Vector3(...p)), line });
      const s = new THREE.Mesh(new THREE.SphereGeometry(6), new THREE.MeshBasicMaterial({ color: col }));
      s.position.set(...it.path_mm[0]);
      layers.path.add(s);
    }
  }
  mover = new THREE.Mesh(new THREE.SphereGeometry(11), new THREE.MeshBasicMaterial({ color: 0xffb000 }));
  mover.visible = false;
  layers.path.add(mover);
  const slider = document.getElementById("v3dStep");
  slider.max = String(v.items.length);
  slider.value = String(v.items.length);
  applyStep(v.items.length, null);
}

// 순서 슬라이더: k 번째까지 놓인 모습. progress 가 있으면 끝난 것 진하게 · 지금 것 강조
function applyStep(k, progress) {
  const doneIds = new Set(), cur = progress?.instance_id || "";
  if (progress) planItems.slice(0, progress.completed).forEach((i) => doneIds.add(i.instance_id));
  for (const o of layers.plan.children) {
    const d = o.userData;
    if (d?.kind !== "placed") continue;
    o.visible = d.seq <= k;
    const mesh = o.children[0];
    if (mesh?.material) mesh.material.opacity = progress ? (doneIds.has(d.id) ? 0.95 : d.id === cur ? 0.85 : 0.25) : 0.75;
    o.children[1].material.color.set(d.id === cur ? 0xffb000 : 0xc3ccd6);
  }
  for (const p of pathLines) p.line.visible = p.seq <= k;
  document.getElementById("v3dStepTxt").textContent = k >= planItems.length ? "전체" : `${k} / ${planItems.length}`;
}

function play() {
  if (!pathLines.length) return;
  const segs = [];
  for (const p of pathLines) for (let i = 0; i + 1 < p.pts.length; i++) segs.push([p.seq, p.pts[i], p.pts[i + 1]]);
  const speed = 400;                    // mm/s (화면용)
  const lens = segs.map(([, a, b]) => a.distanceTo(b)), total = lens.reduce((x, y) => x + y, 0);
  playing = { t0: performance.now(), segs, lens, total, speed };
  mover.visible = true;
}

function animatePath(now) {
  if (!playing) return;
  let d = ((now - playing.t0) / 1000) * playing.speed;
  if (d >= playing.total) { playing = null; mover.visible = false; applyStep(planItems.length, lastProgress); return; }
  for (let i = 0; i < playing.segs.length; i++) {
    if (d <= playing.lens[i]) {
      const [seq, a, b] = playing.segs[i];
      mover.position.lerpVectors(a, b, playing.lens[i] ? d / playing.lens[i] : 1);
      applyStep(seq - 1, null);          // 옮기는 중: 앞 물건까지 놓인 모습
      return;
    }
    d -= playing.lens[i];
  }
}

// ---------------------------------------------------------------- 화면 맞추기 · 갱신
let fitted = false;
function fit() {
  const box = new THREE.Box3();
  for (const k of ["points", "objects", "plan"]) if (layers[k].children.length) box.expandByObject(layers[k]);
  if (box.isEmpty()) return;
  const c = box.getCenter(new THREE.Vector3()), size = box.getSize(new THREE.Vector3()).length();
  controls.target.copy(c);
  camera.position.set(c.x - size * 0.25, c.y - size * 0.6, c.z + size * 0.5);
  fitted = true;
}

function resize() {
  const w = el.clientWidth || 600, h = el.clientHeight || 380;
  renderer.setSize(w, h, false);
  renderer.domElement.style.width = "100%"; renderer.domElement.style.height = "100%";
  camera.aspect = w / h; camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(el);
resize();

for (const k of Object.keys(layers)) {
  const cb = document.getElementById("v3d_" + k);
  if (cb) cb.onchange = () => { layers[k].visible = cb.checked; };
}
document.getElementById("v3dStep").oninput = (e) => applyStep(Number(e.target.value), null);
document.getElementById("v3dPlay").onclick = play;
document.getElementById("v3dFit").onclick = fit;

let lastProgress = null;
async function update(s) {
  const meta = s.scene;
  if (meta && meta.seq !== sceneSeq) {
    sceneSeq = meta.seq;
    await loadPoints(meta);
    drawObjects(meta);
    const img = document.getElementById("v3dImg");
    img.classList.toggle("hidden", !meta.has_image);
    if (meta.has_image) img.src = `/api/scene/image?seq=${meta.seq}`;
    document.getElementById("v3dSrc").textContent =
      `인식: ${meta.source === "mock" ? "가짜 장면" : "카메라"} · 점 ${meta.n_points.toLocaleString()} · 물건 ${(meta.objects || []).length}`;
    fitted = false;
  }
  const p = s.plan, key = p ? `${p.order_id}|${p.box_id}|${p.items.length}|${p.is_replan}` : null;
  if (key !== planKey) {
    planKey = key;
    drawPlan(p, !!meta);
    fitted = false;
  }
  // 진행: 이번 계획 물건에 대한 /pack feedback 만 (10 초 지나면 무시)
  const pr = s.progress && planItems.some((i) => i.instance_id === s.progress.instance_id)
             && Date.now() / 1000 - s.progress.t < 10 ? s.progress : null;
  if (!playing && JSON.stringify(pr) !== JSON.stringify(lastProgress)) {
    lastProgress = pr;
    applyStep(planItems.length, pr);
  }
  document.getElementById("v3dPath").textContent = p?.view3d ? "경로: 개략 (집기 → 들기 → 상자 위 → 놓기, 제어 실제 경로 아님)" : "";
  if (!fitted) fit();
}

function loop(now) {
  animatePath(now);
  controls.update();
  renderer.render(scene, camera);
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);
window.scene3d = { update };

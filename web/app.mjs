// app.mjs -- the browser demo: a recorded Flux welding run, posed by MuJoCo (WASM, run.mjs) frame by frame, drawn with three.js.
// Pick a rig and a part, play, pause, scrub, change speed. Drag to look around.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import loadMujoco from 'https://cdn.jsdelivr.net/npm/@mujoco/mujoco@4.2.0/mujoco.js';
import { loadRun } from './run.mjs';
import { makeScreen } from './screen.mjs';
import { makeSystem, stages } from './system.mjs';

const $ = id => document.getElementById(id), say = t => { $('progress').textContent = t; };
const STEPS = { look: 'Taking pictures to find the part', scan: 'Scanning a seam with the laser', slide: 'Sliding along the rail', move: 'Moving',
  out: 'Backing off the seam', preflow: 'Gas on, arm settling', turn: 'Operator turns the part by hand, robot waits', in: 'Bringing the wire to the seam' };
const SPEEDS = [1, 4, 16];
const load = async p => { const r = await fetch(p); if (!r.ok) throw new Error(`${p}: ${r.status}`); return new Uint8Array(await r.arrayBuffer()); };
const mujoco = await loadMujoco();
const RUNS = JSON.parse(new TextDecoder().decode(await load('assets/runs.json')));

// ---- scene (MuJoCo is z-up, so three.js is too) ----
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.outputColorSpace = THREE.SRGBColorSpace;
document.body.prepend(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color('#f5f5f7'); scene.fog = new THREE.Fog('#f5f5f7', 6, 16);
const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 60);
camera.up.set(0, 0, 1);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true; controls.maxPolarAngle = Math.PI * 0.49; controls.minDistance = 0.3; controls.maxDistance = 7;
const home = (tall = false) => { camera.position.set(...(tall ? [1.8, 4.9, 2.7] : [1.5, 4.1, 2.3])); controls.target.set(0, 0, tall ? 1.4 : 1.15); };   // whole rig, mast top included
home();
scene.add(new THREE.HemisphereLight('#ffffff', '#d8d8de', 1.5));
const sun = new THREE.DirectionalLight('#ffffff', 2.0);
sun.position.set(1.5, 2.5, 3.5); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048); sun.shadow.bias = -0.0004;
Object.assign(sun.shadow.camera, { left: -1.5, right: 1.5, top: 1.5, bottom: -1.5, near: 0.5, far: 8 });
scene.add(sun);
const floor = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.MeshStandardMaterial({ color: '#ededf0', roughness: 0.95 }));
floor.receiveShadow = true; scene.add(floor);
const grid = new THREE.GridHelper(40, 160, '#d4d4da', '#e2e2e7');
grid.rotation.x = Math.PI / 2; grid.position.z = 0.0005; scene.add(grid);

// ---- things drawn on top of the MuJoCo geoms: hose, laser fan, weld beads, arc ----
const hoseMat = new THREE.MeshStandardMaterial({ color: '#141416', roughness: 0.7 });
const laserMat = { scan: new THREE.LineBasicMaterial({ color: '#ff2a2a', transparent: true, opacity: 0.45 }),
                   look: new THREE.LineBasicMaterial({ color: '#4d99ff', transparent: true, opacity: 0.35 }) };
const laser = new THREE.LineSegments(new THREE.BufferGeometry(), laserMat.scan); laser.frustumCulled = false; scene.add(laser);
const arc = new THREE.Group();
arc.add(new THREE.Mesh(new THREE.SphereGeometry(0.005, 16, 12), new THREE.MeshBasicMaterial({ color: '#fff3d6' })),
        new THREE.Mesh(new THREE.SphereGeometry(0.012, 16, 12), new THREE.MeshBasicMaterial({ color: '#ffbf4d', transparent: true, opacity: 0.35 })),
        new THREE.PointLight('#ffb347', 0.6, 0.6));
scene.add(arc);
const stripeMat = [new THREE.MeshBasicMaterial({ color: '#ff3020' }), new THREE.MeshBasicMaterial({ color: '#ff4030', transparent: true, opacity: 0.25 })];
const stripeLight = new THREE.PointLight('#ff3020', 0.4, 0.25); scene.add(stripeLight);  // the bright line the laser draws on the steel
const flash = new THREE.Group();                                        // camera flash while taking pictures
flash.add(new THREE.Mesh(new THREE.SphereGeometry(0.018, 16, 12), new THREE.MeshBasicMaterial({ color: '#ffffff' })),
          new THREE.Mesh(new THREE.SphereGeometry(0.06, 16, 12), new THREE.MeshBasicMaterial({ color: '#dbe9ff', transparent: true, opacity: 0.3 })),
          new THREE.PointLight('#eef4ff', 3, 2.5));
scene.add(flash);
const mats = {}, matOf = c => mats[c] ??= new THREE.MeshStandardMaterial({ color: c, roughness: 0.7 });

let run = null, robot = [], tubes = [], beads = null, beadAt = [], partFrame = new THREE.Group(), firsts = [], lastScan = -1;
let ghost = null, ghostFrom = [], seamOf = [], seamMM = [], seamN = [], tipAt = null, scanFrames = [];
const screen = makeScreen(), screenTex = new THREE.CanvasTexture(screen.canvas); screenTex.colorSpace = THREE.SRGBColorSpace;
let screenMesh = null;
$('screen').querySelector('.body').append(screen.canvas);
const system = makeSystem(); $('system').querySelector('.body').append(system.canvas);
let stageAt = [];
const LIMIT = [13.1, 40, 19, 5, 5, 5], SLIDE_N = 5 / 0.0159;                // motor limits: joints N·m, slides N (RS00 on a 20-tooth pulley)
const NAMES = ['Base', 'Shoulder', 'Elbow', 'Wrist 1', 'Wrist 2', 'Wrist 3'];
partFrame.matrixAutoUpdate = false; scene.add(partFrame);

function build(r) {                                                     // one three.js mesh per visible MuJoCo geom
  for (const [, mesh] of robot) { scene.remove(mesh); mesh.geometry.dispose(); }
  robot = [];
  const { m } = r;
  for (let g = 0; g < m.ngeom; g++) {
    const type = m.geom_type[g], s = m.geom_size.subarray(3 * g, 3 * g + 3);
    if (type === 0) continue;                                           // MuJoCo's floor: three.js draws its own
    const mat = m.geom_matid[g], c = mat >= 0 ? m.mat_rgba.subarray(4 * mat, 4 * mat + 4) : m.geom_rgba.subarray(4 * g, 4 * g + 4);
    if (c[3] < 0.05) continue;
    let geo;
    if (type === 7) {
      const id = m.geom_dataid[g], v0 = m.mesh_vertadr[id], nv = m.mesh_vertnum[id], f0 = m.mesh_faceadr[id], nf = m.mesh_facenum[id];
      geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(Float32Array.from(m.mesh_vert.subarray(3 * v0, 3 * (v0 + nv))), 3));
      geo.setIndex(Array.from(m.mesh_face.subarray(3 * f0, 3 * (f0 + nf))));
      geo = geo.toNonIndexed();                                         // flat shading keeps the CAD edges crisp
    } else if (type === 6) geo = new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]);
    else if (type === 2) geo = new THREE.SphereGeometry(s[0], 24, 16);
    else if (type === 5) geo = new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 32).rotateX(Math.PI / 2);
    else if (type === 3) geo = new THREE.CapsuleGeometry(s[0], 2 * s[1], 8, 16).rotateX(Math.PI / 2);
    else continue;
    geo.computeVertexNormals();
    const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: new THREE.Color(c[0], c[1], c[2]), roughness: 0.55, metalness: 0.1,
      transparent: c[3] < 1, opacity: c[3] }));
    mesh.castShadow = mesh.receiveShadow = true; mesh.matrixAutoUpdate = false;
    scene.add(mesh); robot.push([g, mesh]);
  }
  // weld beads: where the wire tip was while welding, in the part's own frame (the part may be turned by the operator later)
  const pts = []; beadAt = []; let last = null; tipAt = new Float32Array(3 * r.meta.frames).fill(NaN);
  const W = r.meta.tags.length - 1;
  for (let i = 0; i < r.meta.frames; i++) {
    if (r.meta.code[i] < W) continue;
    const t = r.tip(i), s = r.partPose(i), x = [0, 1, 2].map(k => (t[0] - s.p[0]) * s.R[0][k] + (t[1] - s.p[1]) * s.R[1][k] + (t[2] - s.p[2]) * s.R[2][k]);
    tipAt.set(x, 3 * i);
    if (last && Math.hypot(x[0] - last[0], x[1] - last[1], x[2] - last[2]) < 0.0022) continue;
    pts.push(x); beadAt.push(i); last = x;
  }
  // per seam: length and bead count (for the screen); per bead: the last laser scan before it (the path is known from then on)
  seamOf = beadAt.map(i => r.meta.code[i] - W); seamMM = r.meta.seams.map(() => 0); seamN = r.meta.seams.map(() => 0);
  pts.forEach((x, k) => { seamN[seamOf[k]]++; if (k && seamOf[k] === seamOf[k - 1]) seamMM[seamOf[k]] += 1000 * Math.hypot(x[0] - pts[k - 1][0], x[1] - pts[k - 1][1], x[2] - pts[k - 1][2]); });
  const scan = r.meta.tags.indexOf('scan'); scanFrames = []; r.meta.code.forEach((c, i) => { if (c === scan) scanFrames.push(i); });
  ghostFrom = beadAt.map(i => { let f = -1; for (const s of scanFrames) { if (s < i) f = s; else break; } return f; });
  if (ghost) { partFrame.remove(ghost); ghost.geometry.dispose(); }
  ghost = new THREE.Points(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(pts.flat(), 3)),
    new THREE.PointsMaterial({ color: '#ffb347', size: 0.0035, transparent: true, opacity: 0.55 }));   // the planned welds, still to do
  partFrame.add(ghost);
  if (screenMesh) { scene.remove(screenMesh); screenMesh.geometry.dispose(); screenMesh = null; }
  const sc = r.meta.moving.find(e => e.type === 'screen');                  // the table rig's touch screen shows the same picture
  if (sc) {
    screenMesh = new THREE.Mesh(new THREE.PlaneGeometry(...sc.size), new THREE.MeshBasicMaterial({ map: screenTex }));
    const [rt, up, n] = [sc.right, sc.up, sc.normal].map(v => new THREE.Vector3(...v));
    screenMesh.matrixAutoUpdate = false; screenMesh.matrix.makeBasis(rt, up, n).setPosition(new THREE.Vector3(...sc.centre).addScaledVector(n, 0.0005));
    scene.add(screenMesh);
  }
  if (beads) { partFrame.remove(beads); beads.dispose(); }
  beads = new THREE.InstancedMesh(new THREE.SphereGeometry(0.0024, 10, 8), new THREE.MeshStandardMaterial({ color: '#cc9e4d', roughness: 0.4, metalness: 0.5 }), Math.max(pts.length, 1));
  pts.forEach((x, k) => beads.setMatrixAt(k, new THREE.Matrix4().makeTranslation(...x)));
  beads.count = 0; beads.castShadow = true; partFrame.add(beads);
  firsts = r.meta.seams.map((_, k) => r.meta.code.indexOf(W + k));
  lastScan = r.meta.code.lastIndexOf(r.meta.tags.indexOf('scan'));
  stageAt = stages(Array.from({ length: r.meta.frames }, (_, i) => r.tag(i)[0]), r.meta.frames);
}

function words(i) {                                                     // same wording as the desktop viewer (sim/show.py)
  const [t, seam] = run.tag(i), n = firsts.length, done = firsts.filter(f => f < i).length;
  if (t === 'weld') return [`Welding: ${seam}`, `seam ${done || 1} of ${n}`];
  const what = t !== 'move' ? STEPS[t] : i < lastScan ? 'Moving to the next spot to scan' : firsts.some(f => f > i) ? 'Moving to the next seam' : 'Going back to the parked pose';
  return [what, `${done} of ${n} seams done`];
}

function drawScreen(i, t, done, hits) {
  const W = run.meta.tags.length - 1, cur = run.meta.code[i] >= W ? run.meta.code[i] - W : -1, dt = run.meta.dt;
  const seams = run.meta.seams.map((name, k) => {
    const welded = seamOf.slice(0, done).filter(s => s === k).length;
    return { name, mm: seamMM[k], state: k === cur ? 'now' : welded >= seamN[k] && seamN[k] ? 'done' : 'next', frac: seamN[k] ? welded / seamN[k] : 0 };
  });
  let profile = null;
  if (t === 'scan') {                                                   // in the laser's own plane: across the line, and away from the lens
    const o = new THREE.Vector3(...run.laser(i).slice(0, 3)), mid = hits[7].clone().sub(o).normalize();
    const across = hits.at(-1).clone().sub(hits[0]); across.addScaledVector(mid, -across.dot(mid)).normalize();
    profile = hits.map(h => { const d = h.clone().sub(o); return [d.dot(across), d.dot(mid)]; });
  }
  const T = k => new THREE.Vector3(tipAt[3 * k], tipAt[3 * k + 1], tipAt[3 * k + 2]);
  const speed = t === 'weld' && i > 0 && !isNaN(tipAt[3 * i - 3]) ? 1000 * T(i).distanceTo(T(i - 1)) / dt : null;
  let start = i; while (start > 0 && run.tag(start - 1)[0] === 'look') start--;
  const pictures = Math.floor(i * dt) - Math.floor(start * dt) + ((start * dt) % 1 < 0.12 ? 1 : 0);
  // motor load: torque (or force) each motor must give for this motion, from the robot's masses: MuJoCo's inverse dynamics
  const { m, d, meta } = run, nq = meta.nq, off = nq - 6, q = k => run.q(Math.min(Math.max(k, 0), meta.frames - 1));
  const a = q(i - 1), b = q(i), c = q(i + 1);
  for (let k = 0; k < nq; k++) { d.qvel[k] = (c[k] - a[k]) / (2 * dt); d.qacc[k] = (c[k] - 2 * b[k] + a[k]) / (dt * dt); }
  mujoco.mj_inverse(m, d);
  const load = [];
  for (let k = 0; k < off; k++) load.push({ name: off === 1 ? 'Rail' : ['Bridge', 'Carriage'][k], frac: d.qfrc_inverse[k] / SLIDE_N });
  for (let k = 0; k < 6; k++) load.push({ name: NAMES[k], frac: d.qfrc_inverse[off + k] / LIMIT[k] });
  for (let k = 0; k < nq; k++) { d.qvel[k] = 0; d.qacc[k] = 0; }
  const [what, step] = words(i), clock = s => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
  screen.draw({ job: RUNS[currentKey], what, step, clock: clock(i * dt), seams, mode: t, profile, speed, pictures, load });
  screenTex.needsUpdate = true;
}

function draw(i) {
  run.setFrame(i);
  const { d } = run;
  for (const [g, mesh] of robot) {
    const p = d.geom_xpos.subarray(3 * g, 3 * g + 3), r = d.geom_xmat.subarray(9 * g, 9 * g + 9);
    mesh.matrix.set(r[0], r[1], r[2], p[0], r[3], r[4], r[5], p[1], r[6], r[7], r[8], p[2], 0, 0, 0, 1);
  }
  for (const t of tubes) { scene.remove(t); t.geometry.dispose(); }
  tubes = [];
  const tube = (pts, r, mat) => {
    const t = new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), 4 * pts.length, r, 10), mat);
    t.castShadow = true; scene.add(t); tubes.push(t);
  };
  for (const P of [run.hose(i), run.ring(i)]) {
    if (P.length < 6) continue;
    const pts = []; for (let k = 0; k < P.length; k += 3) pts.push(new THREE.Vector3(P[k], P[k + 1], P[k + 2]));
    tube(pts, run.meta.hose_r, hoseMat);
  }
  for (const [P, r, c] of run.moving().lines) tube(P.map(p => new THREE.Vector3(...p)), r, matOf(c));   // belts, cable chains, hose loop
  const [t] = run.tag(i), L = run.laser(i);
  laser.visible = t === 'scan' || t === 'look';
  const hits = []; for (let k = 3; k < 48; k += 3) hits.push(new THREE.Vector3(L[k], L[k + 1], L[k + 2]));
  if (laser.visible) {                                                  // each ray, to where it hits the steel
    const v = []; for (const e of hits) v.push(L[0], L[1], L[2], e.x, e.y, e.z);
    laser.geometry.setAttribute('position', new THREE.Float32BufferAttribute(v, 3)); laser.material = laserMat[t];
  }
  stripeLight.visible = t === 'scan';
  if (t === 'scan') {                                                   // the red line on the steel, through every ray's end
    for (const [r, mat] of [[0.0011, stripeMat[0]], [0.004, stripeMat[1]]]) { const m = new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(hits), 30, r, 6), mat); scene.add(m); tubes.push(m); }
    stripeLight.position.copy(hits[7]);
  }
  flash.visible = t === 'look' && (i * run.meta.dt) % 1 < 0.12;        // once a second
  if (flash.visible) flash.position.set(L[0], L[1], L[2]);
  const s = run.partPose(i), R = s.R;
  partFrame.matrix.set(R[0][0], R[0][1], R[0][2], s.p[0], R[1][0], R[1][1], R[1][2], s.p[1], R[2][0], R[2][1], R[2][2], s.p[2], 0, 0, 0, 1);
  let lo = 0, hi = beadAt.length; while (lo < hi) { const mid = (lo + hi) >> 1; if (beadAt[mid] <= i) lo = mid + 1; else hi = mid; }
  beads.count = lo; beads.instanceMatrix.needsUpdate = true;
  let todo = lo; while (todo < beadAt.length && ghostFrom[todo] < i) todo++;
  ghost.geometry.setDrawRange(lo, todo - lo);
  drawScreen(i, t, lo, hits);
  system.draw(t, stageAt[i], 0.5 + 0.5 * Math.sin(performance.now() / 300));
  arc.visible = t === 'weld';
  if (arc.visible) arc.position.fromArray(run.tipNow());
  const [a, b] = words(i);
  $('what').textContent = a; $('progressline').textContent = b;
  const clock = s => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
  $('clock').textContent = `${clock(i * run.meta.dt)} / ${clock(run.meta.frames * run.meta.dt)}`;
  $('time').value = i;
}

// ---- controls ----
let frame = 0, playing = true, speed = 4, acc = 0;
const cache = {};
let currentKey = null;
async function pick(key) {
  currentKey = key;
  document.querySelectorAll('#runs button').forEach(b => b.classList.toggle('on', b.dataset.k === key));
  say(`Loading ${RUNS[key]}…`); $('loading').style.display = ''; $('loading').style.opacity = 1;
  run = cache[key] ??= await loadRun(mujoco, load, key);
  build(run); home(key.startsWith('overhead')); frame = 0; $('time').max = run.meta.frames - 1; draw(0);
  $('loading').style.opacity = 0; setTimeout(() => { $('loading').style.display = 'none'; }, 400);
}
for (const [key, title] of Object.entries(RUNS)) {
  const b = document.createElement('button'); b.textContent = title; b.dataset.k = key; b.onclick = () => pick(key); $('runs').append(b);
}
for (const v of SPEEDS) {
  const b = document.createElement('button'); b.textContent = `${v}×`; b.dataset.v = v;
  b.onclick = () => { speed = v; document.querySelectorAll('#speeds button').forEach(x => x.classList.toggle('on', +x.dataset.v === v)); };
  $('speeds').append(b);
}
document.querySelector(`#speeds button[data-v="${speed}"]`).classList.add('on');
const toggle = () => { playing = !playing; $('play').textContent = playing ? '❚❚' : '▶'; };
$('play').onclick = toggle;
$('info').onclick = () => $('about').classList.add('open'); $('close').onclick = () => $('about').classList.remove('open');
addEventListener('keydown', e => { if (e.key === 'Escape') $('about').classList.remove('open'); });
addEventListener('keydown', e => { if (e.key === ' ') { e.preventDefault(); toggle(); } });
$('time').oninput = e => { frame = +e.target.value; draw(frame); };
const resize = () => {
  renderer.setSize(innerWidth, innerHeight); camera.aspect = innerWidth / innerHeight;
  camera.fov = camera.aspect < 1 ? 62 : 40;
  // while a display stands open in the right column, the robot and the run tabs are centred in the space left of it
  const open = innerWidth > 1180 && document.querySelector('#dock .win:not(.min):not(.moved)'), inset = open ? open.offsetWidth + 16 : 0;
  document.documentElement.style.setProperty('--inset', `${inset}px`);
  camera.setViewOffset(innerWidth, innerHeight, inset / 2, 0, innerWidth, innerHeight);   // also updates the projection
};

// ---- windows: drag by the bar, minimise with the button, double-click the bar to put it back ----
const wins = [...document.querySelectorAll('.win')];
const place = (w, x, y) => {                                            // always leaves the whole bar on the page
  w.classList.add('moved');
  Object.assign(w.style, { right: 'auto', bottom: 'auto', transform: 'none',
    left: `${Math.max(0, Math.min(x, innerWidth - w.offsetWidth))}px`, top: `${Math.max(0, Math.min(y, innerHeight - w.querySelector('.bar').offsetHeight))}px` });
};
const minimise = (w, on) => {
  const b = w.querySelector('.bar button'), name = w.querySelector('.bar span').textContent.toLowerCase();
  w.classList.toggle('min', on); b.textContent = on ? '+' : '–'; b.setAttribute('aria-label', `${on ? 'Open' : 'Minimise'} ${name}`);
};
for (const w of wins) {
  const bar = w.querySelector('.bar'), btn = bar.querySelector('button');
  let grab = null;
  if (innerWidth <= 1180 && w.parentNode === $('dock')) minimise(w, true);   // small page: start with the robot in view
  const front = () => wins.forEach(o => o.classList.toggle('front', o === w));
  btn.onclick = () => { minimise(w, !w.classList.contains('min')); front(); resize(); };
  bar.onpointerdown = e => {
    if (e.button || e.target === btn) return;
    const r = w.getBoundingClientRect(); grab = { x: e.clientX, y: e.clientY, dx: e.clientX - r.left, dy: e.clientY - r.top };
    bar.setPointerCapture(e.pointerId); front();
  };
  bar.onpointermove = e => {
    if (!grab || (!grab.on && Math.hypot(e.clientX - grab.x, e.clientY - grab.y) < 4)) return;   // a click is not a drag
    const first = !grab.on; grab.on = true; place(w, e.clientX - grab.dx, e.clientY - grab.dy); if (first) resize();
  };
  bar.onpointerup = bar.onpointercancel = () => { grab = null; };
  bar.ondblclick = e => { if (e.target !== btn) { w.classList.remove('moved'); w.removeAttribute('style'); resize(); } };
}
addEventListener('resize', () => { resize(); for (const w of wins) if (w.classList.contains('moved')) place(w, w.offsetLeft, w.offsetTop); });
resize();

let then = performance.now();
renderer.setAnimationLoop(now => {
  const dt = Math.min(now - then, 100) / 1000; then = now;
  if (run && playing) {
    acc += dt * speed / run.meta.dt;
    if (acc >= 1) { const n = Math.floor(acc); acc -= n; frame = (frame + n) % run.meta.frames; draw(frame); }
  }
  controls.update();
  renderer.render(scene, camera);
});
say('Loading the robot…');
await pick(Object.keys(RUNS)[0]);

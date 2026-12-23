// app.mjs -- the browser demo: a recorded Flux welding job, posed by MuJoCo (WASM, run.mjs) frame by frame, drawn with three.js.
// Why the page looks and works the way it does: DEMO.md
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import loadMujoco from 'https://cdn.jsdelivr.net/npm/@mujoco/mujoco@4.2.0/mujoco.js';
import { loadRun, sides, stages } from './run.mjs';
import { furnish, makeArc, heat } from './shop.mjs';
import { NODES, corner, drawScreen } from './screen.mjs';

const $ = id => document.getElementById(id), say = t => { $('progress').textContent = t; };
const STEPS = { look: 'Takes pictures to find the part', scan: 'Measures a joint with the laser', slide: 'Slides along the rail', move: 'Moves',
  out: 'Backs away from the joint', preflow: 'Gas on, arm settles', turn: 'Waits while the operator turns the part', in: 'Brings the wire to the joint' };
const STAGE = { find: ['Find', '#7f93a3'], scan: ['Measure', '#ff6257'], plan: ['Plan', '#c9b458'], weld: ['Weld', '#bfe0ff'] };
const AUTO = { look: 3, slide: 6, move: 5, scan: 2.5, turn: 5, out: 4, in: 3, preflow: 3, weld: 3 };        // speed per step: moves are quick, laser and welding slower
const load = async p => { const r = await fetch(p); if (!r.ok) throw new Error(`${p}: ${r.status}`); return new Uint8Array(await r.arrayBuffer()); };
const mujoco = await loadMujoco();
const RUNS = JSON.parse(new TextDecoder().decode(await load('assets/runs.json')));

// ---- scene (MuJoCo is z-up, so three.js is too) ----
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.05;
$('stage').append(renderer.domElement);
const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(36, 1, .02, 40);
camera.up.set(0, 0, 1);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true; controls.maxPolarAngle = Math.PI * .49; controls.minDistance = .25; controls.maxDistance = 5.5;
furnish(scene, renderer);

// ---- things drawn on top of the MuJoCo geoms: hose, laser, camera flash, weld beads, arc ----
const hoseMat = new THREE.MeshStandardMaterial({ color: '#17181a', roughness: .55 });
const laserMat = { scan: new THREE.LineBasicMaterial({ color: '#ff3b30', transparent: true, opacity: .5, blending: THREE.AdditiveBlending }),
                   look: new THREE.LineBasicMaterial({ color: '#7fb6ff', transparent: true, opacity: .4, blending: THREE.AdditiveBlending }) };
const laser = new THREE.LineSegments(new THREE.BufferGeometry(), laserMat.scan); laser.frustumCulled = false; scene.add(laser);
const arc = makeArc(); scene.add(arc.group, arc.sparks);
const stripeMat = [new THREE.MeshBasicMaterial({ color: '#ff5a48' }), new THREE.MeshBasicMaterial({ color: '#ff4030', transparent: true, opacity: .28, depthWrite: false, blending: THREE.AdditiveBlending })];
const stripeLight = new THREE.PointLight('#ff3020', .035, .3); scene.add(stripeLight);      // the bright line the laser draws on the steel
const flash = new THREE.PointLight('#e8f1ff', 0, 2.5); scene.add(flash); let flashed = 0;
const mats = {}, matOf = c => mats[c] ??= new THREE.MeshStandardMaterial({ color: c, roughness: .6 });
const paints = {}, paintOf = c => paints[[...c]] ??= (() => {      // painted, bare metal or black, from the CAD's colour
  const [r, g, b] = c, grey = Math.max(r, g, b) - Math.min(r, g, b) < .08, metal = grey && r > .45;
  return new THREE.MeshStandardMaterial({ color: new THREE.Color().setRGB(r, g, b, THREE.SRGBColorSpace), roughness: metal ? .6 : .5, metalness: metal ? .4 : .08, transparent: c[3] < 1, opacity: c[3] });
})();

let run = null, robot = [], tubes = [], beads = null, glow = null, beadAt = [], partFrame = new THREE.Group(), lasts = [], lastScan = -1;
let ghost = null, ghostFrom = [], seamOf = [], seamMM = [], seamN = [], tipAt = null, stageAt = [];
partFrame.matrixAutoUpdate = false; scene.add(partFrame);
const screen = drawScreen(), screenTex = new THREE.CanvasTexture(screen.canvas); screenTex.colorSpace = THREE.SRGBColorSpace; let screenMesh = null;      // the bench's own touch screen

function build(r) {                                                     // one three.js mesh per visible MuJoCo geom
  for (const [, mesh] of robot) { scene.remove(mesh); mesh.geometry.dispose(); }
  robot = [];
  const { m } = r, { mesh_face, mesh_facenormal, mesh_vert, mesh_normal } = m;
  for (let g = 0; g < m.ngeom; g++) {
    const type = m.geom_type[g], s = m.geom_size.subarray(3 * g, 3 * g + 3);
    if (type === 0) continue;                                           // MuJoCo's floor: three.js draws its own
    const mat = m.geom_matid[g], c = mat >= 0 ? m.mat_rgba.subarray(4 * mat, 4 * mat + 4) : m.geom_rgba.subarray(4 * g, 4 * g + 4);
    if (c[3] < 0.05) continue;
    let geo;
    if (type === 7) {
      const id = m.geom_dataid[g], v0 = m.mesh_vertadr[id], f0 = m.mesh_faceadr[id], nf = m.mesh_facenum[id];
      const n0 = m.mesh_normaladr[id], P = new Float32Array(9 * nf), N = new Float32Array(9 * nf);      // MuJoCo's own normals: round parts smooth, edges sharp
      for (let k = 0; k < 3 * nf; k++) for (let j = 0, v = 3 * (v0 + mesh_face[3 * f0 + k]), n = 3 * (n0 + mesh_facenormal[3 * f0 + k]); j < 3; j++) { P[3 * k + j] = mesh_vert[v + j]; N[3 * k + j] = mesh_normal[n + j]; }
      geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(P, 3)); geo.setAttribute('normal', new THREE.BufferAttribute(N, 3));
    } else if (type === 6) geo = new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]);
    else if (type === 2) geo = new THREE.SphereGeometry(s[0], 24, 16);
    else if (type === 5) geo = new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 32).rotateX(Math.PI / 2);
    else if (type === 3) geo = new THREE.CapsuleGeometry(s[0], 2 * s[1], 8, 16).rotateX(Math.PI / 2);
    else continue;
    const mesh = new THREE.Mesh(geo, paintOf(c));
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
  const scan = r.meta.tags.indexOf('scan'); const scanFrames = []; r.meta.code.forEach((c, i) => { if (c === scan) scanFrames.push(i); });
  ghostFrom = beadAt.map(i => { let f = -1; for (const s of scanFrames) { if (s < i) f = s; else break; } return f; });
  if (ghost) { partFrame.remove(ghost); ghost.geometry.dispose(); }
  ghost = new THREE.Points(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(pts.flat(), 3)),
    new THREE.PointsMaterial({ color: '#ffb068', size: .0035, transparent: true, opacity: .6 }));   // the planned welds, still to do
  partFrame.add(ghost);
  if (screenMesh) { scene.remove(screenMesh); screenMesh.geometry.dispose(); screenMesh = null; }
  const sc = r.meta.moving.find(e => e.type === 'screen');                  // the table rig's touch screen shows the same picture
  if (sc) {
    screenMesh = new THREE.Mesh(new THREE.PlaneGeometry(...sc.size), new THREE.MeshBasicMaterial({ map: screenTex }));
    const [rt, up, n] = [sc.right, sc.up, sc.normal].map(v => new THREE.Vector3(...v));
    screenMesh.matrixAutoUpdate = false; screenMesh.matrix.makeBasis(rt, up, n).setPosition(new THREE.Vector3(...sc.centre).addScaledVector(n, 0.0005));
    scene.add(screenMesh);
  }
  for (const o of [beads, glow]) if (o) { partFrame.remove(o); o.geometry.dispose(); o.dispose(); }
  const n = Math.max(pts.length, 1), drop = new THREE.SphereGeometry(.0026, 12, 8), at = new THREE.Matrix4();
  beads = new THREE.InstancedMesh(drop, new THREE.MeshStandardMaterial({ color: '#8d8478', roughness: .42, metalness: .75 }), n);
  glow = new THREE.InstancedMesh(drop.clone().scale(1.06, 1.06, 1.06), new THREE.MeshBasicMaterial({ blending: THREE.AdditiveBlending, transparent: true, depthWrite: false }), n);      // the same beads while they are hot
  pts.forEach((x, k) => { at.makeTranslation(...x); beads.setMatrixAt(k, at); glow.setMatrixAt(k, at); glow.setColorAt(k, new THREE.Color(0, 0, 0)); });
  beads.count = glow.count = 0; beads.castShadow = true; beads.frustumCulled = glow.frustumCulled = false; partFrame.add(beads, glow);
  lasts = r.meta.seams.map((_, k) => r.meta.code.lastIndexOf(W + k));      // some joints are welded in parts
  lastScan = r.meta.code.lastIndexOf(r.meta.tags.indexOf('scan'));
  stageAt = stages(Array.from({ length: r.meta.frames }, (_, i) => r.tag(i)[0]), r.meta.frames);
  $('seams').replaceChildren(...r.meta.seams.map((name, k) => { const li = document.createElement('li'); li.innerHTML = `<span>${name}</span><span>${Math.round(seamMM[k])} mm</span><i></i>`; return li; }));
  $('steps').replaceChildren(...Object.entries(STAGE).filter(([k]) => stageAt.includes(k)).map(([k, [name, colour]]) => { const b = document.createElement('button'); b.textContent = name; b.dataset.stage = k; b.style.setProperty('--c', colour); b.onclick = () => { frame = stageAt.indexOf(k); draw(frame); cutTo = true; }; return b; }));
  lane();
}

function words(i) {
  const [t, seam] = run.tag(i), n = lasts.length, count = `${lasts.filter(f => f < i).length} of ${n} joints welded`;
  if (t === 'weld') return [`Welds: ${seam}`, count];
  const what = t !== 'move' ? STEPS[t] : i < lastScan ? 'Moves to the next spot to measure' : lasts.some(f => f > i) ? 'Moves to the next joint' : 'Goes back to its parking place';
  return [what, count];
}

/** What the operator sees: in the window and on the bench's own touch screen. */
function operator(i, t, done, hits) {
  const W = run.meta.tags.length - 1, cur = run.meta.code[i] >= W ? run.meta.code[i] - W : -1, dt = run.meta.dt, [what, count] = words(i);
  const seams = run.meta.seams.map((name, k) => {
    let welded = 0; for (let q = 0; q < done; q++) if (seamOf[q] === k) welded++;
    return { name, mm: seamMM[k], state: k === cur ? 'now' : welded >= seamN[k] && seamN[k] ? 'done' : 'next', frac: seamN[k] ? welded / seamN[k] : 0 };
  });
  if (screenMesh) { screen.draw({ what, count, seams }); screenTex.needsUpdate = true; }
  if ($('screen').hidden) return;
  [...$('seams').children].forEach((li, k) => { li.className = seams[k].state; const f = seams[k].state === 'done' ? 0 : seams[k].frac; li.lastChild.style.width = `calc(${100 * f}% - ${18 * f}px)`; });
  const T = k => new THREE.Vector3().fromArray(tipAt, 3 * k), now = seams.find(s => s.state === 'now'), next = seams.find(s => s.state !== 'done'); $('profile').style.display = t === 'scan' ? '' : 'none';
  if (t === 'scan') {                                                   // in the laser's own plane: across the line, and away from the lens
    const o = new THREE.Vector3(...run.laser(i).slice(0, 3)), mid = hits[7].clone().sub(o).normalize(), across = hits.at(-1).clone().sub(hits[0]); across.addScaledVector(mid, -across.dot(mid)).normalize();
    const P = hits.map(h => { const d = h.clone().sub(o); return [d.dot(across), d.dot(mid)]; }), found = profile(P); $('fact').textContent = found ? 'Outline of the steel. The ring marks the joint.' : 'Outline of the steel under the laser';
  } else $('fact').textContent = t === 'weld' ? `${i && !isNaN(tipAt[3 * i - 3]) ? (1000 * T(i).distanceTo(T(i - 1)) / dt).toFixed(1) : '–'} mm/s, ${Math.round(now.frac * now.mm)} of ${Math.round(now.mm)} mm` : next ? `Next: ${next.name}` : 'All joints welded';
}
function profile(P) {
  const c = $('profile'), k = Math.min(devicePixelRatio, 2), w = c.clientWidth, h = c.clientHeight, g = c.getContext('2d'); c.width = w * k; c.height = h * k; g.scale(k, k);
  const xs = P.map(p => p[0]), ys = P.map(p => p[1]), span = a => Math.max(...a) - Math.min(...a), mid = a => (Math.max(...a) + Math.min(...a)) / 2, z = Math.min((w - 40) / Math.max(span(xs), .02), (h - 36) / Math.max(span(ys), .005)), X = p => w / 2 + (p[0] - mid(xs)) * z, Y = p => h / 2 + (p[1] - mid(ys)) * z;
  g.strokeStyle = '#ff6257'; g.lineWidth = 2.5; g.lineJoin = 'round'; g.beginPath(); P.forEach((p, i) => i ? g.lineTo(X(p), Y(p)) : g.moveTo(X(p), Y(p))); g.stroke();
  const j = corner(P); if (j) { g.strokeStyle = '#eef2f4'; g.lineWidth = 2; g.beginPath(); g.arc(X(j), Y(j), 9, 0, 7); g.stroke(); } return j;
}

const tip = new THREE.Vector3(), HOT = new THREE.Color();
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
  const now = performance.now(), shoot = t === 'look' && (i * run.meta.dt) % 1 < .3;
  if (shoot && now - flashed > 700) { flashed = now; flash.position.set(L[0], L[1], L[2]); }      // at most one flash in .7 s, however fast the job plays
  const s = run.partPose(i), R = s.R;
  partFrame.matrix.set(R[0][0], R[0][1], R[0][2], s.p[0], R[1][0], R[1][1], R[1][2], s.p[1], R[2][0], R[2][1], R[2][2], s.p[2], 0, 0, 0, 1);
  let lo = 0, hi = beadAt.length; while (lo < hi) { const mid = (lo + hi) >> 1; if (beadAt[mid] <= i) lo = mid + 1; else hi = mid; }
  beads.count = glow.count = lo;
  for (let k = 0; k < lo; k++) glow.setColorAt(k, heat((i - beadAt[k]) * run.meta.dt, HOT));
  if (glow.instanceColor) glow.instanceColor.needsUpdate = true;
  let todo = lo; while (todo < beadAt.length && ghostFrom[todo] < i) todo++;
  ghost.geometry.setDrawRange(lo, todo - lo);
  operator(i, t, lo, hits);
  if (!$('system').hidden) for (const li of $('nodes').children) li.classList.toggle('on', NODES[li.dataset.n][1].includes(t));
  welding = t === 'weld'; tip.fromArray(run.tipNow());
  const [a, b] = words(i); if ($('what').textContent !== a) $('what').textContent = a; if ($('count').textContent !== b) $('count').textContent = b;
  for (const b of $('steps').children) b.classList.toggle('on', b.dataset.stage === stageAt[i]);
  $('time').value = i; $('head').style.left = `${100 * i / (run.meta.frames - 1)}%`;
  const s0 = Math.round(i * run.meta.dt); $('time').setAttribute('aria-valuetext', `${Math.floor(s0 / 60)} min ${s0 % 60} s, ${a}`);
}
let welding = false;

function lane() {                                                       // the job as one strip, coloured by step
  const c = $('lane'), n = run.meta.frames, g = c.getContext('2d'); c.width = 1400; c.height = 20;
  for (let i = 0, a = 0; i <= n; i++) if (i === n || stageAt[i] !== stageAt[a]) { g.fillStyle = STAGE[stageAt[a]]?.[1] ?? '#59646c'; g.globalAlpha = .85; g.fillRect(a / n * 1400, 0, (i - a) / n * 1400 + .5, 20); a = i; }
}

// ---- camera: close to the torch, or the whole robot; a drag hands it to the visitor until a button is pressed ----
let close = true, own = false, cutTo = true, side = null; const eye = new THREE.Vector3(), aim = new THREE.Vector3(), step = new THREE.Vector3();
function wanted() {
  const tall = run.meta.nq === 8, up = camera.aspect < 1;
  if (!close) { aim.set(0, 0, tall ? 1.28 : 1.05); eye.set(up ? 1.5 : 1.45, up ? 5.4 : 3.9, up ? 2.6 : 2.15); return; }
  aim.copy(tip); aim.z += .06; const c = run.partPose(frame).p; aim.lerp(step.set(c[0], c[1], c[2] + .1), .3);      // between torch and part
  const v = side.at(frame), l = up ? 1.35 : 1.02; eye.set(aim.x + v[0] * l, aim.y + v[1] * l, aim.z + v[2] * l);
}
function film(dt) {
  if (own || !run) return;
  wanted(); const k = cutTo ? 1 : 1 - Math.exp(-dt * 1.6); cutTo = false; controls.target.lerp(aim, k); camera.position.lerp(eye, k);
}
const label = () => { $('camera').textContent = close === own ? 'Close up' : 'Whole robot'; };      // the view one gets by pressing
controls.addEventListener('start', () => { own = true; label(); });
$('camera').onclick = () => { if (!own) close = !close; own = false; label(); };

// ---- controls ----
let frame = 0, playing = true, pace = 0, acc = 0; const PACE = ['Auto', 1, 4, 16], cache = {}; let key = null;
async function pick(k) {
  key = k; document.querySelectorAll('[data-rig], [data-part]').forEach(b => { const on = b.dataset.rig ? k.startsWith(b.dataset.rig) : k.endsWith('_pipes') === (b.dataset.part === '_pipes'); b.classList.toggle('on', on); b.setAttribute('aria-pressed', on); });
  $('loading').hidden = false; $('loading').style.opacity = 1; say('Loading the job…');
  const r = cache[k] ??= await loadRun(mujoco, load, k); if (key !== k) return;                    // another one was chosen meanwhile
  run = r; side = sides(mujoco, run); build(run); frame = 0; acc = 0; own = false; cutTo = true; label(); $('time').max = run.meta.frames - 1; draw(0);
  $('loading').style.opacity = 0; setTimeout(() => { if (key === k) $('loading').hidden = true; }, 400);
}
const option = (box, data, value, name, go) => { const b = document.createElement('button'); b.textContent = name; b.dataset[data] = value; b.onclick = go; $(box).append(b); };
for (const [v, n] of [['overhead', 'Gantry'], ['mobile', 'Bench']]) option('rigs', 'rig', v, n, () => pick(v + (key.endsWith('_pipes') ? '_pipes' : '')));
for (const [v, n] of [['_pipes', 'Pipes'], ['plate', 'Plates']]) option('parts', 'part', v, n, () => pick(key.split('_')[0] + (v === '_pipes' ? v : '')));
const toggle = () => { playing = !playing; $('play').textContent = playing ? '❚❚' : '▶'; $('play').setAttribute('aria-label', playing ? 'Pause' : 'Play'); };
$('play').onclick = toggle;
$('pace').onclick = () => { pace = (pace + 1) % PACE.length; $('pace').textContent = pace ? `${PACE[pace]}×` : 'Auto'; };
$('time').oninput = e => { frame = +e.target.value; draw(frame); };
addEventListener('keydown', e => { if (e.key === ' ' && e.target.tagName !== 'BUTTON' && !$('about').open) { e.preventDefault(); toggle(); } });
$('info').onclick = () => $('about').showModal(); $('close').onclick = () => $('about').close(); $('about').onclick = e => { if (e.target === $('about')) $('about').close(); };

// ---- windows: one at a time, drag by the bar, double-click the bar to put it back ----
$('nodes').append(...Object.entries(NODES).map(([n, [what]]) => { const li = document.createElement('li'); li.dataset.n = n; li.innerHTML = `<b>${n}</b><span>${what}</span>`; return li; }));
const open = id => { for (const w of ['screen', 'system']) { $(w).hidden = w !== id; document.querySelector(`[data-win="${w}"]`).setAttribute('aria-pressed', w === id); } if (id && run) draw(frame); };
document.querySelectorAll('[data-win]').forEach(b => { b.onclick = () => open($(b.dataset.win).hidden ? b.dataset.win : null); });
for (const w of document.querySelectorAll('.win')) {
  const bar = w.querySelector('.bar'); let grab = null; bar.querySelector('button').onclick = () => open(null);
  bar.onpointerdown = e => { if (e.target.tagName === 'BUTTON' || innerWidth <= 760) return; const r = w.getBoundingClientRect(); grab = [e.clientX - r.left, e.clientY - r.top]; bar.setPointerCapture(e.pointerId); };
  bar.onpointermove = e => { if (grab) Object.assign(w.style, { right: 'auto', left: `${Math.max(0, Math.min(e.clientX - grab[0], innerWidth - w.offsetWidth))}px`, top: `${Math.max(0, Math.min(e.clientY - grab[1], innerHeight - 44))}px` }); };
  bar.onpointerup = bar.onpointercancel = () => { grab = null; }; bar.ondblclick = () => w.removeAttribute('style');
}
const resize = () => {
  renderer.setSize(innerWidth, innerHeight); camera.aspect = innerWidth / innerHeight; camera.fov = camera.aspect < 1 ? 46 : 36;
  camera.setViewOffset(innerWidth, innerHeight, 0, innerHeight * (camera.aspect < 1 ? .06 : .05), innerWidth, innerHeight); cutTo = true;      // the controls cover the bottom; also updates the projection
};
addEventListener('resize', resize); resize();

let then = performance.now();
renderer.setAnimationLoop(now => {
  const dt = Math.min(now - then, 100) / 1000; then = now;
  if (run && playing && !$('about').open) {
    acc += dt * (pace ? PACE[pace] : AUTO[run.tag(frame)[0]]) / run.meta.dt;
    if (acc >= 1) { const n = Math.floor(acc); acc -= n; frame = (frame + n) % run.meta.frames; draw(frame); }
  }
  arc.tick(welding, tip.toArray(), dt, welding && side.sees(camera.position.toArray(), tip.toArray())); flash.intensity = 5 * Math.max(0, 1 - (now - flashed) / 260) * (flashed > 0);
  film(dt); controls.update();
  renderer.render(scene, camera);
});
say('Loading the robot…');
await pick('overhead_pipes');
window.demo = { go: s => { frame = Math.round(s / run.meta.dt); draw(frame); cutTo = true; }, pick, get stage() { return stageAt[frame]; }, get frame() { return frame; }, stageAt: () => stageAt, run: () => run, toggle };

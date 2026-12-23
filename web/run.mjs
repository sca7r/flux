// run.mjs -- one recorded welding run in MuJoCo (WebAssembly). Used by the page (app.mjs) and by the Node test (test_web.mjs).
// The run files come from sim/export_web.py: <key>.xml (the MuJoCo scene), <key>.json (what happens when), <key>.bin (per frame:
// joint angles, hose points, ring-hose points, laser lens + 15 ray ends). MuJoCo turns the joint angles into the pose of every part.
import { frame as moveFrame } from './moving.mjs';

export async function loadRun(mujoco, load, key) {                     // load(path) -> Promise<Uint8Array>
  const text = async p => new TextDecoder().decode(await load(p));
  const meta = JSON.parse(await text(`assets/${key}.json`)), xml = await text(`assets/${key}.xml`);
  const vfs = new mujoco.MjVFS();
  const files = [...new Set([...xml.matchAll(/file="([^"]+)"/g)].map(x => x[1]))];
  (await Promise.all(files.map(load))).forEach((b, i) => vfs.addBuffer(files[i], b));
  const m = mujoco.MjModel.from_xml_string(xml, vfs), d = new mujoco.MjData(m);
  vfs.delete();
  const raw = await load(`assets/${key}.bin`), f = new Float32Array(raw.buffer, raw.byteOffset, raw.byteLength / 4);
  const n = meta.frames, at = [0];
  for (const w of [meta.nq, 3 * meta.hose, 3 * meta.ring, 48]) at.push(at.at(-1) + n * w);
  const slice = (j, w, i) => f.subarray(at[j] + i * w, at[j] + (i + 1) * w);
  const tip = m.body(meta.tip).id, part = m.body('part').id, kind = key.split('_')[0];
  const mocap = Object.fromEntries(meta.moving.filter(e => e.file).map(e => [e.name, m.body_mocapid[m.body('mv_' + e.name).id]]));
  let mv = { spin: [], lines: [] };

  function setFrame(i) {
    const q = slice(0, meta.nq, i);
    for (let k = 0; k < meta.nq; k++) d.qpos[k] = q[k];
    let s = meta.setups[0];                                              // where the part lies now: the operator may have turned it
    for (const u of meta.setups) if (i >= u.frame) s = u;
    m.body_pos.set(s.p, 3 * part); m.body_quat.set(quat(s.R), 4 * part);
    const H = slice(1, 3 * meta.hose, i), n = H.length;                   // hose pulled straight from the guide: the last stretch
    mv = moveFrame(kind, meta.moving, Array.from(q), Math.hypot(H[n - 3] - H[n - 6], H[n - 2] - H[n - 5], H[n - 1] - H[n - 4]));                   // pulleys, belts, chains, hose wheel and dancer
    for (const [n, x, w] of mv.spin) { d.mocap_pos.set(x, 3 * mocap[n]); d.mocap_quat.set(w, 4 * mocap[n]); }
    mujoco.mj_forward(m, d);
  }
  const tag = i => { const c = meta.code[i], T = meta.tags.length - 1; return c >= T ? ['weld', meta.seams[c - T]] : [meta.tags[c], null]; };
  return { m, d, meta, setFrame, tag, tip: i => (setFrame(i), Array.from(d.xpos.subarray(3 * tip, 3 * tip + 3))),
           moving: () => mv, q: i => slice(0, meta.nq, i), tipNow: () => Array.from(d.xpos.subarray(3 * tip, 3 * tip + 3)),
           hose: i => slice(1, 3 * meta.hose, i), ring: i => slice(2, 3 * meta.ring, i), laser: i => slice(3, 48, i),
           partPose: i => { let s = meta.setups[0]; for (const u of meta.setups) if (i >= u.frame) s = u; return s; } };
}

function quat(R) {                                                      // rotation matrix -> MuJoCo quaternion (w, x, y, z)
  const [[a, b, c], [d, e, f], [g, h, k]] = R, t = a + e + k;
  if (t > 0) { const s = 2 * Math.sqrt(t + 1); return [s / 4, (h - f) / s, (c - g) / s, (d - b) / s]; }
  if (a > e && a > k) { const s = 2 * Math.sqrt(1 + a - e - k); return [(h - f) / s, s / 4, (b + d) / s, (c + g) / s]; }
  if (e > k) { const s = 2 * Math.sqrt(1 + e - a - k); return [(c - g) / s, (b + d) / s, s / 4, (f + h) / s]; }
  const s = 2 * Math.sqrt(1 + k - a - e); return [(d - b) / s, (c + g) / s, (f + h) / s, s / 4];
}

export function stages(tagOf, n) {                                        // job-flow step of every moment: moves belong to what comes next
  const out = new Array(n), last = tagOf.lastIndexOf('weld');
  let next = 'done', weldedSinceScan = false;
  for (let i = n - 1; i >= 0; i--) { const t = tagOf[i]; if (t === 'look' || t === 'scan' || t === 'weld') next = t; out[i] = i > last ? 'done' : t === 'look' ? 'find' : t === 'scan' ? 'scan' : ['weld', 'preflow', 'in', 'out'].includes(t) ? 'weld' : next === 'look' ? 'find' : next === 'scan' ? 'scan' : 'weld'; }
  for (let i = 0; i < n; i++) {                                           // moving towards the first weld after a scan: the planned path
    const t = tagOf[i]; if (t === 'scan') weldedSinceScan = false; if (t === 'weld') weldedSinceScan = true;
    if (out[i] === 'weld' && !weldedSinceScan && t !== 'weld' && t !== 'preflow' && t !== 'in') out[i] = 'plan';
  }
  return out;
}

/** The side from which each weld or scan is best seen: tries 24 directions with MuJoCo's ray test, once per piece of work. */
const DIRS = [.42, .75, 1.3].flatMap(up => Array.from({ length: 8 }, (_, k) => { const a = Math.PI / 2 + (k % 2 ? 1 : -1) * Math.ceil(k / 2) * .52 - .3; return [Math.cos(a), Math.sin(a), up]; }));      // from the front outwards
const FAR = 1.25, BESIDE = [[0, 0, 4], [.2, 0, .6], [-.2, 0, .6], [.1, .1, .4], [-.1, .1, .4]];      // m to the side, m up, points: the torch itself must be seen, and no post may stand beside it
export function sides(mujoco, run) {
  const { m, d } = run, c = run.meta.code, geom = new mujoco.IntBuffer(1), views = new Map(); let last = null;
  const works = k => ['weld', 'scan'].includes(run.tag(k)[0]);
  const clear = (eye, to, gap) => { const n = Math.hypot(...to.map((x, j) => x - eye[j])), hit = mujoco.mj_ray(m, d, eye, to.map((x, j) => (x - eye[j]) / n), null, 1, -1, geom, null); return hit < 0 || hit > (gap ?? n - .012); };
  const eyeOf = (v, q) => q.map((x, j) => x + v[j] / Math.hypot(...v) * FAR);
  function at(i) {
    let a = i; while (a < c.length - 1 && !works(a)) a++;               // on the way: already look at what comes next
    if (!works(a)) return last ?? DIRS[0];
    let b = a; while (a > 0 && c[a - 1] === c[a]) a--; while (b < c.length - 1 && c[b + 1] === c[a]) b++;
    if (!views.has(a)) {
      const score = DIRS.map((v, k) => -k * .12 + (last ? .5 * (v[0] * last[0] + v[1] * last[1]) : 0));      // rather stay on the same side
      for (const f of [.05, .25, .5, .75, .95]) {
        const q = run.tip(Math.round(a + (b - a) * f)); q[2] += .004;
        DIRS.forEach((v, k) => { const w = Math.hypot(v[0], v[1]); for (const [s, h, p] of BESIDE) if (clear(eyeOf(v, q), [q[0] - v[1] / w * s, q[1] + v[0] / w * s, q[2] + h], s ? .6 : null)) score[k] += p; });
      }
      views.set(a, DIRS[score.indexOf(Math.max(...score))]); run.setFrame(i);
    }
    return last = views.get(a);
  }
  return { at, sees: (eye, q) => clear(eye, [q[0], q[1], q[2] + .004]), eyeOf };
}

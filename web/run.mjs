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

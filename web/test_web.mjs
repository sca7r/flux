// node test_web.mjs [run ...] -- loads every run in MuJoCo (WebAssembly) as the page does, and checks that the torch tip lands where
// the Python simulation had it (to 0.01 mm), and that pulleys, idlers, hose wheel and dancer match sim/moving.py. Needs: npm install @mujoco/mujoco@4.2.0 (run from web/, meshes in ../sim/urdf/meshes).
import { readFile } from 'node:fs/promises';
import loadMujoco from '@mujoco/mujoco';
import { loadRun, sides } from './run.mjs';

const load = async p => new Uint8Array(await readFile(p.startsWith('meshes/') ? '../sim/urdf/' + p : p));
const mujoco = await loadMujoco();
const runs = JSON.parse(await readFile('assets/runs.json', 'utf8'));
let worst = 0;
for (const key of process.argv.length > 2 ? process.argv.slice(2) : Object.keys(runs)) {      // names of runs: only those
  const r = await loadRun(mujoco, load, key);
  for (const [i, ...rest] of r.meta.check) {
    const want = rest.slice(0, 3), got = r.tip(i), e = Math.hypot(...got.map((v, k) => v - want[k]));
    for (const [n, ...pq] of rest.slice(3)) {                         // pulleys, idlers, hose wheel and dancer: same as sim/moving.py
      const s = r.moving().spin.find(x => x[0] === n), diff = Math.max(...[...s[1], ...s[2]].map((v, k) => Math.abs(v - pq[k])));
      if (diff > 1e-6) throw new Error(`${key} frame ${i}: ${n} differs from Python by ${diff}`);
    }
    worst = Math.max(worst, e);
    if (e > 1e-5) throw new Error(`${key} frame ${i}: tip off by ${(e * 1000).toFixed(3)} mm`);
  }
  const c = r.meta.code, side = sides(mujoco, r); let seen = 0, looked = 0;                 // the page's camera must see the torch while it welds
  for (let i = 0; i < c.length; i += 40) if (r.tag(i)[0] === 'weld') { const v = side.at(i); r.setFrame(i); const q = r.tipNow(); looked++; seen += side.sees(side.eyeOf(v, q), q); }
  console.log(`${key}: camera sees the torch in ${seen} of ${looked} moments of welding`);
  if (seen < .8 * looked) throw new Error(`${key}: the camera's view of the torch is blocked`);
  const welds = r.meta.code.filter(c => c >= r.meta.tags.length - 1).length;
  console.log(`${key}: ${r.m.ngeom} geoms, ${r.meta.frames} frames, ${(welds * r.meta.dt).toFixed(0)} s welding, ${r.meta.seams.length} seams`);
}
console.log(`ok, worst tip difference ${(worst * 1e6).toFixed(2)} µm`);

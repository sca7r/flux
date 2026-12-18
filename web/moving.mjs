// moving.mjs -- the same code as sim/moving.py: slide pulleys and idlers, belts, cable chains, the overhead hose wheel and dancer,
// posed from one row of joint values. Keep the two in step (test_web.mjs compares them).
const ENTRY = 149 * Math.PI / 180, RING = 0.209;
const add = (a, b) => a.map((x, k) => x + b[k]), mul = (a, s) => a.map(x => x * s), dot = (a, b) => a.reduce((s, x, k) => s + x * b[k], 0);

function drives(kind, q, pulled) {                                     // hose: metres drawn out of the take-up loop
  const off = q.length - 6;
  return { slide_x: q[0], slide_y: off === 2 ? q[1] : 0, hose: pulled + (kind === 'overhead' ? RING * (ENTRY - q[off]) : 0) };
}
const offset = (q, link) => [link !== 'cell' ? q[0] : 0, q.length - 6 === 2 && link === 'carriage' ? q[1] : 0, 0];
function quat(axis, a) {
  const n = Math.hypot(...axis), s = Math.sin(a / 2) / n;
  return [Math.cos(a / 2), axis[0] * s, axis[1] * s, axis[2] * s];
}
export function chain(e, F, M) {
  const { u, down, r } = e, xm = dot(M.map((x, k) => x - F[k]), u), b = (e.length - Math.PI * r + xm) / 2, top = add(M, mul(u, b - xm)), P = [M, top];
  for (let k = 1; k < 10; k++) { const t = Math.PI * k / 10; P.push(add(add(top, mul(u, r * Math.sin(t))), mul(down, r - r * Math.cos(t)))); }
  return P.concat([add(F, mul(u, b)), F]);
}

// -> { spin: [[name, pos, quat wxyz]], lines: [[points, radius, colour]] } in world coordinates
export function frame(kind, spec, q, pulled = 0) {
  const d = drives(kind, q, pulled), spin = [], lines = [];
  for (const e of spec) {
    const o = offset(q, e.link), v = d[e.drive];
    if (e.type === 'spin') spin.push([e.name, add(e.centre, o), quat(e.axis, v * e.ratio)]);
    else if (e.type === 'dancer') spin.push([e.name, add(add(e.centre, o), [0, 0, v * e.rise]), quat(e.axis, v * e.rise * e.ratio)]);
    else if (e.type === 'belt') {
      const O = add(e.origin, o);
      for (const [a, b] of [[e.ends[0], v - e.gap], [v + e.gap, e.ends[1]]]) lines.push([[add(O, mul(e.u, a)), add(O, mul(e.u, b))], 0.003, '#0f0f12']);
    } else if (e.type === 'chain') lines.push([chain(e, add(e.fixed, offset(q, e.fixed_link)), add(e.moving, offset(q, e.moving_link))), 0.013, '#2b2b30']);
    else if (e.type === 'hose_loop') {
      const D = add(add(e.dancer, o), [0, 0, v * e.rise]), P = [add(e.a, o)];  // down from a, round the dancer, up to b
      for (let k = 0; k <= 12; k++) { const t = Math.PI * (1 + k / 12); P.push(add(add(D, mul(e.u, e.rd * Math.cos(t))), [0, 0, e.rd * Math.sin(t)])); }
      lines.push([[...P, add(e.b, o)], 0.012, '#0f0f12']);
    }
  }
  return { spin, lines };
}

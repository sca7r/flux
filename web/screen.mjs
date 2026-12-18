// screen.mjs -- the operator screen: what the robot is doing, which seams are done, what the laser measured, how hard each motor works.
// Drawn on a canvas that the page shows twice: on the table rig's touch screen (a texture) and in the corner of the page.
const W = 1024, H = 644, C = { bg: '#0d1117', card: '#161b22', line: '#283039', ink: '#e8edf2', mute: '#8b949e', amber: '#ffb347', green: '#3fb950', red: '#ff5a4a', blue: '#58a6ff' };

export function makeScreen() {
  const canvas = document.createElement('canvas'); canvas.width = W; canvas.height = H;
  const g = canvas.getContext('2d');
  const font = (px, w = 500) => `${w} ${px}px -apple-system, "Segoe UI", Roboto, sans-serif`;
  const box = (x, y, w, h) => { g.fillStyle = C.card; g.beginPath(); g.roundRect(x, y, w, h, 14); g.fill(); };
  const text = (s, x, y, px, col = C.ink, w = 500, align = 'left') => { g.font = font(px, w); g.fillStyle = col; g.textAlign = align; g.fillText(s, x, y); };

  // s: { job, what, step, clock, seams: [{name, mm, state: done|now|next, frac}], mode, profile: [[across, along]...] | null,
  //      speed (mm/s) | null, pictures, load: [{name, frac}] }
  function draw(s) {
    g.fillStyle = C.bg; g.fillRect(0, 0, W, H);
    text('FLUX', 32, 50, 22, C.mute, 700); text(s.job, 160, 50, 22, C.ink, 600); text(s.clock, W - 32, 50, 22, C.mute, 500, 'right');
    const col = s.mode === 'weld' ? C.amber : s.mode === 'scan' ? C.red : s.mode === 'look' ? C.blue : C.green;
    g.fillStyle = col; g.beginPath(); g.arc(44, 98, 9, 0, 7); g.fill();
    text(s.what, 64, 108, 30, C.ink, 600); text(s.step, W - 32, 108, 22, C.mute, 500, 'right');

    box(24, 136, 330, 484); text('Seams', 44, 174, 20, C.mute, 600);              // seam list
    const n = s.seams.length, row = Math.min(46, 420 / Math.max(n, 1));
    s.seams.forEach((m, k) => {
      const y = 200 + k * row, done = m.state === 'done', now = m.state === 'now';
      g.fillStyle = done ? C.green : now ? C.amber : C.line; g.beginPath(); g.arc(52, y + 12, 8, 0, 7); g.fill();
      text(m.name, 72, y + 19, 20, done || now ? C.ink : C.mute, now ? 600 : 500);
      text(`${Math.round(m.mm)} mm`, 334, y + 19, 18, C.mute, 500, 'right');
      if (now) { g.fillStyle = C.line; g.fillRect(72, y + 28, 262, 4); g.fillStyle = C.amber; g.fillRect(72, y + 28, 262 * m.frac, 4); }
    });

    box(370, 136, 630, 300);                                                    // the view that fits the step
    if (s.mode === 'scan' && s.profile) {
      text('Laser view: the steel under the torch', 390, 174, 20, C.mute, 600);
      const P = s.profile, xs = P.map(p => p[0]), ys = P.map(p => p[1]);
      const cx = (Math.min(...xs) + Math.max(...xs)) / 2, cy = (Math.min(...ys) + Math.max(...ys)) / 2;
      const k = 220 / Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys), 0.02), X = p => 685 + (p[0] - cx) * k, Y = p => 310 + (p[1] - cy) * k;
      g.strokeStyle = C.red; g.lineWidth = 4; g.beginPath(); P.forEach((p, i) => i ? g.lineTo(X(p), Y(p)) : g.moveTo(X(p), Y(p))); g.stroke();
      g.fillStyle = C.ink; P.forEach(p => { g.beginPath(); g.arc(X(p), Y(p), 4, 0, 7); g.fill(); });
      const c = corner(P);                                                      // where the two plates meet: the seam
      if (c) { g.strokeStyle = C.amber; g.lineWidth = 3; g.beginPath(); g.arc(X(c), Y(c), 14, 0, 7); g.stroke(); text('seam', X(c) + 20, Y(c) + 6, 18, C.amber, 600); }
    } else if (s.mode === 'weld') {
      text('Welding', 390, 174, 20, C.mute, 600);
      text(s.speed != null ? `${s.speed.toFixed(1)}` : '–', 400, 290, 88, C.ink, 300); text('mm/s torch speed', 400, 330, 20, C.mute);
      const m = s.seams.find(x => x.state === 'now');
      if (m) { text(`${Math.round(m.frac * m.mm)} of ${Math.round(m.mm)} mm`, 980, 290, 44, C.ink, 300, 'right'); text(`on ${m.name}`, 980, 330, 20, C.mute, 500, 'right'); }
    } else if (s.mode === 'look') {
      text('Camera', 390, 174, 20, C.mute, 600);
      text(`${s.pictures}`, 400, 290, 88, C.ink, 300); text(s.pictures === 1 ? 'picture taken' : 'pictures taken', 400, 330, 20, C.mute);
      text('Finding where the part really lies', 980, 330, 20, C.mute, 500, 'right');
    } else {
      text('Next', 390, 174, 20, C.mute, 600);
      const m = s.seams.find(x => x.state !== 'done');
      text(m ? m.name : 'All seams welded', 400, 290, 44, C.ink, 300);
    }

    box(370, 452, 630, 168); text('Motor load', 390, 488, 20, C.mute, 600);  // how hard each motor works right now
    const w = 560 / s.load.length;
    s.load.forEach((l, k) => {
      const x = 400 + k * w, h = 80, f = Math.min(Math.abs(l.frac), 1);
      g.fillStyle = C.line; g.fillRect(x, 506, w - 18, h);
      g.fillStyle = f > .8 ? C.red : f > .5 ? C.amber : C.green; g.fillRect(x, 506 + h * (1 - f), w - 18, h * f);
      text(l.name, x + (w - 18) / 2, 612, 16, C.mute, 500, 'center');
    });
  }
  return { canvas, draw };
}

function corner(P) {                                                          // the point farthest from the line through the two ends
  if (P.length < 3) return null;
  const [a, b] = [P[0], P.at(-1)], dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy) || 1;
  let best = null, far = 0.002;
  for (const p of P) { const d = Math.abs((p[0] - a[0]) * dy - (p[1] - a[1]) * dx) / L; if (d > far) { far = d; best = p; } }
  return best;
}

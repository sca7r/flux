// screen.mjs -- what the operator sees on the bench's touch screen (drawn on a canvas, few words, large letters), and the list of the cell's programs.
const W = 1024, H = 644, C = { bg: '#23282c', line: '#475057', ink: '#eef2f4', soft: '#a9b4bc', hot: '#ff8a3c' };

// name (as in ros2/): what it does, and the steps of the job in which it works
export const NODES = {
  job_manager: ['Runs the job step by step', ['look', 'scan', 'move', 'out', 'in', 'slide', 'preflow', 'weld', 'turn']],
  part_locator: ['Finds the part in the pictures', ['look']],
  seam_finder: ['Finds the joint in the laser line', ['scan']],
  motion_planner: ['Plans a path that touches nothing', ['move', 'out', 'in', 'slide']],
  arm_controller: ['Moves the six joints of the arm', ['scan', 'move', 'out', 'in', 'weld']],
  slide_controller: ['Moves and clamps the rails', ['slide']],
  welder: ['Arc, gas and wire', ['preflow', 'weld']],
  operator_screen: ['Shows the job, asks for help', ['look', 'scan', 'move', 'out', 'in', 'slide', 'preflow', 'weld', 'turn']],
};

export function drawScreen() {
  const canvas = document.createElement('canvas'); canvas.width = W; canvas.height = H; const g = canvas.getContext('2d');
  const text = (s, x, y, px, col, w = 500, align = 'left') => { g.font = `${w} ${px}px Archivo, "Segoe UI", sans-serif`; g.fillStyle = col; g.textAlign = align; g.fillText(s, x, y); };
  // seams: [{ name, mm, state: done | now | next, frac }]
  function draw({ what, count, seams }) {
    g.fillStyle = C.bg; g.fillRect(0, 0, W, H); text(what, 44, 84, 46, C.ink, 600); text(count, 44, 134, 32, C.soft);
    const row = Math.min(58, 450 / seams.length);
    seams.forEach((m, k) => {
      const y = 200 + k * row, on = m.state !== 'next'; g.fillStyle = m.state === 'now' ? C.hot : m.state === 'done' ? C.soft : C.line; g.beginPath(); g.arc(58, y - 10, 11, 0, 7); g.fill();
      text(m.name, 88, y, 32, on ? C.ink : C.soft, m.state === 'now' ? 600 : 500); text(`${Math.round(m.mm)} mm`, W - 44, y, 30, C.soft, 500, 'right');
      if (m.state !== 'done' && m.frac) { g.fillStyle = C.hot; g.fillRect(88, y + 10, (W - 132) * m.frac, 5); }
    });
  }
  return { canvas, draw };
}

export function corner(P) {                                                          // the point farthest from the line through the two ends
  if (P.length < 3) return null;
  const [a, b] = [P[0], P.at(-1)], dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy) || 1;
  let best = null, far = 0.002;
  for (const p of P) { const d = Math.abs((p[0] - a[0]) * dy - (p[1] - a[1]) * dx) / L; if (d > far) { far = d; best = p; } }
  return best;
}

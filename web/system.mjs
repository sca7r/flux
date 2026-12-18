// system.mjs -- the cell's software as it runs: the job flow on top, the ROS 2 nodes below. Parts that work in this moment light up.
// Same names as ros2/ (flux_interfaces, flux_bringup) so the picture and the code match.
const W = 1024, H = 860, C = { bg: '#0d1117', card: '#161b22', line: '#283039', ink: '#e8edf2', mute: '#8b949e', on: '#3fb950', ai: '#bc8cff', hot: '#ffb347' };
const FLOW = [['find', 'Find part'], ['scan', 'Scan seams'], ['plan', 'Plan path'], ['weld', 'Weld'], ['done', 'Done']];
// node: x, y (centre), label, what it does
const N = {
  weld_ai: [140, 250, 'weld_ai', 'words → plan'], job: [512, 250, 'job_manager', 'runs the job'], hmi: [884, 250, 'screen', 'shows the job'],
  camera: [140, 400, 'camera', 'pictures'], locator: [140, 530, 'part_locator', 'finds the part'],
  laser: [400, 400, 'laser', 'profiles'], seams: [400, 530, 'seam_finder', 'real seams'],
  planner: [660, 400, 'motion_planner', 'safe path'], welder: [900, 400, 'welder', 'arc, gas, wire'],
  arm: [600, 660, 'arm_ctrl', '6 joints'], slide: [860, 660, 'slide_ctrl', 'rails, clamp'],
  hw: [730, 790, 'ros2_control', 'motors, CAN'],
};
const E = [['weld_ai', 'job', ''], ['camera', 'locator', ''], ['locator', 'job', ''], ['laser', 'seams', ''], ['seams', 'job', ''],
  ['job', 'planner', ''], ['planner', 'arm', ''], ['planner', 'slide', ''], ['arm', 'hw', ''], ['slide', 'hw', ''], ['job', 'welder', ''], ['job', 'hmi', '']];
const ACTIVE = { look: ['camera', 'locator', 'job', 'hmi'], scan: ['laser', 'seams', 'job', 'arm', 'hw', 'hmi'], move: ['planner', 'arm', 'job', 'hw', 'hmi'],
  out: ['planner', 'arm', 'job', 'hw', 'hmi'], in: ['planner', 'arm', 'job', 'hw', 'hmi'], slide: ['planner', 'slide', 'job', 'hw', 'hmi'],
  preflow: ['welder', 'job', 'hmi'], weld: ['arm', 'welder', 'job', 'hw', 'hmi'], turn: ['hmi', 'job'] };

export function makeSystem() {
  const canvas = document.createElement('canvas'); canvas.width = W; canvas.height = H;
  const g = canvas.getContext('2d');
  const text = (s, x, y, px, col, w = 500, align = 'center') => { g.font = `${w} ${px}px -apple-system, "Segoe UI", Roboto, sans-serif`; g.fillStyle = col; g.textAlign = align; g.fillText(s, x, y); };

  // tag: what the cell does now; stage: find | scan | plan | weld | done; pulse: 0..1 for the glow
  function draw(tag, stage, pulse) {
    g.fillStyle = C.bg; g.fillRect(0, 0, W, H);
    text('JOB FLOW', 32, 46, 26, C.mute, 700, 'left');
    const k = FLOW.findIndex(f => f[0] === stage), w = (W - 64) / FLOW.length;
    FLOW.forEach(([, name], i) => {
      const x = 32 + i * w, on = i === k, done = i < k;
      g.fillStyle = on ? C.hot : done ? '#1f3a2a' : C.card; g.beginPath(); g.roundRect(x, 64, w - 12, 70, 12); g.fill();
      text(name, x + (w - 12) / 2, 110, 28, on ? '#1d1300' : done ? C.on : C.mute, on ? 700 : 500);
    });
    text('ROS 2 NODES', 32, 186, 26, C.mute, 700, 'left'); text('lit = working now', W - 32, 186, 24, C.mute, 500, 'right');
    const act = new Set(ACTIVE[tag] || []);
    for (const [a, b, label] of E) {                                        // topics and actions between nodes
      const [x1, y1] = N[a], [x2, y2] = N[b], on = act.has(a) && act.has(b);
      g.strokeStyle = on ? C.on : C.line; g.lineWidth = on ? 4 : 2; g.beginPath(); g.moveTo(x1, y1); g.lineTo(x2, y2); g.stroke();
      if (label) text(label, (x1 + x2) / 2 + 6, (y1 + y2) / 2 - 8, 15, on ? C.on : C.mute, 500, 'left');
    }
    for (const [key, [x, y, name, what]] of Object.entries(N)) {
      const on = act.has(key) || key === 'weld_ai', col = key === 'weld_ai' ? C.ai : C.on;
      if (act.has(key)) { g.shadowColor = col; g.shadowBlur = 18 + 14 * pulse; }
      g.fillStyle = on ? (key === 'weld_ai' ? '#2a2140' : '#14301f') : C.card; g.strokeStyle = on ? col : C.line; g.lineWidth = 2;
      g.beginPath(); g.roundRect(x - 118, y - 48, 236, 96, 16); g.fill(); g.stroke(); g.shadowBlur = 0;
      text(name, x, y - 2, 30, on ? C.ink : C.mute, 600); text(key === 'weld_ai' ? 'plan checked' : what, x, y + 32, 23, on ? col : C.mute);
    }
  }
  return { canvas, draw };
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

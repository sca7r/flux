// shop.mjs -- the workshop around the rig: dim, so that the laser, the arc and the hot weld are what one sees. Only for the eye; the rig comes from the simulation.
import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

const small = matchMedia('(max-width: 820px), (pointer: coarse)').matches;
export const calm = matchMedia('(prefers-reduced-motion: reduce)').matches;
const std = o => new THREE.MeshStandardMaterial(o);
const paint = (w, h, draw) => { const c = document.createElement('canvas'); c.width = w; c.height = h; draw(c.getContext('2d'), w, h); const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; return t; };

function concrete() {                                               // 3 m of worn workshop floor
  let s = 5; const rnd = () => (s = (s * 16807) % 2147483647) / 2147483647;
  const t = paint(small ? 512 : 1024, small ? 512 : 1024, (g, w, h) => {
    g.fillStyle = '#5d6163'; g.fillRect(0, 0, w, h); const spot = (n, r0, r1, cols, al) => { for (let i = 0; i < n; i++) { g.globalAlpha = al * rnd(); g.fillStyle = cols[i % cols.length]; g.beginPath(); g.arc(rnd() * w, rnd() * h, r0 + rnd() ** 3 * (r1 - r0), 0, 7); g.fill(); } g.globalAlpha = 1; };
    g.filter = `blur(${w / 45}px)`; spot(130, w / 40, w / 6, ['#4c5052', '#6c7071', '#545859'], .6); g.filter = 'none'; spot(3500, .3, 1.3, ['#3c3f41', '#7f8384'], .5); spot(60, 1, 3.5, ['#2b2d2f'], .5);
  });
  t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(4, 4); return t;
}

export function furnish(scene, renderer) {
  scene.background = new THREE.Color('#23282c'); scene.fog = new THREE.Fog('#23282c', 5.5, 11);
  const light = () => { const p = new THREE.PMREMGenerator(renderer); scene.environment?.dispose(); scene.environment = p.fromScene(new RoomEnvironment(), .04).texture; p.dispose(); };
  light(); renderer.domElement.addEventListener('webglcontextrestored', light); scene.environmentIntensity = .22; scene.environmentRotation.x = Math.PI / 2;
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(24, 24), std({ map: concrete(), roughness: .85 })); floor.position.z = -.001; floor.receiveShadow = true; scene.add(floor);
  const line = new THREE.MeshStandardMaterial({ color: '#c9a227', roughness: .8 });            // yellow line round the cell
  for (const [w, h, x, y] of [[2.9, .06, 0, 1.25], [2.9, .06, 0, -1.25], [.06, 2.56, 1.45, 0], [.06, 2.56, -1.45, 0]]) { const o = new THREE.Mesh(new THREE.PlaneGeometry(w, h), line); o.position.set(x, y, .001); o.receiveShadow = true; scene.add(o); }
  scene.add(new THREE.HemisphereLight('#c9d6e2', '#3a3a38', .4));
  const lamp = new THREE.SpotLight('#fff1dc', 24, 9, .62, .65, 2); lamp.position.set(1.5, 2.3, 4.1); lamp.target.position.set(0, 0, .85); lamp.castShadow = true;
  lamp.shadow.mapSize.set(2048, 2048); lamp.shadow.bias = -.0004; lamp.shadow.normalBias = .004; lamp.shadow.camera.near = 1; lamp.shadow.camera.far = 8; lamp.shadow.radius = 3; scene.add(lamp, lamp.target);
  const back = new THREE.DirectionalLight('#8fb2d6', .9); back.position.set(-2, -3, 2.4); scene.add(back);                  // cool edge light from behind
}

/** The arc: a blue-white light at the wire tip, a few sparks. No fast flicker: that can hurt people with photosensitive epilepsy. */
export function makeArc() {
  const g = new THREE.Group(), glow = paint(128, 128, (c, w) => { const q = c.createRadialGradient(64, 64, 0, 64, 64, 64); q.addColorStop(0, 'rgba(255,255,255,1)'); q.addColorStop(.12, 'rgba(214,236,255,.9)'); q.addColorStop(.4, 'rgba(110,170,255,.22)'); q.addColorStop(1, 'rgba(60,120,255,0)'); c.fillStyle = q; c.fillRect(0, 0, w, w); });
  const halo = new THREE.Sprite(new THREE.SpriteMaterial({ map: glow, blending: THREE.AdditiveBlending, depthWrite: false, depthTest: false, transparent: true })); halo.scale.setScalar(.15);
  const core = new THREE.Mesh(new THREE.SphereGeometry(.0035, 16, 12), new THREE.MeshBasicMaterial({ color: '#ffffff' })), lamp = new THREE.PointLight('#a8d0ff', .5, 1.4, 2), n = 26;
  const P = new Float32Array(3 * n), S = Array.from({ length: n }, () => ({ t: 9, v: [0, 0, 0], x: [0, 0, 0], life: 0 })), geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(P, 3));
  const sparks = new THREE.Points(geo, new THREE.PointsMaterial({ color: '#ffb457', size: .0055, blending: THREE.AdditiveBlending, transparent: true, depthWrite: false })); sparks.frustumCulled = false;
  g.add(core, halo, lamp);
  return { group: g, sparks, tick(on, at, dt, seen) {
    g.visible = on; if (on) { g.position.fromArray(at); halo.visible = seen; lamp.position.set(0, 0, .03); const k = calm ? 1 : 1 + .07 * Math.sin(performance.now() / 260); lamp.intensity = .5 * k; halo.scale.setScalar(.17 * k); }
    S.forEach((s, i) => {
      s.t += dt;
      if (s.t > s.life && on && !calm && Math.random() < dt * 5) { const a = Math.random() * 6.283, v = .2 + Math.random() * .7; Object.assign(s, { t: 0, life: .2 + Math.random() * .4, v: [v * Math.cos(a), v * Math.sin(a), .5 + Math.random()], x: [...at], low: at[2] - .12 }); }
      const live = s.t < s.life; if (live) { s.v[2] -= 9.81 * dt; s.x = s.x.map((x, k) => x + s.v[k] * dt); if (s.x[2] < s.low) s.life = 0; }
      P.set(live ? s.x : [0, 0, -9], 3 * i);
    });
    geo.attributes.position.needsUpdate = true; sparks.visible = !calm;
  } };
}

// ---- colour of a weld bead by its age: white-hot, orange, dark red, then steel ----
const HEAT = [[0, 6, 4.2, 2.2], [1.5, 3.6, 1.5, .35], [5, 1.3, .3, .03], [11, .25, .03, 0], [16, 0, 0, 0]];
export function heat(age, out) {
  const k = HEAT.findIndex(h => h[0] > age); if (k < 1) return out.setRGB(0, 0, 0);
  const a = HEAT[k - 1], b = HEAT[k], t = (age - a[0]) / (b[0] - a[0]); return out.setRGB(...[1, 2, 3].map(i => a[i] + (b[i] - a[i]) * t));
}

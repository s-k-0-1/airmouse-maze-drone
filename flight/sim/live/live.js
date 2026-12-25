import * as T from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
const $ = (i) => document.getElementById(i), css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const COL = { bg: css('--bg'), line: css('--line'), ink: css('--ink'), soft: css('--soft'), wood: css('--wood'), drone: css('--drone'), good: css('--good'), warn: css('--warn'), bad: css('--bad') };
const GUARD = 0.212, WALL = 2.44; // half the drone's width with guards; height of the panels
let W = null, A = null, D = [], view = 'chase', hoursOff = 0, fresh = 0;
const send = (u) => fetch(u, { method: 'POST', headers: { 'X-Airmouse': '1' } }).then((r) => { if (!r.ok) throw 0; }).catch(() => { $('note').textContent = 'That command did not reach the drone.'; });

// ---- 3D world ----
const gl = new T.WebGLRenderer({ canvas: $('gl'), antialias: true }); gl.setPixelRatio(Math.min(devicePixelRatio, 1.75)); gl.autoClear = false; gl.shadowMap.enabled = true; gl.shadowMap.type = T.PCFSoftShadowMap;
const scene = new T.Scene(), cam = new T.PerspectiveCamera(52, 1, 0.05, 80), eye = new T.PerspectiveCamera(57, 640 / 404, 0.04, 30); cam.up.set(0, 0, 1); scene.background = new T.Color(0x1b2327);
scene.add(new T.HemisphereLight(0xffffff, 0x77705f, 1.9)); const sun = new T.DirectionalLight(0xfff1dc, 2.1); sun.castShadow = true; sun.shadow.mapSize.set(1024, 1024); Object.assign(sun.shadow.camera, { left: -4, right: 4, top: 4, bottom: -4, near: 0.5, far: 14 }); sun.shadow.bias = -0.002; scene.add(sun, sun.target);
const orb = new OrbitControls(cam, $('gl')); orb.enabled = false; orb.enableDamping = true;
const world = new T.Group(), walls = new T.Group(); scene.add(world); world.add(walls);
const grain = (() => { const c = document.createElement('canvas'); c.width = 256; c.height = 512; const g = c.getContext('2d'); g.fillStyle = '#d8ab70'; g.fillRect(0, 0, 256, 512); for (let i = 0; i < 340; i++) { const x = Math.random() * 256; g.strokeStyle = `rgba(${110 + Math.random() * 40},${70 + Math.random() * 30},30,${0.04 + Math.random() * 0.1})`; g.lineWidth = 0.5 + Math.random() * 2; g.beginPath(); g.moveTo(x, 0); g.bezierCurveTo(x + Math.random() * 14 - 7, 170, x + Math.random() * 14 - 7, 340, x + Math.random() * 8 - 4, 512); g.stroke(); } const t = new T.CanvasTexture(c); t.colorSpace = T.SRGBColorSpace; t.wrapS = t.wrapT = T.RepeatWrapping; return t; })();
const wallMat = new T.MeshLambertMaterial({ map: grain }), topMat = new T.MeshLambertMaterial({ color: 0x8a6334 });
const PAINT = { cloth: 0xc9343f, skin: 0xc08c69, trousers: 0x35526e, rubble: 0x8d8a83, bag: 0x3f5f4a, carton: 0xa98550 };
function limb(b, color) { // people are made of rounded parts, the size and place the sensors really see
  const s = [b[3] - b[0], b[4] - b[1], b[5] - b[2]], k = s.indexOf(Math.max(...s)), o = s.filter((_, i) => i !== k), r = Math.min(...o) / 2, long = s[k] > 1.35 * Math.max(...o);
  const m = new T.Mesh(long ? new T.CapsuleGeometry(r, s[k] - 2 * r, 6, 14) : new T.SphereGeometry(0.5, 20, 14), new T.MeshLambertMaterial({ color }));
  if (long) { m.rotation.set(k === 2 ? Math.PI / 2 : 0, 0, k === 0 ? Math.PI / 2 : 0); const wide = Math.max(...o) / (2 * r); if (k === 0) m.scale.set(s[1] > s[2] ? wide : 1, 1, s[1] > s[2] ? 1 : wide); else if (k === 1) m.scale.set(s[0] > s[2] ? wide : 1, 1, s[0] > s[2] ? 1 : wide); else m.scale.set(s[0] > s[1] ? wide : 1, 1, s[0] > s[1] ? 1 : wide); } else m.scale.set(s[0] * 1.12, s[1] * 1.12, s[2] * 1.08);
  return m;
}
function build() {
  world.traverse((o) => o.geometry?.dispose()); walls.clear(); world.clear(); world.add(walls);
  const n = W.boxes.filter((b) => b.m === 'wall').length, G = new T.BoxGeometry(1, 1, 1), I = new T.InstancedMesh(G, [wallMat, wallMat, wallMat, wallMat, topMat, topMat], n), M = new T.Matrix4(); let i = 0; I.castShadow = I.receiveShadow = true; I.frustumCulled = false;
  for (const { b, m, p } of W.boxes) {
    const s = [b[3] - b[0], b[4] - b[1], b[5] - b[2]], c = [(b[0] + b[3]) / 2, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2];
    if (m === 'wall') { I.setMatrixAt(i++, M.makeScale(...s).setPosition(...c)); continue; }
    const o = p ? limb(b, PAINT[m] ?? 0x999999) : new T.Mesh(new T.BoxGeometry(...s), new T.MeshLambertMaterial({ color: PAINT[m] ?? 0x8d8a83 })); o.position.set(...c); o.castShadow = o.receiveShadow = true; world.add(o);
  }
  walls.add(I);
  const f = document.createElement('canvas'); f.width = f.height = 1024; const g = f.getContext('2d'); g.fillStyle = '#a9aca4'; g.fillRect(0, 0, 1024, 1024); for (let k = 0; k < 9000; k++) { g.fillStyle = `rgba(${Math.random() < 0.5 ? '70,72,68' : '215,217,210'},.09)`; g.fillRect(Math.random() * 1024, Math.random() * 1024, 2 + Math.random() * 3, 2 + Math.random() * 3); } g.strokeStyle = 'rgba(60,64,60,.35)'; g.lineWidth = 4; g.strokeRect(0, 0, 1024, 1024);
  const t = new T.CanvasTexture(f); t.colorSpace = T.SRGBColorSpace; t.wrapS = t.wrapT = T.RepeatWrapping; t.repeat.set(23, 23); t.anisotropy = 8; const fl = new T.Mesh(new T.PlaneGeometry(23, 23), new T.MeshLambertMaterial({ map: t })); fl.position.set(7.5, 7.5, 0); fl.receiveShadow = true; world.add(fl);
  const pad = new T.Mesh(new T.BoxGeometry(0.61, 0.61, 0.006), new T.MeshLambertMaterial({ color: 0xe0742a })); pad.position.set(W.pad[0], W.pad[1], 0.003); pad.receiveShadow = true; world.add(pad);
}
// ---- the drone, true size ----
const drone = new T.Group(), spin = []; let puck; scene.add(drone);
{ const add = (geo, color, x, y, z, more = {}) => { const m = new T.Mesh(geo, new T.MeshLambertMaterial({ color, ...more })); m.position.set(x, y, z); m.castShadow = true; drone.add(m); return m; }, cyl = (r, h) => { const g = new T.CylinderGeometry(r, r, h, 28); g.rotateX(Math.PI / 2); return g; };
  add(new T.BoxGeometry(0.15, 0.075, 0.03), 0x20272b, 0, 0, 0); add(new T.BoxGeometry(0.13, 0.045, 0.045), 0x2d6fd1, -0.01, 0, -0.04); add(new T.BoxGeometry(0.1, 0.08, 0.022), 0x2f7d4f, -0.01, 0, 0.028);
  puck = add(cyl(0.036, 0.034), 0x111416, 0, 0, 0.07); add(cyl(0.04, 0.014), 0x3a444a, 0, 0, 0.046); const slot = new T.Mesh(new T.BoxGeometry(0.008, 0.03, 0.014), new T.MeshBasicMaterial({ color: 0xff4636 })); slot.position.set(0.034, 0, 0); puck.add(slot);
  const c = add(new T.BoxGeometry(0.026, 0.124, 0.029), 0xc9d0d2, 0.12, 0, 0); c.rotation.y = 24 * Math.PI / 180;
  for (const [x, y] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) { const a = add(new T.BoxGeometry(0.16, 0.016, 0.01), 0x20272b, x * 0.057, y * 0.057, 0); a.rotation.z = Math.atan2(y, x); add(cyl(0.014, 0.022), 0x8f9aa0, x * 0.113, y * 0.113, 0.012); const g = add(new T.TorusGeometry(0.097, 0.004, 8, 44), 0xf2a33c, x * 0.113, y * 0.113, 0.02); g.scale.z = 3.4; const p = add(new T.BoxGeometry(0.176, 0.017, 0.002), 0x11161a, x * 0.113, y * 0.113, 0.028); spin.push([p, x * y]); add(new T.CircleGeometry(0.088, 32), 0xaec3cf, x * 0.113, y * 0.113, 0.03, { transparent: true, opacity: 0.17, depthWrite: false, side: T.DoubleSide }).castShadow = false; add(cyl(0.004, 0.07), 0x20272b, x * 0.05, y * 0.05, -0.045); } }
// ---- what the sensors see, drawn into the world ----
const hits = new T.Points(new T.BufferGeometry(), new T.PointsMaterial({ size: 5, sizeAttenuation: false, vertexColors: true })), fan = new T.LineSegments(new T.BufferGeometry(), new T.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.22, depthWrite: false })), extra = new T.Group();
const strip = (color, op = 1) => { const l = new T.Line(new T.BufferGeometry(), new T.LineBasicMaterial({ color, transparent: true, opacity: op })); l.frustumCulled = false; extra.add(l); return l; }, trail = strip(COL.drone, 0.5), near = strip(COL.bad), goal = new T.Mesh(new T.RingGeometry(0.1, 0.13, 32), new T.MeshBasicMaterial({ color: COL.good, side: T.DoubleSide })); hits.frustumCulled = fan.frustumCulled = false; extra.add(hits, fan, goal); scene.add(extra);
let route = null; const routeMat = new T.MeshBasicMaterial({ color: COL.good });
const tone = (d) => new T.Color(d < 0.36 ? COL.bad : d < 0.48 ? COL.warn : '#4fd6d0');
function sensors() {
  const P = A.points, z = 1.2, c = [], p = [], f = [], fc = []; let best = 9, bx = 0, by = 0;
  for (let i = 0; i < P.length; i++) { const [x, y] = P[i], d = Math.hypot(x - A.x, y - A.y), t = tone(d); p.push(x, y, z); c.push(t.r, t.g, t.b); if (d < best) { best = d; bx = x; by = y; } if (i % 4 === 0) { f.push(A.x, A.y, z, x, y, z); fc.push(0.1, 0.2, 0.2, t.r, t.g, t.b); } }
  const set = (o, v, k) => { o.geometry.dispose(); o.geometry = new T.BufferGeometry(); o.geometry.setAttribute('position', new T.Float32BufferAttribute(v, 3)); if (k) o.geometry.setAttribute('color', new T.Float32BufferAttribute(k, 3)); };
  set(hits, p, c); set(fan, f, fc); set(near, best < 0.5 ? [A.x, A.y, z, bx, by, z] : []); set(trail, A.trail.flatMap((q) => [q[0], q[1], 0.02]));
  if (route) { extra.remove(route); route.geometry.dispose(); route = null; } const R = A.path; if (R.length > 2 && A.armed) { route = new T.Mesh(new T.TubeGeometry(new T.CatmullRomCurve3(R.map((q) => new T.Vector3(q[0], q[1], 1.02))), Math.min(160, R.length * 3), 0.011, 6), routeMat); extra.add(route); goal.position.set(...R[R.length - 1], 1.02); } goal.visible = !!route;
}
// ---- flat instruments ----
function laser() {
  const c = $('laser'), g = c.getContext('2d'), m = c.width / 2, k = m / 3.1; g.clearRect(0, 0, c.width, c.height); g.lineWidth = 1.5; g.font = '17px system-ui'; g.fillStyle = COL.soft; g.strokeStyle = COL.line; for (const r of [1, 2, 3]) { g.beginPath(); g.arc(m, m, r * k, 0, 7); g.stroke(); g.fillText(r + ' m', m + 5, m - r * k + 19); }
  const now = performance.now() / 1000 % 0.182 / 0.182 * 2 * Math.PI; if (A.scan.length) { g.strokeStyle = '#4fd6d055'; g.lineWidth = 3; g.beginPath(); g.moveTo(m, m); g.lineTo(m + Math.sin(now) * 3 * k, m - Math.cos(now) * 3 * k); g.stroke(); }
  for (const [a, d] of A.scan) { if (d > 3.1) continue; const q = a * Math.PI / 180, x = m + Math.sin(q) * d * k, y = m - Math.cos(q) * d * k; g.fillStyle = d < 0.36 ? COL.bad : d < 0.48 ? COL.warn : '#4fd6d0'; g.fillRect(x - 2.5, y - 2.5, 5, 5); }
  g.strokeStyle = COL.ink; g.lineWidth = 2; const s = GUARD * k; g.strokeRect(m - s, m - s, 2 * s, 2 * s); g.fillStyle = COL.drone; g.beginPath(); g.moveTo(m, m - s * 0.8); g.lineTo(m + s * 0.5, m + s * 0.5); g.lineTo(m - s * 0.5, m + s * 0.5); g.fill();
}
function depth() { const c = $('depth'), g = c.getContext('2d'); g.fillStyle = '#0b0e10'; g.fillRect(0, 0, 32, 21); if (!A.depth) return; A.depth.forEach((r, j) => r.forEach((d, i) => { if (!d) return; const q = Math.min(1, Math.max(0, (d / 10 - 0.6) / 3.6)); g.fillStyle = `hsl(${8 + 215 * q} 78% ${62 - 26 * q}%)`; g.fillRect(i, j, 1, 1); })); }
function map() {
  const c = $('map'), g = c.getContext('2d'), M = 38, S = 53, X = (x) => M + x * S, Y = (y) => M + (15 - y) * S; g.clearRect(0, 0, c.width, c.height); g.fillStyle = '#24483c'; A.done.forEach((r, j) => r.forEach((d, i) => { if (d) g.fillRect(X(i), Y(j + 1), S, S); }));
  g.fillStyle = COL.soft; g.font = '18px system-ui'; g.textAlign = 'center'; for (let i = 0; i < 15; i++) { g.fillText(String.fromCharCode(65 + i), X(i + 0.5), 26); g.fillText(i + 1, 18, Y(i + 0.5) + 6); }
  g.strokeStyle = COL.line; g.lineWidth = 1; g.beginPath(); for (let i = 0; i <= 15; i++) { g.moveTo(X(i), Y(0)); g.lineTo(X(i), Y(15)); g.moveTo(X(0), Y(i)); g.lineTo(X(15), Y(i)); } g.stroke();
  g.strokeStyle = COL.wood; g.lineWidth = 6; g.lineCap = 'round'; g.beginPath(); A.h.forEach((r, j) => r.forEach((w, i) => { if (w === 1) { g.moveTo(X(i), Y(j)); g.lineTo(X(i + 1), Y(j)); } })); A.v.forEach((r, j) => r.forEach((w, i) => { if (w === 1) { g.moveTo(X(i), Y(j)); g.lineTo(X(i), Y(j + 1)); } })); g.stroke();
  const L = (P, col, w) => { if (P.length < 2) return; g.strokeStyle = col; g.lineWidth = w; g.beginPath(); P.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1])))); g.stroke(); }; L(A.trail, COL.drone + '88', 2); L(A.path, COL.good, 4);
  g.strokeStyle = COL.soft; g.lineWidth = 2; g.strokeRect(X(0.5) - 16, Y(-0.5) - 16, 32, 32); A.tags.forEach((t) => { g.fillStyle = COL.warn; g.beginPath(); g.arc(X(t.x), Y(t.y), 17, 0, 7); g.fill(); g.fillStyle = '#221a08'; g.font = 'bold 21px system-ui'; g.fillText(t.n, X(t.x), Y(t.y) + 7); });
  g.save(); g.translate(X(A.x), Y(A.y)); g.rotate(-A.yaw); g.fillStyle = COL.drone; g.beginPath(); g.moveTo(22, 0); g.lineTo(-13, 13); g.lineTo(-6, 0); g.lineTo(-13, -13); g.fill(); g.restore();
}
const NAMES = { WAIT: 'On the pad', TAKEOFF: 'Taking off', EXPLORE: 'Searching the maze', RETURN: 'Flying back', LAND: 'Landing', DONE: 'Landed', FINISHED: 'Landed' };
function text() {
  const n = A.done.flat().reduce((a, b) => a + b, 0), fly = A.state === 'EXPLORE' || A.state === 'RETURN'; $('state').textContent = NAMES[A.state] ?? A.state; $('start').disabled = !(A.state === 'WAIT' && A.ready); $('hz').textContent = A.lidar + ' turns/s'; $('cells').textContent = n + ' of 225'; $('seen').textContent = A.dets.length ? 'person seen' : '';
  $('reason').textContent = fly ? A.why : A.state === 'WAIT' ? (A.ready ? 'Ready' : 'Waiting for: ' + Object.entries(A.checks).filter((q) => !q[1]).map((q) => q[0].toLowerCase()).slice(0, 3).join(', ')) : NAMES[A.state]; const gap = Math.max(0, A.gap - GUARD), i = $('gapbar').firstElementChild; i.style.width = Math.min(100, gap / 0.5 * 100) + '%'; i.style.background = A.gap < 0.36 ? COL.bad : A.gap < 0.42 ? COL.warn : COL.good;
  const p = Math.hypot(...A.push) * 100; $('gaptext').textContent = A.gap > 8 ? '' : `Nearest wall ${(gap * 100).toFixed(0)} cm from the guard` + (fly ? `, speed limit now ${A.allowed.toFixed(1)} m/s` : '') + (p > 1 ? `, path moved ${p.toFixed(0)} cm away from it` : '');
  const rows = [['Time', Math.floor(A.time / 60) + ':' + String(Math.floor(A.time % 60)).padStart(2, '0')], ['Survivors', A.tags.length], ['Height', A.z.toFixed(2) + ' m'], ['Speed', A.speed.toFixed(2) + ' m/s'], ['Battery', A.battery == null ? '–' : Math.round(A.battery * 100) + ' %', A.battery < 0.28], ['Laser fixes lost', A.fails], ['Wall touches', D.at(-1)?.contacts ?? 0, D.at(-1)?.contacts > 0]];
  $('tele').replaceChildren(...rows.map(([k, v, b]) => { const e = document.createElement('div'), s = document.createElement('span'), q = document.createElement('b'); e.className = b ? 'bad' : ''; s.textContent = k; q.textContent = v; e.append(s, q); return e; })); const last = A.log.at(-1); if (last && !hold) $('note').textContent = last[1];
}
let hold = '';
// ---- live link ----
async function loadWorld() { W = await (await fetch('/world')).json(); if (!$('maze').options.length) for (const m of W.mazes) $('maze').add(new Option('Maze ' + m, m)); $('maze').value = W.maze; build(); if (view !== 'chase') setView(view); }
const es = new EventSource('/live');
es.onmessage = (e) => { const o = JSON.parse(e.data); if (o.n) { hold = o.n.note; if (hold) $('note').textContent = hold; if (!W || W.maze !== o.n.maze) loadWorld(); if (o.n.note.startsWith('Starting')) { D = []; A = null; $('state').textContent = 'Getting ready'; $('start').disabled = true; } }
  if (o.d) { o.d.at = performance.now(); if (D.length && o.d.t < D.at(-1).t) D = []; D.push(o.d); if (D.length > 40) D.shift(); } if (o.a) { A = o.a; sensors(); laser(); depth(); map(); text(); } };
es.onerror = () => { $('state').textContent = 'No connection'; $('note').textContent = 'Is "python3 -m sim.live" still running?'; };
const qa = new T.Quaternion(), qb = new T.Quaternion(), pos = new T.Vector3(), head = new T.Vector3(1, 0, 0), look = new T.Vector3(); let snap = true, seenT = 0, ring = 0;
const quat = (q, o) => o.set(q[1], q[2], q[3], q[0]);
function pose(now) { // shown 0.12 s late, so that motion between reports is smooth
  if (D.length < 2) { if (D.length) { drone.position.set(...D[0].p); quat(D[0].q, drone.quaternion); } return; }
  const L = D.at(-1), off = L.at - L.t * 1000; hoursOff = hoursOff ? Math.max(Math.min(off, hoursOff + 400), hoursOff + (off - hoursOff) * 0.02) : off; if (Math.abs(off - hoursOff) > 1000) hoursOff = off; const t = (now - hoursOff) / 1000 - 0.12; let i = D.length - 2; while (i > 0 && D[i].t > t) i--; const a = D[i], b = D[i + 1], f = Math.min(1, Math.max(0, (t - a.t) / (b.t - a.t)));
  drone.position.set(...a.p).lerp(pos.set(...b.p), f); drone.quaternion.copy(quat(a.q, qa)).slerp(quat(b.q, qb), f); const w = b.thr.reduce((x, y) => x + y, 0); ring += Math.sqrt(Math.max(0, w)) * 0.22; spin.forEach(([p, s]) => { p.rotation.z = ring * s; }); puck.rotation.z = -now * 0.0345;
}
function setView(v) { view = v; document.querySelectorAll('[data-v]').forEach((b) => b.classList.toggle('on', b.dataset.v === v)); orb.enabled = v === 'free'; if (v === 'free') { orb.target.copy(drone.position); cam.position.copy(drone.position).add(new T.Vector3(-2, -3, 3)); } if (v === 'above') { cam.position.set(7.5, 5.4, 18.5); cam.lookAt(7.5, 7.2, 0); } snap = true; }
const gc = $('cam').getContext('2d'); let tcam = 0;
function camera() {
  const c = W.camera, p = c.pitch_deg * Math.PI / 180; eye.fov = c.vfov_deg; eye.aspect = Math.tan(c.hfov_deg * Math.PI / 360) / Math.tan(c.vfov_deg * Math.PI / 360); eye.updateProjectionMatrix(); eye.position.set(...c.offset).applyQuaternion(drone.quaternion).add(drone.position); eye.up.set(Math.sin(p), 0, Math.cos(p)).applyQuaternion(drone.quaternion); eye.lookAt(look.set(Math.cos(p), 0, -Math.sin(p)).applyQuaternion(drone.quaternion).add(eye.position));
  extra.visible = drone.visible = false; walls.scale.z = 1; const r = gl.getPixelRatio(), s = gl.getSize(new T.Vector2()), w = Math.min(640 / r, s.x), h = w * 404 / 640; if (h > s.y) return; gl.setViewport(0, s.y - h, w, h); gl.setScissor(0, s.y - h, w, h); gl.setScissorTest(true); gl.clear(); gl.render(scene, eye); gl.setScissorTest(false); extra.visible = drone.visible = true;
  gc.drawImage(gl.domElement, 0, 0, w * r, h * r, 0, 0, 640, 404); if (!A) return; gc.lineWidth = 3; gc.font = '600 17px system-ui'; for (const [x0, y0, x1, y1] of A.dets) { gc.strokeStyle = gc.fillStyle = COL.warn; gc.strokeRect(x0 * 640, y0 * 404, (x1 - x0) * 640, (y1 - y0) * 404); gc.fillText('person', x0 * 640 + 4, Math.max(18, y0 * 404 - 6)); }
}
const marks = new Map();
function tags(w, h) { const T_ = A?.tags ?? []; for (const [n, e] of marks) if (!T_.some((t) => t.n === n)) { e.remove(); marks.delete(n); } for (const t of T_) { let e = marks.get(t.n); if (!e) { e = document.createElement('div'); e.textContent = 'Survivor ' + t.n; $('tags').append(e); marks.set(t.n, e); } look.set(t.x, t.y, 0.75).project(cam); e.style.display = look.z < 1 && Math.abs(look.x) < 1.05 && Math.abs(look.y) < 1.05 ? '' : 'none'; e.style.left = (look.x + 1) / 2 * w + 'px'; e.style.top = (1 - look.y) / 2 * h + 'px'; } }
let before = performance.now();
function frame(now) {
  requestAnimationFrame(frame); const dt = Math.min(0.1, (now - before) / 1000); before = now; if (!W) return; const w = $('world').clientWidth, h = $('world').clientHeight, s = gl.getSize(new T.Vector2()); if (s.x !== w || s.y !== h) { gl.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix(); }
  pose(now); sun.position.copy(drone.position).add(pos.set(-1.6, -2.2, 6)); sun.target.position.copy(drone.position);
  if (now - tcam > 66) { tcam = now; camera(); }
  if (view === 'chase') { const f = look.set(1, 0, 0).applyQuaternion(drone.quaternion); f.z = 0; f.normalize(); head.lerp(f, snap ? 1 : 1 - Math.exp(-dt * 1.6)).normalize(); const q = pos.copy(drone.position).addScaledVector(head, -1.75); q.z = 3.0; cam.position.lerp(q, snap ? 1 : 1 - Math.exp(-dt * 4)); cam.lookAt(look.copy(drone.position).addScaledVector(head, 0.55).setZ(0.75)); snap = false; } else if (view === 'free') orb.update();
  walls.scale.z = view === 'above' ? 0.55 : 0.58; gl.setViewport(0, 0, w, h); gl.clear(); gl.render(scene, cam); tags(w, h);
}
requestAnimationFrame(frame);
document.querySelectorAll('[data-v]').forEach((b) => { b.onclick = () => setView(b.dataset.v); }); document.querySelectorAll('[data-c]').forEach((b) => { b.onclick = () => { const cut = b.id === 'laserb' && b.textContent !== 'Cut laser'; send('/do?c=' + (cut ? 'laser_on' : b.dataset.c)); if (b.id === 'laserb') b.textContent = cut ? 'Cut laser' : 'Laser back on'; }; });
$('start').onclick = () => send('/do?c=start'); $('again').onclick = () => { $('laserb').textContent = 'Cut laser'; send('/fly?maze=' + $('maze').value); }; let arm = 0; $('stop').onclick = () => { if (performance.now() - arm < 3000) { send('/do?c=stop'); arm = 0; $('stop').textContent = 'Motors off'; } else { arm = performance.now(); $('stop').textContent = 'Press again: it will fall'; setTimeout(() => { $('stop').textContent = 'Motors off'; }, 3000); } };

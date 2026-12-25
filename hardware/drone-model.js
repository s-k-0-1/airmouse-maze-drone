// Our drone, drawn from the same numbers the simulator flies (flight/config/drone.yaml). Millimetres: y up, z forward, origin = body centre.
import * as T from 'three';

export const SIZE = { motor: 113, guard: 99, leg: 90, prop: 89, laserUp: 70, camForward: 120, camTilt: 24, flowBack: 50, flowDown: 50 };
const { motor: A, guard: GR, leg: LEG, prop: PR } = SIZE;

function weave() {
  const c = document.createElement('canvas'); c.width = c.height = 32; const g = c.getContext('2d');
  for (let y = 0; y < 4; y++) for (let x = 0; x < 4; x++) { g.fillStyle = (x + y) % 4 < 2 ? '#30353a' : '#1d2124'; g.fillRect(x * 8, y * 8, 8, 8); }
  const t = new T.CanvasTexture(c); t.wrapS = t.wrapT = T.RepeatWrapping; t.repeat.set(0.045, 0.045); t.colorSpace = T.SRGBColorSpace; return t;
}
const mat = (color, roughness = 0.6, metalness = 0, more = {}) => new T.MeshStandardMaterial({ color, roughness, metalness, ...more });

export function buildDrone() {
  const M = {
    carbon: mat('#ffffff', 0.38, 0.15, { map: weave() }), black: mat('#22262a', 0.55), glass: mat('#07090c', 0.12, 0.3), tpu: mat('#f0641e', 0.62), alu: mat('#c3cad1', 0.3, 0.75),
    steel: mat('#8d969e', 0.3, 0.85), green: mat('#1f6b4c', 0.5), pcb: mat('#15181c', 0.45), chip: mat('#3a4046', 0.4), fin: mat('#4a5157', 0.35, 0.6), blade: mat('#dfe5ea', 0.3, 0, { side: T.DoubleSide }),
    batt: mat('#2a5fb8', 0.45), label: mat('#f2f4f6', 0.6), yellow: mat('#f2b91d', 0.5), red: mat('#c62f2b', 0.5), port: mat('#aeb6bd', 0.3, 0.8), gold: mat('#d9a441', 0.35, 0.8),
  };
  const D = new T.Group(), G = {};
  const grp = (n) => { if (!G[n]) { G[n] = new T.Group(); G[n].name = n; D.add(G[n]); } return G[n]; };
  const put = (n, geo, m, x = 0, y = 0, z = 0, rx = 0, ry = 0, rz = 0) => { const h = new T.Mesh(geo, M[m]); h.position.set(x, y, z); h.rotation.set(rx, ry, rz); h.castShadow = h.receiveShadow = true; grp(n).add(h); return h; };
  const box = (w, h, d) => new T.BoxGeometry(w, h, d), cyl = (r, h, r2 = r, s = 48) => new T.CylinderGeometry(r2, r, h, s);
  const rr = (w, d, r) => { const s = new T.Shape(), x = w / 2, y = d / 2; s.moveTo(-x + r, -y); s.lineTo(x - r, -y); s.absarc(x - r, -y + r, r, -Math.PI / 2, 0); s.lineTo(x, y - r); s.absarc(x - r, y - r, r, 0, Math.PI / 2); s.lineTo(-x + r, y); s.absarc(-x + r, y - r, r, Math.PI / 2, Math.PI); s.lineTo(-x, -y + r); s.absarc(-x + r, -y + r, r, Math.PI, 1.5 * Math.PI); return s; };
  const slab = (s, h, bev = 0.5) => { const g = new T.ExtrudeGeometry(s, { depth: h - 2 * bev, bevelEnabled: bev > 0, bevelThickness: bev, bevelSize: bev, bevelSegments: 2, curveSegments: 20 }); g.translate(0, 0, bev); g.rotateX(-Math.PI / 2); g.scale(1, 1, -1); const i = g.attributes.position; for (let k = 0; k < i.count; k += 3) for (const a of [i, g.attributes.normal, g.attributes.uv]) for (let c = 0; c < a.itemSize; c++) { const q = a.array[(k + 1) * a.itemSize + c]; a.array[(k + 1) * a.itemSize + c] = a.array[(k + 2) * a.itemSize + c]; a.array[(k + 2) * a.itemSize + c] = q; } g.computeVertexNormals(); return g; };
  const hole = (s, x, z, r) => { const p = new T.Path(); p.absarc(x, z, r, 0, 2 * Math.PI, true); s.holes.push(p); };
  const tube = (n, pts, r, m) => put(n, new T.TubeGeometry(new T.CatmullRomCurve3(pts.map((p) => new T.Vector3(...p))), 40, r, 10), m);
  const corners = [[1, 1], [-1, 1], [1, -1], [-1, -1]];

  // --- frame: arms and upper plate (0 to 7 mm), lower plate (-35 mm)
  for (const [i, [sx, sz]] of corners.entries()) {
    const s = rr(15, 172, 6), a = slab(s, 5); put('frame', a, 'carbon', sx * A * 0.5, 0, sz * A * 0.5, 0, Math.atan2(sx, sz), 0);
    put('frame', cyl(17, 5), 'carbon', sx * A, 2.5, sz * A);
    // --- motor 2807: base, bell, magnets gap, cap
    const m = 'motor' + i; put(m, cyl(12, 5), 'steel', sx * A, 7.5, sz * A); put(m, cyl(16.5, 3), 'gold', sx * A, 11.5, sz * A); put(m, cyl(17, 15), 'black', sx * A, 21, sz * A); put(m, cyl(17.2, 1.6), 'tpu', sx * A, 27, sz * A); put(m, cyl(17, 4, 11), 'black', sx * A, 30.5, sz * A); put(m, cyl(2.5, 14), 'steel', sx * A, 38, sz * A);
    for (const k of [-3.2, 0, 3.2]) { const c = Math.SQRT1_2, o = [sx * c, sz * c]; tube('cables', [[sx * 22 + k * c * sz, 9, sz * 22 - k * c * sx], [sx * 50 + k * c * sz, 7.2, sz * 50 - k * c * sx], [sx * (A - 13) + k * c * sz, 7.2, sz * (A - 13) - k * c * sx]], 1.3, 'black'); }
    // --- propeller, 7 inch, three blades; front right and rear left turn counter-clockwise
    const dir = sx * sz > 0 ? 1 : -1, pr = 'prop' + i; put(pr, cyl(8.5, 8), 'blade', sx * A, 37, sz * A); put(pr, cyl(5.5, 5, 4), 'steel', sx * A, 43, sz * A);
    for (let b = 0; b < 3; b++) { const h = put(pr, blade(dir), 'blade', sx * A, 37, sz * A); h.rotation.y = b * 2 * Math.PI / 3 + 0.5 + i * 0.7; }
    // --- full guard ring, 198 mm across, held by four spokes under the propeller
    const prof = [[GR - 5, 26], [GR - 1.5, 26], [GR, 28], [GR, 45], [GR - 1.5, 48], [GR - 3.5, 48], [GR - 4, 45], [GR - 4, 30], [GR - 5, 29], [GR - 5, 26]].map(([x, y]) => new T.Vector2(x, y));
    put('guard', new T.LatheGeometry(prof, 120), 'tpu', sx * A, 0, sz * A);
    for (let k = 0; k < 4; k++) { const t = Math.atan2(sx, sz) + Math.PI / 4 + k * Math.PI / 2, L = GR - 20, e = new T.Mesh(box(4.5, 6, L), M.tpu), H = new T.Group(); e.position.set(0, 0, L / 2); e.castShadow = e.receiveShadow = true; H.add(e); H.position.set(sx * A + Math.sin(t) * 16, 3, sz * A + Math.cos(t) * 16); H.rotation.set(-Math.atan2(24, L), t, 0, 'YXZ'); grp('guard').add(H); }
    put('guard', cyl(19, 3), 'tpu', sx * A, -1.5, sz * A);
    // --- leg
    const lg = 'leg' + i; { const p = new T.Vector3(sx * A, -3, sz * A), q = new T.Vector3(sx * (A + 5), -LEG + 8, sz * (A + 5)), h = put(lg, cyl(5, p.distanceTo(q), 8.5), 'tpu', ...p.clone().add(q).multiplyScalar(0.5).toArray()); h.quaternion.setFromUnitVectors(new T.Vector3(0, 1, 0), p.clone().sub(q).normalize()); } put(lg, new T.SphereGeometry(7, 24, 16), 'black', sx * (A + 5), -LEG + 7, sz * (A + 5));
  }
  for (const [x, z, w, d] of [[0, A, 34, 9], [0, -A, 34, 9], [A, 0, 9, 34], [-A, 0, 9, 34]]) put('guard', box(w, 15, d), 'tpu', x, 37, z);
  const top = new T.Shape(); [[-17, -98], [17, -98], [22, -60], [40, -44], [40, 44], [22, 60], [20, 104], [-20, 104], [-22, 60], [-40, 44], [-40, -44], [-22, -60]].forEach(([x, z], i) => (i ? top.lineTo(x, z) : top.moveTo(x, z))); top.closePath(); hole(top, 0, 80, 9); hole(top, 0, -60, 7); hole(top, 0, 0, 12);
  put('frame', slab(top, 2.4), 'carbon', 0, 5, 0);
  const low = rr(88, 124, 12); hole(low, 28, -44, 9); hole(low, -28, -44, 9); hole(low, 30, 46, 8); hole(low, -30, 46, 8); put('lower', slab(low, 2.4), 'carbon', 0, -37, 0);
  for (const [sx, sz] of corners) { put('lower', cyl(3, 34.6, 3, 6), 'tpu', sx * 38, -17.3, sz * 55); put('deck', cyl(2.6, 19, 2.6, 6), 'alu', sx * 28, 17, sz * 27); }

  // --- electronics: 4-in-1 ESC, Lucid H7, laser deck
  put('esc', slab(rr(42, 46, 3), 2), 'green', 0, 10, 0); for (let k = 0; k < 8; k++) put('esc', box(6, 2, 7), 'chip', -13.5 + (k % 4) * 9, 13, k < 4 ? -12 : 12); put('esc', box(12, 1.6, 12), 'pcb', 0, 12.8, 0);
  put('fc', slab(rr(37, 37, 3), 1.8), 'pcb', 0, 18.5, 0); put('fc', box(11, 1.6, 11), 'chip', 0, 21, -3, 0, Math.PI / 4); put('fc', box(9, 3, 6.5), 'port', 14.5, 21.6, 0, 0, Math.PI / 2); for (const x of [-11, 0, 11]) put('fc', box(8, 3, 4), 'label', x, 21.6, 15); put('fc', box(8, 3, 4), 'label', -8, 21.6, -15.5); put('fc', cyl(1.4, 1.5), 'tpu', -14, 21, 4);
  for (const [sx, sz] of corners) for (const g of ['esc', 'fc']) put(g, cyl(2.4, 6.5), g === 'fc' ? 'tpu' : 'alu', sx * 15.25, g === 'fc' ? 15.3 : 8.4, sz * 15.25);
  put('deck', slab(rr(66, 64, 8), 2), 'carbon', 0, 26.4, 0);

  // --- RPLIDAR A1: base with its motor behind, turning head, laser plane 70 mm above the centre
  const base = new T.Shape(); base.absarc(0, 0, 35, -0.35, Math.PI + 0.35, false); base.lineTo(-15, -56); base.absarc(0, -52, 15, Math.PI * 1.08, Math.PI * 1.92, false); base.closePath();
  put('lidar', slab(base, 17), 'black', 0, 29, 0); put('lidar', cyl(12, 5), 'steel', 0, 48, -50); put('lidar', cyl(8, 3), 'black', 0, 52, -50); put('lidar', cyl(33, 4), 'chip', 0, 48, 0);
  put('lidar', cyl(35, 27), 'black', 0, 64, 0); put('lidar', cyl(35.2, 9, 35.2, 64), 'glass', 0, 70, 0); put('lidar', cyl(35, 2.5, 31), 'black', 0, 78.7, 0); put('lidar', cyl(19, 0.6), 'label', 0, 80.2, 0);
  for (const s of [-1, 1]) { const w = put('lidar', cyl(6.5, 2.2), 'red', s * 11, 70, 34.2, Math.PI / 2); w.material = M.glass; put('lidar', new T.TorusGeometry(6.8, 1, 10, 32), 'port', s * 11, 70, 35.1); }

  // --- Jetson Orin Nano, between the plates
  put('jetson', box(79, 1.8, 100), 'green', 0, -31, 0); put('jetson', box(66, 3, 45), 'pcb', 0, -28, -6); put('jetson', box(62, 4, 58), 'fin', 0, -24.5, -4); for (let k = 0; k < 13; k++) put('jetson', box(1.6, 12, 58), 'fin', -30 + k * 5, -17, -4); put('jetson', cyl(20, 5), 'black', 0, -9.5, -4); put('jetson', cyl(8, 5.6), 'chip', 0, -9.3, -4);
  for (let k = 0; k < 7; k++) { const h = put('jetson', box(3, 1.2, 12), 'fin', 0, -6.8, -4); const t = k * 2 * Math.PI / 7; h.position.x += Math.sin(t) * 13; h.position.z += Math.cos(t) * 13; h.rotation.y = t + 0.5; }
  for (const x of [-26, -8]) put('jetson', box(15, 15, 17), 'port', x, -22.5, 43); put('jetson', box(16, 13, 17), 'port', 12, -23.5, 43); put('jetson', box(10, 5, 9), 'port', 29, -27.5, 46); put('jetson', box(5, 8, 50), 'pcb', 36, -26, -10);

  // --- battery across the drone, held by two straps
  put('battery', slab(rr(150, 47, 5), 44, 2), 'batt', 0, -82, 8); for (const s of [-1, 1]) put('battery', box(12, 47, 49.5), 'tpu', s * 33, -60, 8); put('battery', box(42, 24, 0.8), 'label', 0, -60, 31.8); put('battery', box(9, 16, 18), 'yellow', 79, -58, -2);
  // --- MTF-01 optical flow and height sensor, looking down
  put('flow', box(4, 9, 14), 'tpu', -9, -41, -50); put('flow', box(4, 9, 14), 'tpu', 9, -41, -50); put('flow', box(27, 5, 19), 'pcb', 0, -46.5, -50); put('flow', cyl(4.6, 5), 'black', -6, -50.5, -50); put('flow', cyl(3.4, 0.6), 'glass', -6, -53.2, -50); put('flow', box(10, 3.5, 6), 'glass', 6.5, -50.2, -50);

  // --- RealSense D455, tilted down
  const cam = grp('camera'), H = new T.Group(), a = SIZE.camTilt * Math.PI / 180; cam.add(H); H.position.set(0, 0, SIZE.camForward); H.rotation.x = a;
  const c = (g, m, x, y, z, rx = 0, rz = 0) => { const h = new T.Mesh(g, M[m]); h.position.set(x, y, z); h.rotation.set(rx, 0, rz); h.castShadow = h.receiveShadow = true; H.add(h); };
  const bar = new T.ExtrudeGeometry(rr(122, 27, 13), { depth: 22, bevelEnabled: true, bevelSize: 1, bevelThickness: 1, bevelSegments: 3, curveSegments: 24 }); bar.translate(0, 0, -22); c(bar, 'alu', 0, 0, 0); const face = new T.ExtrudeGeometry(rr(116, 21, 10), { depth: 1, bevelEnabled: false, curveSegments: 24 }); c(face, 'glass', 0, 0, 1);
  for (const [x, r] of [[-47.5, 5], [47.5, 5], [-12, 4], [11, 5]]) { c(cyl(r, 1), 'chip', x, 0, 2.2, Math.PI / 2); c(cyl(r * 0.55, 1.2), 'glass', x, 0, 2.6, Math.PI / 2); c(new T.TorusGeometry(r, 0.5, 8, 32), 'port', x, 0, 2.6); }
  for (const s of [-1, 1]) put('camera', box(4, 13, 28), 'tpu', s * 14, 1, 95);
  // --- receiver and Jetson regulator at the back
  put('radio', box(14, 6, 20), 'pcb', 0, 11, -86); for (const s of [-1, 1]) tube('radio', [[s * 4, 12, -94], [s * 9, 15, -101], [s * 20, 17, -106], [s * 36, 17, -108]], 1.1, 'black');
  put('regulator', box(30, 11, 22), 'black', 0, -5.5, -70); put('regulator', box(24, 1, 16), 'label', 0, -11.4, -70);
  // --- cables
  tube('cables', [[-26, -22, 52], [-28, -20, 66], [-24, -8, 84], [-10, -3, 97]], 2, 'black'); tube('cables', [[-8, -22, 52], [-10, -16, 64], [-31, 4, 58], [-37, 24, 46], [-24, 36, 26]], 2, 'black'); tube('cables', [[79, -52, -11], [74, -36, -34], [52, -14, -46], [30, 6, -36], [18, 11, -18]], 2.6, 'red'); tube('cables', [[79, -56, -11], [77, -40, -38], [54, -18, -50], [31, 3, -40], [14, 11, -20]], 2.6, 'black'); tube('cables', [[0, -45, -60], [16, -34, -68], [27, -8, -56], [20, 16, -30], [8, 21, -18]], 1.4, 'label');
  return { root: D, parts: G };
}

function blade(dir) {
  const N = 26, prof = [[-0.5, 0], [-0.32, 0.055], [0, 0.07], [0.3, 0.04], [0.5, 0], [0.3, -0.012], [0, -0.012], [-0.32, -0.015]], K = prof.length, p = [], ix = [];
  for (let i = 0; i <= N; i++) {
    const t = i / N, r = 6 + t * (PR - 6), chord = (9 + 13 * Math.sin(Math.PI * Math.min(1, t * 0.8 + 0.18))) * (t > 0.93 ? Math.sqrt(Math.max(0.05, 1 - ((t - 0.93) / 0.07) ** 2)) : 1), pitch = (38 - 25 * t) * Math.PI / 180, sweep = 5 * t * t;
    for (const [u, v] of prof) { const x = u * chord, y = v * chord * 1.4; p.push(dir * (x * Math.cos(pitch) - y * Math.sin(pitch) + sweep), x * Math.sin(pitch) + y * Math.cos(pitch), r); }
  }
  for (let i = 0; i < N; i++) for (let j = 0; j < K; j++) { const a = i * K + j, b = i * K + (j + 1) % K, c = a + K, d = b + K; if (dir > 0) ix.push(a, c, b, b, c, d); else ix.push(a, b, c, b, d, c); }
  for (const [o, s] of [[0, 1], [N * K, -1]]) for (let j = 1; j < K - 1; j++) (s * dir > 0) ? ix.push(o, o + j, o + j + 1) : ix.push(o, o + j + 1, o + j);
  const g = new T.BufferGeometry(); g.setAttribute('position', new T.Float32BufferAttribute(p, 3)); g.setIndex(ix); g.computeVertexNormals(); return g;
}

// How far each part moves (mm, right / up / forward) in the taken-apart view.
export const APART = { lidar: [0, 255, 0], deck: [0, 190, 0], fc: [0, 140, 0], esc: [0, 95, 0], frame: [0, 0, 0], guard: [0, 45, 0], camera: [0, 0, 110], jetson: [0, -75, 0], lower: [0, -120, 0], flow: [0, -165, -45], battery: [0, -195, 40], radio: [0, 40, -80], regulator: [0, -25, -90] };
export function pullApart(parts, q) {
  for (const [n, g] of Object.entries(parts)) {
    const k = n.slice(0, -1), i = +n.slice(-1), s = [[1, 1], [-1, 1], [1, -1], [-1, -1]][i];
    const v = APART[n] ?? { prop: [0, 150, 0], motor: [0, 12, 0], leg: s && [s[0] * 25, -75, s[1] * 25] }[k] ?? [0, 0, 0];
    g.position.set(v[0] * q, v[1] * q, v[2] * q);
  }
  if (parts.cables) parts.cables.visible = q < 0.02;
}

// Binary STL, millimetres, z up, x forward, standing on the floor.
export function toStl(root) {
  root.updateMatrixWorld(true); const tri = [], v = new T.Vector3();
  root.traverse((o) => { if (!o.isMesh) return; const p = o.geometry.attributes.position, ix = o.geometry.index, n = ix ? ix.count : p.count; for (let i = 0; i < n; i++) { v.fromBufferAttribute(p, ix ? ix.getX(i) : i).applyMatrix4(o.matrixWorld); tri.push(v.z, v.x, v.y + LEG); } });
  const n = tri.length / 9, b = new DataView(new ArrayBuffer(84 + 50 * n)); 'AirMouse drone layout model, mm'.split('').forEach((c, i) => b.setUint8(i, c.charCodeAt(0))); b.setUint32(80, n, true);
  for (let i = 0; i < n; i++) { const q = tri.slice(i * 9, i * 9 + 9), e = [q[3] - q[0], q[4] - q[1], q[5] - q[2]], f = [q[6] - q[0], q[7] - q[1], q[8] - q[2]], m = [e[1] * f[2] - e[2] * f[1], e[2] * f[0] - e[0] * f[2], e[0] * f[1] - e[1] * f[0]], L = Math.hypot(...m) || 1; [...m.map((x) => x / L), ...q].forEach((x, j) => b.setFloat32(84 + i * 50 + j * 4, x, true)); }
  return new Uint8Array(b.buffer);
}

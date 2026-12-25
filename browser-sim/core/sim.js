// Ties the true world, simulated sensors and the onboard software together. Fixed 400 Hz physics.
import { HW } from './hardware.js';
import { Rng, qmat, qmul, qnorm, qexp, mv, clamp, wrap } from './math.js';
import { OX, OY } from './arena.js';
import { Vehicle, FlightController } from './vehicle.js';
import { Ekf } from './ekf.js';
import { Slam } from './slam.js';
import { Brain, ALT } from './brain.js';
const D = Math.PI / 180, DT = 1 / 400;
export class Sim {
  constructor(world, seed, opt = {}) {
    this.world = world; this.opt = { lidar: true, camera: true, grid: true, ...opt }; const r = (this.rng = new Rng(seed * 31337 + 7)); this.t = 0; this.k = 0;
    // the team puts the drone down by hand: up to a few cm and degrees off
    const yaw = Math.PI / 2 + r.gauss() * 1.2 * D, s = world.start; this.veh = new Vehicle([s[0] + r.gauss() * 0.015, s[1] + r.gauss() * 0.015, s[2]], yaw, new Rng(seed * 77 + 1));
    this.bg = [0, 1, 2].map(() => r.gauss() * HW.imu.gyroBias); this.ba = [0, 1, 2].map(() => r.gauss() * HW.imu.accBias);
    this.ekf = new Ekf(s, Math.PI / 2); this.slam = new Slam([s[0] - OX, s[1] - OY], s); this.brain = new Brain(this.ekf, this.slam, Math.PI / 2); this.fc = new FlightController(); if (this.opt.freeze) this.slam.freeze = this.opt.freeze;
    this.cal = { n: 0, g: [0, 0, 0] }; this.lm = new Map(); this.rays = []; this.ang = 0; this.acc = 0; this.scan = []; this.err = 0; this.dist = 0; this.crashed = false; this.ins = null; this.errs = [];
    this.baroBias = 0; this.next = { vio: 0, depth: 0, think: 0 }; this.boxes = []; const d = HW.depth; this.depthImg = new Float32Array(d.w * d.h);
    this.cam = { f: [Math.cos(d.pitch * D), 0, -Math.sin(d.pitch * D)], l: [0, 1, 0], u: [Math.sin(d.pitch * D), 0, Math.cos(d.pitch * D)], tu: Math.tan(d.hfov / 2 * D), tv: Math.tan(d.vfov / 2 * D) }; this.stats = { match: 0, fail: 0, tracked: 0 };
  }
  get over() { return this.brain.state === 'DONE' || this.crashed || this.brain.flightTime(this.t) > 1800; }
  step() { // 5 ms: two physics steps, one IMU/control step
    for (let i = 0; i < 2; i++) this.veh.step(DT, this.world);
    this.t += 2 * DT; this.k++; const dt = 2 * DT, { veh, ekf, brain, rng } = this, I = HW.imu;
    const flying = this.brain.motors, vib = flying ? I.vib : 1, sg = I.gyroND * Math.sqrt(I.hz) * vib, sa = I.accND * Math.sqrt(I.hz) * vib;
    for (let k = 0; k < 3; k++) { this.bg[k] += rng.gauss() * I.gyroWalk * Math.sqrt(dt); this.ba[k] += rng.gauss() * I.accWalk * Math.sqrt(dt); }
    const f = veh.specificForce(), gyro = veh.w.map((w, k) => w + this.bg[k] + rng.gauss() * sg), acc = f.map((a, k) => a + this.ba[k] + rng.gauss() * sa);
    if (brain.state === 'CALIBRATE') {
      for (let k = 0; k < 3; k++) this.cal.g[k] += gyro[k]; this.cal.n++;
      this.lidar(dt); if (this.t > 2.5) { ekf.bg = this.cal.g.map((x) => x / this.cal.n); brain.motors = true; this.fc.on = true; brain.state = 'TAKEOFF'; brain.t0 = this.t; brain.say(this.t, 'Take-off'); this.ins = { p: [...ekf.p], v: [0, 0, 0], q: [...ekf.q], bg: [...ekf.bg] }; }
      return;
    }
    if (brain.state === 'DONE') { veh.cmd = [0, 0, 0, 0]; return; }
    ekf.predict(gyro, acc, dt, I.gyroND * I.vib * 1.5, I.accND * I.vib * 3);
    this.dead(gyro, acc, dt);
    if (this.k % 20 === 0) { this.baroBias += -this.baroBias * 0.1 / 60 + 0.15 * Math.sqrt(0.2 / 60) * rng.gauss(); ekf.scalar([2], [1], veh.p[2] + this.baroBias + rng.gauss() * 0.08 - ekf.p[2], 0.35 ** 2, 0); } // DPS310 barometer: weak, drifts indoors
    if (this.opt.lidar) this.lidar(dt);
    if (this.opt.camera && this.t >= this.next.vio) { this.next.vio = this.t + 1 / HW.vio.hz; this.vio(); }
    if (this.t >= this.next.depth) { this.next.depth = this.t + 1 / HW.depth.hz; this.depth(); }
    if (this.t >= this.next.think) { this.next.think = this.t + 0.05; brain.battery = 1 - veh.usedWh / HW.battWh; brain.think(this.t); }
    brain.track(this.t, dt); this.fc.on = brain.motors; veh.cmd = this.fc.update(ekf, brain.state === 'LAND' ? brain.ref : { ...brain.ref, p: [brain.ref.p[0] + brain.push[0], brain.ref.p[1] + brain.push[1], brain.ref.p[2]] }, gyro.map((g, k) => g - ekf.bg[k]), dt);
    this.dist += Math.hypot(...veh.v) * dt;
    if (this.k % 2 === 0) { const e = Math.hypot(ekf.p[0] - veh.p[0], ekf.p[1] - veh.p[1], ekf.p[2] - veh.p[2]); const A = this.slam.toArena(ekf.p[0], ekf.p[1]); this.err = Math.hypot(A[0] + OX - veh.p[0], A[1] + OY - veh.p[1], ekf.p[2] - veh.p[2]); if (this.k % 20 === 0) this.errs.push(this.err); // error on the arena grid, which is what the map and tags use
      if (e > 3) { this.crashed = true; brain.say(this.t, 'Lost position'); }
      if (veh.p[2] > 0.15) { this.clear = veh.touch(this.world); if (veh.maxImpact > 0.8 || qmat(veh.q)[8] < 0.4 || veh.contacts > 25) { this.crashed = true; brain.say(this.t, 'Crash'); } } }
  }
  dead(gyro, acc, dt) { // the same IMU integrated on its own, for comparison only: shows why camera and lidar are needed
    const s = this.ins, a = mv(qmat(s.q), acc); a[2] -= 9.81; s.q = qnorm(qmul(s.q, qexp((gyro[0] - s.bg[0]) * dt, (gyro[1] - s.bg[1]) * dt, (gyro[2] - s.bg[2]) * dt)));
    for (let k = 0; k < 3; k++) { s.v[k] += a[k] * dt; s.p[k] += s.v[k] * dt; } this.insErr = Math.hypot(s.p[0] - this.veh.p[0], s.p[1] - this.veh.p[1], s.p[2] - this.veh.p[2]);
  }
  lidar(dt) {
    const L = HW.lidar, { veh, ekf, rng } = this; this.acc += L.rays * L.hz * dt; if (this.acc < 1) return;
    const R = qmat(veh.q), E = qmat(ekf.q), o = mv(R, L.off).map((x, k) => x + veh.p[k]), eo = mv(E, L.off).map((x, k) => x + ekf.p[k]);
    while (this.acc >= 1) {
      this.acc--; this.ang += 2 * Math.PI / L.rays; const b = [Math.cos(this.ang), Math.sin(this.ang), 0];
      if (rng.next() > L.drop) { const d = mv(R, b), t = this.world.ray(o[0], o[1], o[2], d[0], d[1], d[2], L.max); if (t > L.min && t < L.max) { const m = t + rng.gauss() * (L.s0 + L.s1 * t), w = mv(E, b); const z = eo[2] + w[2] * m; if (z > 0.35 || ekf.p[2] < 0.5 && z > 0.05) this.scan.push([eo[0], eo[1], eo[0] + w[0] * m, eo[1] + w[1] * m, 1]); } }
      if (this.ang >= 2 * Math.PI) { this.ang -= 2 * Math.PI; this.finishScan(); }
    }
  }
  finishScan() {
    const S = this.scan, e = this.ekf; this.scan = []; if (S.length < 60) return; const px = e.p[0], py = e.p[1], y0 = e.yaw();
    if (this.slam.sn > 0) {
      const P = S.map((q) => [q[2], q[3], q[2] - q[0], q[3] - q[1]]), m = this.slam.match(P, px, py) || (this.miss > 3 ? this.slam.match(P, px, py, 0.1, 0.03, 0.3) : null); this.miss = m ? 0 : (this.miss || 0) + 1; if (!m) { this.stats.fail++; (this.whys ||= []).push(this.t.toFixed(1) + ' ' + this.slam.why); if (this.slam.sn > 8) return; }
      else { this.stats.match++; if (this.brain.motors) e.planar(m.g, m.H, 0.06 ** 2); const dx = e.p[0] - px, dy = e.p[1] - py, dt = this.brain.motors ? wrap(e.yaw() - y0) : m.d[2], c = Math.cos(dt), s = Math.sin(dt); for (const q of S) for (const k of [0, 2]) { const a = q[k] - px, b = q[k + 1] - py; q[k] = px + dx + c * a - s * b; q[k + 1] = py + dy + s * a + c * b; } }
    }
    if (this.brain.motors && this.opt.grid) { const g = this.slam.lattice(S.map((q) => [q[2], q[3]]), e.p[0], e.p[1]); if (g) e.planar(g.g, g.H, 0.25 ** 2); }
    this.slam.insert(S); this.last = S; this.brain.avoid(S);
  }
  camPose(q, p) { const R = qmat(q); return { R, o: mv(R, HW.depth.off).map((x, k) => x + p[k]), f: mv(R, this.cam.f), l: mv(R, this.cam.l), u: mv(R, this.cam.u) }; }
  vio() {
    const V = HW.vio, H = HW.depth, w = this.world, { rng, ekf } = this, c = this.camPose(this.veh.q, this.veh.p), C = this.cam, off = H.off; const see = (id) => {
      const P = w.features[id], d = [P[0] - c.o[0], P[1] - c.o[1], P[2] - c.o[2]], x = d[0] * c.f[0] + d[1] * c.f[1] + d[2] * c.f[2]; if (x < 0.5 || x > V.range) return null;
      const u = (d[0] * c.l[0] + d[1] * c.l[1] + d[2] * c.l[2]) / x, v = (d[0] * c.u[0] + d[1] * c.u[1] + d[2] * c.u[2]) / x; if (Math.abs(u) > C.tu || Math.abs(v) > C.tv) return null;
      const L = Math.hypot(...d); if (w.ray(c.o[0], c.o[1], c.o[2], d[0] / L, d[1] / L, d[2] / L, L) < L - 0.02) return null; const sd = x * x * H.disp / (H.fpx * H.baseline), sp = V.px / H.fpx;
      const bad = rng.next() < V.outlier ? 0.15 : 0, xm = x + rng.gauss() * sd, um = u + rng.gauss() * sp + rng.gauss() * bad, vm = v + rng.gauss() * sp + rng.gauss() * bad;
      const z = [0, 1, 2].map((k) => off[k] + xm * (C.f[k] + um * C.l[k] + vm * C.u[k])), r = [0, 1, 2].map((k) => C.f[k] + um * C.l[k] + vm * C.u[k]), n = Math.hypot(...r), a = r.map((q) => q / n); let b = [-a[1], a[0], 0]; const nb = Math.hypot(...b); b = b.map((q) => q / nb); const g = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
      return { z, ax: [a, b, g], sig: [Math.max(0.004, sd * n), Math.max(0.003, sp * x), Math.max(0.003, sp * x)] };
    };
    const seen = []; for (const [id, m] of this.lm) { const o = see(id); if (o) { m.t = this.t; seen.push([m, o]); } else if (this.t - m.t > 1.5) this.lm.delete(id); }
    for (const [m, o] of seen) { const s = 0.02 + Math.sqrt(m.var / (m.n + 1)); if (!ekf.landmark(m.L, o.z, o.ax, o.sig.map((q) => Math.hypot(q, s)))) m.bad = (m.bad || 0) + 1; }
    const R = qmat(ekf.q); for (const [m, o] of seen) { const W = mv(R, o.z).map((x, k) => x + ekf.p[k]), k = m.n < 8 ? 1 / (m.n + 2) : 0; // average the first sightings, then freeze: a landmark must not follow the drone's own error
      if (Math.hypot(W[0] - m.L[0], W[1] - m.L[1], W[2] - m.L[2]) < 0.3) { for (let i = 0; i < 3; i++) m.L[i] += k * (W[i] - m.L[i]); m.n++; } if (m.bad > 6) m.t = -9; }
    this.stats.tracked = seen.length;
    if (this.lm.size < V.max) { const yw = ekf.yaw(); for (let i = 0; i < 90 && this.lm.size < V.max; i++) { const g = yw + rng.range(-0.75, 0.75), h = rng.range(0.8, 5), a = Math.floor(ekf.p[0] + h * Math.cos(g)) + 1, b = Math.floor(ekf.p[1] + h * Math.sin(g)) + 1; if (a < 0 || b < 0 || a >= w.gx || b >= w.gy) continue; const l = w.fcells[b * w.gx + a]; if (!l.length) continue; const id = rng.pick(l); if (this.lm.has(id)) continue; const o = see(id); if (!o) continue; this.lm.set(id, { L: mv(R, o.z).map((x, k) => x + ekf.p[k]), var: o.sig[0] ** 2, n: 0, t: this.t }); } }
  }
  depth() {
    const H = HW.depth, C = this.cam, { rng, world: w, brain } = this, c = this.camPose(this.veh.q, this.veh.p), e = this.camPose(this.ekf.q, this.ekf.p), zs = [], prev = [], P = new Map(), K = new Map(); this.boxes = [];
    for (let j = 0; j < H.h; j++) for (let i = 0; i < H.w; i++) {
      const u = (1 - 2 * (i + 0.5) / H.w) * C.tu, v = (1 - 2 * (j + 0.5) / H.h) * C.tv, n = Math.hypot(1, u, v), t = w.ray(c.o[0], c.o[1], c.o[2], (c.f[0] + u * c.l[0] + v * c.u[0]) / n, (c.f[1] + u * c.l[1] + v * c.u[1]) / n, (c.f[2] + u * c.l[2] + v * c.u[2]) / n, 6.5), x = t / n; let m = 0;
      if (x >= H.min && x < H.max) { m = x + rng.gauss() * x * x * H.disp / (H.fpx * H.baseline); const q = [e.o[0] + m * (e.f[0] + u * e.l[0] + v * e.u[0]), e.o[1] + m * (e.f[1] + u * e.l[1] + v * e.u[1]), e.o[2] + m * (e.f[2] + u * e.l[2] + v * e.u[2])]; if (m < 3.6 && q[2] < 1 && this.opt.camera) { brain.sawPoint(q[0], q[1]); const r = prev[i]; if (r && m < 3 && Math.abs(q[2]) < 0.98) { const dz = Math.abs(q[2] - r[2]), dh = Math.hypot(q[0] - r[0], q[1] - r[1]); if (dz < 0.05 && dh > 0.05 && dh > 1.5 * dz) zs.push(q[2]); } } // flat patches only, never walls
        prev[i] = q;
        const s = w.shapes[w.hit], M = s.person ? P : s.clutter ? K : null; if (M && this.opt.camera) { const id = s.person || w.hit; let o = M.get(id); if (!o) M.set(id, (o = { n: 0, tn: 0, x: 0, y: 0, tx: 0, ty: 0, i0: 99, i1: 0, j0: 99, j1: 0 })); o.n++; o.x += q[0]; o.y += q[1]; if (s.part) { o.tn++; o.tx += q[0]; o.ty += q[1]; } o.i0 = Math.min(o.i0, i); o.i1 = Math.max(o.i1, i); o.j0 = Math.min(o.j0, j); o.j1 = Math.max(o.j1, j); } }
      if (!m) prev[i] = null; this.depthImg[j * H.w + i] = m;
    }
    if (zs.length > 40) { // the floor is the lowest well-populated height band, even when the height estimate has drifted
      const h = new Uint16Array(41); for (const z of zs) h[Math.floor((z + 1) / 0.05)]++; let k = 0; while (k < 40 && h[k] + h[k + 1] < 0.18 * zs.length) k++;
      if (k < 40) { const lo = -1 + k * 0.05, b = zs.filter((z) => z >= lo - 0.05 && z < lo + 0.12).sort((a, b) => a - b); this.ekf.scalar([2], [1], -b[b.length >> 1], 0.025 ** 2, 0); } }
    if (brain.state !== 'EXPLORE' && brain.state !== 'RETURN') return;
    const N = HW.detector, dets = [], add = (o, p) => { if (o.n < N.minPx || rng.next() > p) return; const tor = o.tn >= 5, x = tor ? o.tx / o.tn : o.x / o.n, y = tor ? o.ty / o.tn : o.y / o.n, a = Math.atan2(y - e.o[1], x - e.o[0]), g = tor ? 0.1 : 0; dets.push({ x: x + Math.cos(a) * g, y: y + Math.sin(a) * g, w: tor ? 1 : 0.2 }); this.boxes.push([o.i0 / H.w, o.j0 / H.h, (o.i1 + 1) / H.w, (o.j1 + 1) / H.h]); };
    for (const o of P.values()) add(o, N.hit * clamp(o.n / N.full, 0, 1)); for (const o of K.values()) add(o, N.clutterFalse);
    brain.detections(this.t, dets, (x, y) => { const dx = x - e.o[0], dy = y - e.o[1], L = Math.hypot(dx, dy); if (L < 1.2 || L > 3) return false; const f = dx * e.f[0] + dy * e.f[1], l = dx * e.l[0] + dy * e.l[1]; return f > 0 && Math.abs(l / f) < C.tu * 0.7 && brain.pl.los(e.o[0], e.o[1], x, y); });
  }
}
export { ALT };

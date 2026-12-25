// Mission logic: decide where to look next, confirm survivors, come home. Works only on estimates.
import { N } from './arena.js';
import { clamp, wrap } from './math.js';
import { Planner } from './planner.js';
export const ALT = 1.15;
const SUB = 10; // floor-seen mask: 10 x 10 per cell
export class Brain {
  constructor(ekf, slam, startYaw) {
    this.ekf = ekf; this.slam = slam; this.pl = new Planner(slam); this.state = 'CALIBRATE'; this.log = []; this.home = [ekf.p[0], ekf.p[1]];
    this.ref = { p: [...ekf.p], v: [0, 0, 0], a: [0, 0, 0], yaw: startYaw, yawRate: 0 }; this.motors = false; this.path = null; this.goal = null; this.gaveUp = new Set(); this.tried = new Map();
    this.mask = new Uint8Array(N * N * SUB * SUB); this.grid = slam.gridMap(); this.done = Array.from({ length: N }, () => Array(N).fill(false)); this.tracks = []; this.tNext = 0; this.tGrid = 0; this.dwell = 0; this.t0 = null; this.tEnd = null; this.seenFrac = 0; this.brake = false; this.plans = 0; this.aborted = false; this.battery = 1; this.count = 0; this.floorSeen = []; this.idle = 0; this.scouted = new Set(); this.push = [0, 0];
  }
  say(t, msg) { this.log.push({ t: this.t0 === null ? 0 : t - this.t0, msg }); }
  flightTime(t) { return this.t0 === null ? 0 : (this.tEnd ?? t) - this.t0; }
  // ---- perception inputs ----
  sawPoint(x, y) { const [X, Y] = this.slam.toArena(x, y), i = Math.floor(X * SUB), j = Math.floor(Y * SUB); for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) { const u = i + a, v = j + b; if (u >= 0 && v >= 0 && u < N * SUB && v < N * SUB) this.mask[v * N * SUB + u] = 1; } }
  detections(t, list, visible) {
    for (const d of list) {
      let tr = null, best = 1.3; for (const k of this.tracks) { const r = Math.hypot(k.x - d.x, k.y - d.y); if (r < (d.w >= 1 && k.fx.some((f) => f[2] >= 1) ? 0.9 : 1.3) && r < best && this.pl.los(k.x, k.y, d.x, d.y)) { best = r; tr = k; } }
      if (!tr) { tr = { id: this.tracks.length + 1, fx: [], hits: 0, miss: 0, ok: false, x: d.x, y: d.y }; this.tracks.push(tr); }
      tr.hits++; tr.seen = t; tr.fx.push([d.x, d.y, d.w]); if (tr.fx.length > 80) tr.fx.shift();
      const F = tr.fx.filter((f) => f[2] >= 1).length > 2 ? tr.fx.filter((f) => f[2] >= 1) : tr.fx, med = (k) => F.map((f) => f[k]).sort((a, b) => a - b)[F.length >> 1]; tr.x = med(0); tr.y = med(1);
    }
    for (let i = 0; i < this.tracks.length; i++) for (let j = this.tracks.length - 1; j > i; j--) { // one person must not become two tags
      const a = this.tracks[i], b = this.tracks[j]; if (Math.hypot(a.x - b.x, a.y - b.y) > 0.7 || !this.pl.los(a.x, a.y, b.x, b.y)) continue;
      const [k, d] = b.ok && !a.ok ? [b, a] : [a, b]; k.hits += d.hits; k.fx = d.fx.concat(k.fx).slice(-80); k.seen = Math.max(k.seen, d.seen); this.tracks.splice(this.tracks.indexOf(d), 1); if (k === b) break;
    }
    for (const k of this.tracks) if (k.seen !== t && visible(k.x, k.y)) k.miss++;
    for (const k of this.tracks) if (!k.ok && k.hits >= 8 && k.fx.filter((f) => f[2] >= 1).length >= 4 && // body seen, not just legs
       k.hits > 0.4 * (k.hits + k.miss)) { k.ok = true; k.n = ++this.count; this.say(t, `Survivor ${k.n} confirmed in ${this.name(this.cellOf(k))}`); }
  }
  cellOf(k) { const [X, Y] = this.slam.toArena(k.x, k.y); return [clamp(Math.floor(X), 0, N - 1), clamp(Math.floor(Y), 0, N - 1)]; }
  name(c) { return String.fromCharCode(65 + c[0]) + (c[1] + 1); }
  tags() { return this.tracks.filter((k) => k.ok).map((k) => ({ n: k.n, x: k.x, y: k.y, cell: this.cellOf(k) })); }
  // ---- decisions ----
  refresh() {
    this.slam.register(); const g = (this.grid = this.slam.gridMap()), W = (a, b, d, e) => this.pl.panels.push([...this.slam.toWorld(a, b), ...this.slam.toWorld(d, e)]); let c = 0; this.pl.panels = [];
    for (let r = 0; r <= N; r++) for (let k = 0; k < N; k++) { if (g.h[r][k] === 1) W(k, r, k + 1, r); if (g.v[k][r] === 1) W(r, k, r, k + 1); }
    for (let r = 0; r < N; r++) for (let k = 0; k < N; k++) {
      let s = 0; for (let a = 1; a < SUB - 1; a++) for (let b = 1; b < SUB - 1; b++) s += this.mask[(r * SUB + a) * N * SUB + k * SUB + b];
      const seen = s >= 42, edges = g.h[r][k] >= 0 && g.h[r + 1][k] >= 0 && g.v[r][k] >= 0 && g.v[r][k + 1] >= 0;
      this.done[r][k] = (seen && edges) || this.gaveUp.has(r * N + k); this.floorSeen[r * N + k] = seen;
    }
    for (const k of this.tracks) if (!k.ok && k.hits >= 2 && k.hits + k.miss < 16) { const [a, b] = this.cellOf(k), i = b * N + a; if (!this.gaveUp.has(i)) { this.done[b][a] = false; this.floorSeen[i] = false; } } // possible person: look again
    for (const q of this.done) for (const z of q) if (z) c++;
    this.seenFrac = c / (N * N);
  }
  choose() {
    const { ekf, pl, slam } = this, yaw = ekf.yaw(), V = []; pl.flood(this.ref.p[0], this.ref.p[1]);
    for (let r = 0; r < N; r++) for (let c = 0; c < N; c++) { const w = slam.toWorld(c + 0.5, r + 0.5), q = pl.near(...w); if (q) V.push({ r, c, x: q[0], y: q[1], d: q[2] }); }
    let best = null, bc = Infinity;
    for (let r = 0; r < N; r++) for (let c = 0; c < N; c++) {
      if (this.done[r][c]) continue; const T = slam.toWorld(c + 0.5, r + 0.5), key = r * N + c, tried = this.tried.get(key) || [], looked = this.floorSeen[key];
      for (const v of V) {
        const L = Math.hypot(v.x - T[0], v.y - T[1]), self = v.r === r && v.c === c; if (looked ? !(self || L < 1.6) : L < 0.9 || L > 2.9) continue;
        if (tried.includes(v.r * N + v.c) || v.d > bc) continue;
        const yw = self ? yaw : Math.atan2(T[1] - v.y, T[0] - v.x), head = v.d > 0.4 ? Math.atan2(v.y - this.ref.p[1], v.x - this.ref.p[0]) : yaw;
        const cost = v.d + 0.55 * Math.abs(wrap(yw - (v.d > 0.4 ? head : yaw))) + 0.25 * Math.abs(wrap(head - yaw)) + (looked ? 0.6 : 0); if (cost >= bc) continue;
        if (!pl.los(v.x, v.y, ...T)) continue; bc = cost; best = { x: v.x, y: v.y, yaw: yw, cell: [c, r], key, from: v.r * N + v.c, cost };
      }
    }
    if (best) return best;
    let sc = Infinity; for (const v of V) { // no direct view of an unchecked cell: scout the reachable square closest to one
      const id = v.r * N + v.c; if (this.scouted.has(id)) continue; let m = Infinity; for (let r = 0; r < N; r++) for (let c = 0; c < N; c++) if (!this.done[r][c]) m = Math.min(m, Math.hypot(r - v.r, c - v.c));
      if (m + 0.3 * v.d < sc) { sc = m + 0.3 * v.d; best = { x: v.x, y: v.y, yaw, cell: [v.c, v.r], key: id, from: id, cost: v.d, scout: true }; }
    }
    return best;
  }
  // Last line of defence, straight from the newest lidar scan and independent of the map: lean away from anything close.
  avoid(scan) {
    const e = this.ekf, S = new Float64Array(8).fill(9), U = []; for (const q of scan) { const x = e.p[0] - q[2], y = e.p[1] - q[3], d = Math.hypot(x, y), k = Math.floor((Math.atan2(y, x) + Math.PI) / (Math.PI / 4)) & 7; if (d < S[k]) { S[k] = d; U[k] = [x / d, y / d]; } }
    this.gap = Math.min(...S); let a = 0, b = 0; for (let k = 0; k < 8; k++) if (S[k] < 0.42) { a += U[k][0] * (0.42 - S[k]); b += U[k][1] * (0.42 - S[k]); } const n = Math.hypot(a, b), m = n > 0.2 ? 0.2 / n : 1; this.push = [a * m, b * m];
  }
  go(x, y, yaw) {
    const old = this.path, p = this.pl.path(this.ref.p[0], this.ref.p[1], x, y); if (!p) return false; this.plans++;
    if (old && old.v > 0) { const a = p.at(0.05).t, b = old.at(old.s).t; p.v = Math.max(0, a[0] * b[0] + a[1] * b[1]) * old.v; }
    p.yaw = yaw; this.path = p; this.dwell = 0; return true;
  }
  // new path would need a sharp change of direction while moving: slow down on the old one first
  sharp(x, y) { const o = this.path; if (!o || o.v < 0.2) return false; const p = this.pl.path(this.ref.p[0], this.ref.p[1], x, y); if (!p || p.L < 0.1) return true; const a = p.at(0.15).t, b = o.at(o.s).t; return a[0] * b[0] + a[1] * b[1] < 0.9; }
  recall(t) { if (this.state === 'EXPLORE') { this.say(t, 'Emergency recall: flying home'); this.state = 'RETURN'; this.goal = null; this.tNext = t; } }
  abort(t) { if (!['DONE', 'CALIBRATE'].includes(this.state)) { this.say(t, 'Mission abort: landing here'); this.aborted = true; this.state = 'LAND'; this.path = null; } }
  emergencyStop(t) { if (this.motors) { this.say(t, 'EMERGENCY STOP: motors off'); this.motors = false; this.aborted = true; this.state = 'DONE'; this.tEnd = t; } }
  link(t, up) { if (up === (this.linkLost == null)) return; this.linkLost = up ? null : t; this.say(t, up ? 'Radio link restored' : 'Radio link lost: carrying on alone'); }
  think(t) {
    if (this.state !== 'EXPLORE' && this.state !== 'RETURN') return;
    if (t >= this.tGrid) { this.tGrid = t + 0.6; this.refresh(); }
    if (this.state === 'EXPLORE' && (this.battery < 0.28 || this.flightTime(t) > 1500)) { this.say(t, this.battery < 0.28 ? 'Low battery: flying home' : 'Time limit near: flying home'); this.state = 'RETURN'; this.goal = null; }
    if (this.state === 'EXPLORE' && this.linkLost != null && t - this.linkLost > 15) { this.say(t, 'No radio link for 15 s: flying home'); this.state = 'RETURN'; this.goal = null; }
    const blocked = this.path && t >= this.tNext && this.path.blocked(this.pl);
    if (this.state === 'EXPLORE') {
      const g = this.goal, fin = g && !g.scout && this.done[g.cell[1]][g.cell[0]], arrived = this.path && this.path.s >= this.path.L - 0.02;
      if (g && arrived && !fin) { const looked = g.scout || this.floorSeen[g.key]; if (looked || Math.abs(wrap(this.ekf.yaw() - g.yaw)) < 0.12) this.dwell += 0.05; if (this.dwell > (looked ? 1.2 : 0.7)) { if (g.scout) this.scouted.add(g.key); const l = this.tried.get(g.key) || []; l.push(g.from); this.tried.set(g.key, l); this.goal = null; } }
      if (!this.goal || fin || blocked) {
        if (this.brake && this.path.v > 0.2 && !blocked) return;
        const b = this.choose();
        if (b) { this.idle = 0; if (!blocked && !this.brake && this.sharp(b.x, b.y)) { this.brake = true; return; } this.brake = false; this.goal = b; if (!this.go(b.x, b.y, b.yaw)) { this.gaveUp.add(b.key); this.goal = null; } }
        else if (this.idle < 60) { if (++this.idle === 20) this.tried.clear(); } // nothing reachable yet: hover, keep scanning, retry
        else {
          let left = 0; for (const q of this.done) for (const z of q) if (!z) left++;
          this.brake = false; this.state = 'RETURN'; this.goal = null; this.say(t, left ? `${left} cells could not be checked. Flying to the exit` : 'All cells checked. Flying to the exit');
        }
      }
      this.tNext = t + 0.25;
    }
    if (this.state === 'RETURN' && (!this.goal || blocked)) {
      if (this.path && this.path.v > 0.2 && !blocked) { this.brake = true; return; } this.brake = false; this.pl.flood(this.ref.p[0], this.ref.p[1]);
      const h = this.pl.near(...this.home, 0.1); if (h && this.go(h[0], h[1], Math.PI / 2)) this.goal = { x: h[0], y: h[1], cell: null }; this.tNext = t + 0.25;
    }
  }
  // ---- reference for the flight controller, 200 Hz ----
  track(t, dt) {
    const r = this.ref, e = this.ekf; r.a = [0, 0, 0]; let want = r.yaw;
    if (this.state === 'CALIBRATE') return;
    if (this.state === 'TAKEOFF') { r.v = [0, 0, 0.6]; r.p[2] += 0.6 * dt; if (r.p[2] >= ALT) { r.p[2] = ALT; r.v = [0, 0, 0]; if (e.p[2] > ALT - 0.08) { this.state = 'EXPLORE'; this.say(t, 'Entering the maze'); } } }
    else if (this.state === 'LAND') {
      if (this.path) { r.p[0] = this.path.P.at(-1)[0]; r.p[1] = this.path.P.at(-1)[1]; }
      const off = Math.hypot(e.p[0] - r.p[0], e.p[1] - r.p[1]), vz = off > 0.08 && e.p[2] > 0.4 ? 0 : -0.35; r.v = [0, 0, vz]; r.p[2] = Math.max(-0.4, r.p[2] + vz * dt);
      this.down = e.p[2] < 0.16 && Math.abs(e.v[2]) < 0.08 ? (this.down || 0) + dt : 0; if (this.down > 0.4) { this.motors = false; this.state = 'DONE'; this.tEnd = t; this.say(t, this.aborted ? 'Landed after abort' : 'Landed on the launch pad. Mission complete'); }
    } else if (this.path) {
      const p = this.path, a = p.at(p.s), look = p.at(p.s + 0.55), ex = e.p[0] - r.p[0], ey = e.p[1] - r.p[1], ahead = ex * a.t[0] + ey * a.t[1], lag = Math.hypot(ex * a.t[1] - ey * a.t[0], Math.min(0, ahead)); // being ahead is not lag: slowing the target then would make it worse
      const rem = p.L - p.s; if (rem > 0.35) want = Math.atan2(look.p[1] - a.p[1], look.p[0] - a.p[0]); else want = p.yaw ?? r.yaw;
      if (this.goal && this.state === 'EXPLORE' && rem < 0.05 && (this.goal.scout || this.floorSeen[this.goal.key])) want = r.yaw + 0.9;
      let cap = Math.abs(wrap(want - e.yaw())) > 0.9 ? 0.4 : 9; if (lag > 0.08) cap = Math.min(cap, Math.max(0.15, 1.3 - 12 * (lag - 0.08))); if (this.gap < 0.36) cap = Math.min(cap, 0.35); if (this.brake) cap = 0.1;
      const vt = Math.min(a.v, cap); p.v = clamp(vt, p.v - 1.6 * dt, p.v + 1.1 * dt); p.s = Math.min(p.L, p.s + p.v * dt); if (rem < 0.005) p.v = 0;
      const b = p.at(p.s); r.p[0] = b.p[0]; r.p[1] = b.p[1]; const q = Math.min(1, dt / 0.06); r.v[0] += (b.t[0] * p.v - r.v[0]) * q; r.v[1] += (b.t[1] * p.v - r.v[1]) * q; r.v[2] = 0; r.a = [ (b.t[0] * p.v - r.v[0]) / 0.06, (b.t[1] * p.v - r.v[1]) / 0.06, 0].map((x) => clamp(x, -2, 2)); // includes the sideways pull needed in turns
      if (this.state === 'RETURN' && this.goal && rem < 0.02 && Math.hypot(e.v[0], e.v[1]) < 0.12) { this.state = 'LAND'; this.say(t, 'Out of the maze. Landing'); }
    }
    const dy = clamp(wrap(want - r.yaw), -1.7 * dt, 1.7 * dt); r.yaw = wrap(r.yaw + dy); r.yawRate = dy / dt * 0.8;
  }
}

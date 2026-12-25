// 2D occupancy map from the lidar, scan matching against it, and registration of the map to the arena's 1 m grid.
import { clamp } from './math.js';
import { N } from './arena.js';
export const RES = 0.05, GW = 380, GH = 400;
const CELLS = GW * GH;
export class Slam {
  constructor(padInArena, start) {
    const n = GW * GH; this.lo = new Float32Array(n); this.mx = new Float32Array(4 * n); this.my = new Float32Array(4 * n); this.cn = new Uint16Array(4 * n); this.st = new Int32Array(n); this.sn = 0;
    // arena = Rot(th) * (est - start) + pad ; refined from the walls themselves
    this.g = { th: 0, tx: padInArena[0], ty: padInArena[1] }; this.pad = padInArena; this.freeze = 1000; /* scans, about 3 min: locking the angle sooner left up to 25 cm of error far from the pad */ this.s0 = [start[0], start[1]]; this.version = 0;
  }
  idx(x, y) { const i = Math.floor(x / RES), j = Math.floor(y / RES); return i < 2 || j < 2 || i >= GW - 2 || j >= GH - 2 ? -1 : j * GW + i; }
  toArena(x, y) { const { th, tx, ty } = this.g, a = x - this.s0[0], b = y - this.s0[1], c = Math.cos(th), s = Math.sin(th); return [c * a - s * b + tx, s * a + c * b + ty]; }
  toWorld(X, Y) { const { th, tx, ty } = this.g, a = X - tx, b = Y - ty, c = Math.cos(th), s = Math.sin(th); return [c * a + s * b + this.s0[0], -s * a + c * b + this.s0[1]]; }
  // Point-to-line matching. pts: [[x,y]...] in the estimated frame. Returns correction about (px,py) and information matrix.
  match(pts, px, py, sxy = 0.03, syaw = 0.012, cap = 0.12) {
    // Motion prediction as a prior: along a featureless corridor the walls say nothing, so the scan must not slide.
    const PR = 0.06 ** 2, w1 = PR / sxy ** 2, w3 = PR / syaw ** 2; const { mx, my, cn, lo } = this; let dx = 0, dy = 0, dt = 0, H, used = 0, raw;
    for (let it = 0; it < 6; it++) {
      H = new Float64Array(9); const b = [0, 0, 0], c = Math.cos(dt), s = Math.sin(dt); used = 0; const lim = it < 2 ? 0.15 : 0.08;
      for (const p of pts) {
        const rx = p[0] - px, ry = p[1] - py, x = px + dx + c * rx - s * ry, y = py + dy + s * rx + c * ry, i0 = this.idx(x, y); if (i0 < 0) continue;
        // Panels are only 5 cm thick, so both faces fall in neighbouring cells. Faces are kept apart by viewing quadrant.
        const ux = c * p[2] - s * p[3], uy = s * p[2] + c * p[3], q0 = (ux > 0 ? 1 : 0) + (uy > 0 ? 2 : 0); let nx = 0, ny = 0, r = 9;
        for (const q of [q0, q0 ^ 2, q0 ^ 1]) {
          const o = q * CELLS; let best = 1, bi = -1;
          for (let a = -2; a <= 2; a++) for (let e = -2; e <= 2; e++) { const i = i0 + a * GW + e; if (cn[o + i] && lo[i] > 0.6) { const d = (mx[o + i] - x) ** 2 + (my[o + i] - y) ** 2; if (d < best) { best = d; bi = i; } } }
          if (bi < 0) continue;
          let k = 0, sx = 0, sy = 0, xx = 0, xy = 0, yy = 0; const ox = mx[o + bi], oy = my[o + bi];
          for (let a = -2; a <= 2; a++) for (let e = -2; e <= 2; e++) { const i = bi + a * GW + e; if (cn[o + i] && lo[i] > 0.6) { const u = mx[o + i] - ox, v = my[o + i] - oy; k++; sx += u; sy += v; xx += u * u; xy += u * v; yy += v * v; } }
          if (k < 3) continue; sx /= k; sy /= k; xx = xx / k - sx * sx; xy = xy / k - sx * sy; yy = yy / k - sy * sy;
          const tr = xx + yy, dd = Math.sqrt(Math.max(0, (xx - yy) ** 2 / 4 + xy * xy)), l1 = tr / 2 + dd, l2 = tr / 2 - dd; if (l2 > 0.12 * l1) continue; // corner or blob
          const ang = 0.5 * Math.atan2(2 * xy, xx - yy), nX = -Math.sin(ang), nY = Math.cos(ang); if (q !== q0 && ((q ^ q0) === 2) !== Math.abs(nX) > Math.abs(nY)) continue; // that would be the far face
          nx = nX; ny = nY; r = nx * (ox + sx - x) + ny * (oy + sy - y); break;
        }
        if (Math.abs(r) > lim) continue;
        const X = x - px - dx, Y = y - py - dy, J = [nx, ny, -nx * Y + ny * X], hw = 1 / (1 + (r / 0.03) ** 2); used++; // robust weight
        for (let a = 0; a < 3; a++) { b[a] += hw * J[a] * r; for (let e = 0; e < 3; e++) H[a * 3 + e] += hw * J[a] * J[e]; }
      }
      if (used < 40) { this.why = 'few ' + used + '/' + pts.length; return null; }
      const Hs = Float64Array.from(H); Hs[0] += w1; Hs[4] += w1; Hs[8] += w3; raw = [...b]; b[0] -= w1 * dx; b[1] -= w1 * dy; b[2] -= w3 * dt;
      const D = solve3(Hs, b); dx += D[0]; dy += D[1]; dt += D[2]; if (Math.abs(D[0]) + Math.abs(D[1]) + Math.abs(D[2]) < 2e-4) break;
    }
    if (Math.hypot(dx, dy) > cap || Math.abs(dt) > 0.08) { this.why = `jump ${dx.toFixed(2)} ${dy.toFixed(2)} ${dt.toFixed(3)} used ${used}`; return null; }
    return { d: [dx, dy, dt], H, g: [0, 1, 2].map((k) => raw[k] + H[k * 3] * dx + H[k * 3 + 1] * dy + H[k * 3 + 2] * dt), used };
  }
  // Rulebook: the arena is a modular 1 m grid. Residual of this scan to the nearest grid lines, as a small pose correction.
  lattice(pts, px, py) {
    const { th } = this.g, c = Math.cos(th), s = Math.sin(th), H = new Float64Array(9), b = [0, 0, 0]; let used = 0; if (this.sn < this.freeze) return null; // only once the alignment has settled
    for (const p of pts) {
      const [X, Y] = this.toArena(p[0], p[1]), ex = X - Math.round(X), ey = Y - Math.round(Y), ax = Math.abs(ex), ay = Math.abs(ey), vx = ax < ay, r = vx ? ex : ey; if (Math.min(ax, ay) > 0.15 || Math.max(ax, ay) < 0.2) continue;
      const nx = vx ? c : s, ny = vx ? -s : c, x = p[0] - px, y = p[1] - py, J = [nx, ny, -nx * y + ny * x], w = 1 / (1 + (r / 0.05) ** 2); used++; // grid line normal in the drone's frame
      for (let a = 0; a < 3; a++) { b[a] -= w * J[a] * r; for (let e = 0; e < 3; e++) H[a * 3 + e] += w * J[a] * J[e]; }
    }
    if (used < 60) return null; const Hs = Float64Array.from(H); Hs[0] += 5; Hs[4] += 5; Hs[8] += 5; const d = solve3(Hs, b); return Math.hypot(d[0], d[1]) > 0.12 || Math.abs(d[2]) > 0.05 ? null : { H, g: b };
  }
  insert(rays) { // rays: [ox,oy,x,y,hit]
    const n = ++this.sn; this.version++;
    for (const [ox, oy, x, y, hit] of rays) { if (!hit) continue; const i = this.idx(x, y); if (i < 0) continue; const j = i + CELLS * ((x > ox ? 1 : 0) + (y > oy ? 2 : 0)), w = Math.min(this.cn[j], 25); this.mx[j] = (this.mx[j] * w + x) / (w + 1); this.my[j] = (this.my[j] * w + y) / (w + 1); if (this.cn[j] < 60000) this.cn[j]++; if (this.st[i] !== n) { this.st[i] = n; this.lo[i] = Math.min(6, this.lo[i] + 0.9); } }
    for (const [ox, oy, x, y, hit] of rays) {
      const L = Math.hypot(x - ox, y - oy) - (hit ? 0.06 : 0), ux = (x - ox) / (L || 1), uy = (y - oy) / (L || 1);
      for (let t = 0; t < L; t += RES * 0.9) { const i = this.idx(ox + ux * t, oy + uy * t); if (i < 0) break; if (this.st[i] === n || this.st[i] === -n) continue; this.st[i] = -n; this.lo[i] = Math.max(-4, this.lo[i] - 0.22); } // gentle, so thin wall ends survive
    }
  }
  // The arena is a modular 1 m grid, so walls must sit on whole metres. Solve the small launch misalignment from that.
  // Done once, early. After that the grid is fixed and only the pose is corrected: moving both would let the whole map slide.
  register() {
    if (this.sn >= this.freeze) return;
    const P = []; for (let j = 0; j < this.cn.length; j++) if (this.cn[j] > 1 && this.lo[j % CELLS] > 1.5) P.push([this.mx[j] - this.s0[0], this.my[j] - this.s0[1]]); if (P.length < 60) return;
    const g = this.g;
    for (let it = 0; it < 4; it++) {
      const H = new Float64Array(9), b = [0, 0, 0], c = Math.cos(g.th), s = Math.sin(g.th);
      for (const [a, e] of P) {
        const rx = c * a - s * e, ry = s * a + c * e, X = rx + g.tx, Y = ry + g.ty, ex = X - Math.round(X), ey = Y - Math.round(Y), vx = Math.abs(ex) < Math.abs(ey), r = vx ? ex : ey; if (Math.abs(r) > 0.2 || Math.min(Math.abs(ex), Math.abs(ey)) * 2 > Math.max(Math.abs(ex), Math.abs(ey))) continue;
        const J = vx ? [1, 0, -ry] : [0, 1, rx]; for (let u = 0; u < 3; u++) { b[u] -= J[u] * r; for (let v = 0; v < 3; v++) H[u * 3 + v] += J[u] * J[v]; }
      }
      H[0] += 300; H[4] += 300; H[8] += 400; b[0] -= 300 * (g.tx - this.pad[0]); b[1] -= 300 * (g.ty - this.pad[1]); b[2] -= 400 * g.th; /* hand placement is good to a few cm and degrees */ const D = solve3(H, b); g.tx += clamp(D[0], -0.05, 0.05); g.ty += clamp(D[1], -0.05, 0.05); g.th += clamp(D[2], -0.02, 0.02);
    }
  }
  // 1 = wall, 0 = open, -1 = unknown, for the edge between (x0,y0)-(x1,y1) in arena metres
  edge(x0, y0, x1, y1) {
    const nx = y1 - y0, ny = x0 - x1; let wall = 0, open = 0;
    for (let k = 0; k < 13; k++) {
      const t = 0.17 + 0.66 * k / 12, X = x0 + (x1 - x0) * t, Y = y0 + (y1 - y0) * t; let occ = false, fr = 0, m = 0;
      for (let u = -0.12; u <= 0.121; u += 0.04) { const [a, b] = this.toWorld(X + nx * u, Y + ny * u), i = this.idx(a, b); if (i < 0) continue; m++; if (this.lo[i] > 0.6) occ = true; else if (this.lo[i] < -0.3) fr++; }
      if (occ) wall++; else if (fr >= m - 1) open++;
    }
    return wall >= 5 ? 1 : open >= 6 ? 0 : -1;
  }
  gridMap() {
    const h = [], v = []; for (let a = 0; a <= N; a++) h.push(Array.from({ length: N }, (_, b) => this.edge(b, a, b + 1, a)));
    for (let a = 0; a < N; a++) v.push(Array.from({ length: N + 1 }, (_, b) => this.edge(b, a, b, a + 1))); return { h, v };
  }
}
export function solve3(H, b) {
  const t = 1e-4 * (H[0] + H[4]) + 1e-9, a = H[0] + t, e = H[4] + t, i = H[8] + t, [, B, C, , , F] = H;
  const A1 = e * i - F * F, A2 = C * F - B * i, A3 = B * F - C * e, det = a * A1 + B * A2 + C * A3;
  return [(A1 * b[0] + A2 * b[1] + A3 * b[2]) / det, (A2 * b[0] + (a * i - C * C) * b[1] + (B * C - a * F) * b[2]) / det, (A3 * b[0] + (B * C - a * F) * b[1] + (a * e - B * B) * b[2]) / det];
}

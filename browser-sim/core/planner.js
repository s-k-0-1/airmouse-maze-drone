// Clearance map, shortest safe paths through space already seen as free, and speed along them.
import { RES, GW, GH } from './slam.js';
import { clamp } from './math.js';
const n = GW * GH, INF = 1e9;
export const HARD = 0.33; // guard ring reaches 0.26 m from the centre
export class Planner {
  constructor(slam) { this.s = slam; this.d = new Float32Array(n); this.g = new Int32Array(n); this.par = new Int32Array(n); this.B = Array.from({ length: 256 }, () => []); this.panels = []; }
  clearance() { // Euclidean distance to the nearest occupied cell, capped at 1 m, two-pass vector transform
    const { lo } = this.s, d = this.d, big = 400, sx = new Int16Array(n).fill(200), sy = new Int16Array(n).fill(200), D = new Float32Array(n).fill(big * big);
    for (let i = 0; i < n; i++) if (lo[i] > 0.6) { sx[i] = sy[i] = 0; D[i] = 0; }
    for (const [a, b, c, e] of this.panels) for (let k = 0; k <= 25; k++) { const i = this.s.idx(a + (c - a) * k / 25, b + (e - b) * k / 25); if (i >= 0) { sx[i] = sy[i] = 0; D[i] = 0; } } // a panel seen in part is solid for its full 1 m
    const rel = (i, j, a, b) => { const x = sx[j] + a, y = sy[j] + b, q = x * x + y * y; if (q < D[i]) { D[i] = q; sx[i] = x; sy[i] = y; } };
    for (let y = 1; y < GH - 1; y++) { for (let x = 1; x < GW - 1; x++) { const i = y * GW + x; rel(i, i - 1, 1, 0); rel(i, i - GW, 0, 1); rel(i, i - GW - 1, 1, 1); rel(i, i - GW + 1, -1, 1); } for (let x = GW - 2; x > 0; x--) { const i = y * GW + x; rel(i, i + 1, -1, 0); } }
    for (let y = GH - 2; y > 0; y--) { for (let x = GW - 2; x > 0; x--) { const i = y * GW + x; rel(i, i + 1, -1, 0); rel(i, i + GW, 0, -1); rel(i, i + GW + 1, -1, -1); rel(i, i + GW - 1, 1, -1); } for (let x = 1; x < GW - 1; x++) { const i = y * GW + x; rel(i, i - 1, 1, 0); } }
    for (let i = 0; i < n; i++) d[i] = Math.min(1, Math.sqrt(D[i]) * RES);
  }
  at(x, y) { const i = this.s.idx(x, y); return i < 0 ? 0 : this.d[i]; }
  free(i) { return this.s.lo[i] < -0.3; }
  flood(x, y) { // travel cost from the drone to everywhere
    this.clearance(); const { d, g, par, B } = this, lo = this.s.lo; g.fill(INF); for (const b of B) b.length = 0;
    const s = this.s.idx(x, y); if (s < 0) return; const sx = s % GW, sy = Math.floor(s / GW), local = Math.min(HARD, Math.max(0.2, d[s] - 0.03)); g[s] = 0; par[s] = -1; B[0].push(s); let left = 1, c = 0;
    const N8 = [[1, 0, 10], [-1, 0, 10], [0, 1, 10], [0, -1, 10], [1, 1, 14], [1, -1, 14], [-1, 1, 14], [-1, -1, 14]];
    while (left > 0) {
      const b = B[c & 255];
      while (b.length) { const i = b.pop(); left--; if (g[i] !== c) continue; const X = i % GW, Y = (i - X) / GW;
        for (const [a, e, w] of N8) { const j = i + e * GW + a; if (X + a < 2 || X + a > GW - 3 || Y + e < 2 || Y + e > GH - 3) continue;
          const near = Math.abs(X + a - sx) + Math.abs(Y + e - sy) < 10; if (d[j] < (near ? local : HARD) || (lo[j] > -0.3 && !near)) continue;
          const k = c + Math.round(w * (1 + 20 * Math.max(0, 0.48 - d[j]))); if (k < g[j]) { g[j] = k; par[j] = i; B[k & 255].push(j); left++; } } }
      c++;
    }
  }
  cost(x, y) { const i = this.s.idx(x, y); return i < 0 || this.g[i] >= INF ? Infinity : this.g[i] * RES / 10; }
  near(x, y, r = 0.15) { // best reachable cell close to a point
    let b = Infinity, o = null; for (let a = -r; a <= r; a += RES) for (let e = -r; e <= r; e += RES) { const c = this.cost(x + a, y + e) + 3 * Math.hypot(a, e) + Math.max(0, 0.45 - this.at(x + a, y + e)) * 4; if (c < b) { b = c; o = [x + a, y + e, this.cost(x + a, y + e)]; } } return o;
  }
  los(x0, y0, x1, y1, clear = 0) { const L = Math.hypot(x1 - x0, y1 - y0), m = Math.ceil(L / RES); for (let k = 0; k <= m; k++) { const i = this.s.idx(x0 + (x1 - x0) * k / (m || 1), y0 + (y1 - y0) * k / (m || 1)); if (i < 0 || this.s.lo[i] > 0.6 || (clear && (this.d[i] < clear || !this.free(i)))) return false; } return true; }
  path(x0, y0, x1, y1) {
    let i = this.s.idx(x1, y1); if (i < 0 || this.g[i] >= INF) return null; const P = [[x1, y1]];
    while (this.par[i] >= 0) { i = this.par[i]; P.push([(i % GW + 0.5) * RES, (Math.floor(i / GW) + 0.5) * RES]); } P.reverse(); P[0] = [x0, y0];
    const Q = [P[0]]; for (let a = 0; a < P.length - 1;) { let b = Math.min(P.length - 1, a + 60); while (b > a + 1 && !this.los(...P[a], ...P[b], 0.43)) b -= 1; Q.push(P[b]); a = b; }
    let R = [Q[0]]; for (let k = 1; k < Q.length; k++) { const [a, b] = Q[k - 1], [c, e] = Q[k], m = Math.max(1, Math.round(Math.hypot(c - a, e - b) / 0.05)); for (let t = 1; t <= m; t++) R.push([a + (c - a) * t / m, b + (e - b) * t / m]); }
    for (let it = 0; it < 12; it++) { const S = R.map((p) => [...p]); for (let k = 1; k < R.length - 1; k++) { const a = Math.max(0, k - 3), b = Math.min(R.length - 1, k + 3), w = Math.min(k - a, b - k), q = [(R[k - w][0] + R[k][0] + R[k + w][0]) / 3, (R[k - w][1] + R[k][1] + R[k + w][1]) / 3]; if (this.at(...q) >= Math.min(0.45, this.at(...R[k]))) S[k] = q; } R = S; }
    return new Path(R, this);
  }
}
export class Path {
  constructor(P, pl, vmax = 1.3) {
    this.P = P; const m = P.length; this.S = [0]; for (let k = 1; k < m; k++) this.S.push(this.S[k - 1] + Math.hypot(P[k][0] - P[k - 1][0], P[k][1] - P[k - 1][1])); this.L = this.S[m - 1];
    this.V = P.map((p, k) => { const a = P[Math.max(0, k - 4)], b = P[Math.min(m - 1, k + 4)], u = [p[0] - a[0], p[1] - a[1]], v = [b[0] - p[0], b[1] - p[1]], lu = Math.hypot(...u), lv = Math.hypot(...v); let kap = 0; if (lu > 0.02 && lv > 0.02) kap = Math.abs(Math.atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1])) / ((lu + lv) / 2);
      return Math.min(vmax, Math.sqrt(0.8 / (kap + 1e-3)), 0.35 + 5 * Math.max(0, pl.at(...p) - 0.3)); });
    this.V[m - 1] = 0; for (let k = m - 2; k >= 0; k--) this.V[k] = Math.min(this.V[k], Math.sqrt(this.V[k + 1] ** 2 + 2 * 1.3 * (this.S[k + 1] - this.S[k])));
    this.s = 0; this.v = 0;
  }
  at(s) { const { S, P } = this; s = clamp(s, 0, this.L); let a = 0, b = S.length - 1; while (b - a > 1) { const m = (a + b) >> 1; if (S[m] <= s) a = m; else b = m; } if (b === 0) return { p: P[0], t: [0, 0], v: 0 }; const l = S[b] - S[a] || 1e-9, f = (s - S[a]) / l; return { p: [P[a][0] + (P[b][0] - P[a][0]) * f, P[a][1] + (P[b][1] - P[a][1]) * f], t: [(P[b][0] - P[a][0]) / l, (P[b][1] - P[a][1]) / l], v: Math.max(this.V[a] + (this.V[b] - this.V[a]) * f, this.L - s > 0.02 ? 0.08 : 0) }; }
  blocked(pl) { for (let s = this.s + 0.2; s < this.L; s += 0.05) { const { p } = this.at(s), i = pl.s.idx(...p); if (i < 0) return true; const X = pl.s.lo; for (let a = -5; a <= 5; a++) for (let b = -5; b <= 5; b++) if (a * a + b * b <= 30 && X[i + a * GW + b] > 1.2) return true; } return false; }
}

// World = list of axis-aligned boxes (and vertical cylinders) on a flat floor.
import { Rng } from './math.js';
export class World {
  constructor(kind, seed, w, d, h) {
    this.kind = kind; this.seed = seed; this.w = w; this.d = d; this.h = h;
    this.shapes = []; this.features = [];
  }
  box(x0, y0, z0, x1, y1, z1, mat, extra) {
    const s = { t: 0, a: [Math.min(x0, x1), Math.min(y0, y1), z0], b: [Math.max(x0, x1), Math.max(y0, y1), z1], mat, ...extra };
    this.shapes.push(s); return s;
  }
  cyl(x, y, z0, z1, r, mat, extra) {
    const s = { t: 1, x, y, r, a: [x - r, y - r, z0], b: [x + r, y + r, z1], mat, ...extra };
    this.shapes.push(s); return s;
  }
  finish() {
    this.gx = Math.ceil(this.w) + 2; this.gy = Math.ceil(this.d) + 2;
    this.cells = Array.from({ length: this.gx * this.gy }, () => []);
    this.shapes.forEach((s, i) => {
      if (s.mat === 'floor') return;
      const x0 = Math.max(0, Math.floor(s.a[0]) + 1), x1 = Math.min(this.gx - 1, Math.floor(s.b[0]) + 1);
      const y0 = Math.max(0, Math.floor(s.a[1]) + 1), y1 = Math.min(this.gy - 1, Math.floor(s.b[1]) + 1);
      for (let y = y0; y <= y1; y++) for (let x = x0; x <= x1; x++) this.cells[y * this.gx + x].push(i);
    });
    this.stamp = new Int32Array(this.shapes.length); this.stampN = 0;
    this.floorId = this.shapes.findIndex((s) => s.mat === 'floor');
    this.makeFeatures();
    return this;
  }
  // Nearest hit distance along unit direction, or Infinity. Hit shape index in this.hit.
  ray(ox, oy, oz, dx, dy, dz, max) {
    let best = max; this.hit = -1;
    if (dz < -1e-9) { const t = -oz / dz; if (t < best) { best = t; this.hit = this.floorId; } }
    // the roof is a net: rays pass through
    const n = ++this.stampN, ix = 1 / (dx || 1e-12), iy = 1 / (dy || 1e-12), iz = 1 / (dz || 1e-12);
    let cx = Math.floor(ox) + 1, cy = Math.floor(oy) + 1;
    const sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1, tdx = Math.abs(ix), tdy = Math.abs(iy);
    let tx = ((dx > 0 ? cx : cx - 1) - ox) * ix, ty = ((dy > 0 ? cy : cy - 1) - oy) * iy, t0 = 0;
    while (t0 < best && cx >= 0 && cy >= 0 && cx < this.gx && cy < this.gy) {
      const list = this.cells[cy * this.gx + cx];
      for (let k = 0; k < list.length; k++) {
        const i = list[k]; if (this.stamp[i] === n) continue; this.stamp[i] = n;
        const t = hitShape(this.shapes[i], ox, oy, oz, dx, dy, dz, ix, iy, iz);
        if (t < best) { best = t; this.hit = i; }
      }
      if (tx < ty) { t0 = tx; tx += tdx; cx += sx; } else { t0 = ty; ty += tdy; cy += sy; }
    }
    return this.hit < 0 ? Infinity : best;
  }
  // Horizontal clearance of a disc at height band, ground truth; used only for collision and world validation.
  clearance(x, y, z0, z1, limit = 1) {
    let best = limit; const n = ++this.stampN;
    const c0 = Math.max(0, Math.floor(x - limit) + 1), c1 = Math.min(this.gx - 1, Math.floor(x + limit) + 1);
    const r0 = Math.max(0, Math.floor(y - limit) + 1), r1 = Math.min(this.gy - 1, Math.floor(y + limit) + 1);
    for (let r = r0; r <= r1; r++) for (let c = c0; c <= c1; c++) for (const i of this.cells[r * this.gx + c]) {
      if (this.stamp[i] === n) continue; this.stamp[i] = n;
      const s = this.shapes[i]; if (s.b[2] <= z0 || s.a[2] >= z1) continue;
      const d = s.t ? Math.max(0, Math.hypot(x - s.x, y - s.y) - s.r)
        : Math.hypot(Math.max(s.a[0] - x, 0, x - s.b[0]), Math.max(s.a[1] - y, 0, y - s.b[1]));
      if (d < best) best = d;
    }
    return best;
  }
  // Visual texture points a feature tracker could lock on to, scattered over surfaces.
  makeFeatures() {
    const rng = new Rng(this.seed * 7919 + 13), dens = { floor: 8, wall: 1.5 }; // points per square metre; plain panels give few (assumption)
    this.fcells = Array.from({ length: this.gx * this.gy }, () => []);
    const add = (p) => { const c = (Math.floor(p[1]) + 1) * this.gx + Math.floor(p[0]) + 1; if (this.fcells[c]) { this.fcells[c].push(this.features.length); this.features.push(p); } };
    for (const s of this.shapes) {
      const L = [0, 1, 2].map((k) => s.b[k] - s.a[k]), den = dens[s.mat] ?? 5;
      for (let ax = 0; ax < 3; ax++) for (let side = 0; side < 2; side++) {
        if ((s.mat === 'floor' && !(ax === 2 && side)) || (s.t && ax < 2)) continue;
        const u = (ax + 1) % 3, v = (ax + 2) % 3; let n = L[u] * L[v] * den; n = Math.floor(n) + (rng.next() < n % 1 ? 1 : 0);
        for (let i = 0; i < n; i++) { const p = [0, 0, 0]; p[ax] = side ? s.b[ax] : s.a[ax]; p[u] = rng.range(s.a[u], s.b[u]); p[v] = rng.range(s.a[v], s.b[v]); add(p); }
      }
    }
  }
}
function hitShape(s, ox, oy, oz, dx, dy, dz, ix, iy, iz) {
  let a = (s.a[2] - oz) * iz, b = (s.b[2] - oz) * iz; if (a > b) { const t = a; a = b; b = t; }
  if (s.t) {
    const fx = ox - s.x, fy = oy - s.y, A = dx * dx + dy * dy, B = fx * dx + fy * dy, C = fx * fx + fy * fy - s.r * s.r;
    const D = B * B - A * C; if (D < 0 || A < 1e-12) return Infinity;
    const q = Math.sqrt(D); a = Math.max(a, (-B - q) / A); b = Math.min(b, (-B + q) / A);
  } else {
    let c = (s.a[0] - ox) * ix, d = (s.b[0] - ox) * ix; if (c > d) { const t = c; c = d; d = t; }
    if (c > a) a = c; if (d < b) b = d;
    c = (s.a[1] - oy) * iy; d = (s.b[1] - oy) * iy; if (c > d) { const t = c; c = d; d = t; }
    if (c > a) a = c; if (d < b) b = d;
  }
  return a > b || b < 0 ? Infinity : a < 0 ? Infinity : a;
}

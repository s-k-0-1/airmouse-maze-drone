// 15-state error-state Kalman filter: position, velocity, attitude, gyro bias, accelerometer bias.
// Inputs: IMU (200 Hz), stereo camera landmarks (30 Hz), lidar scan matching (5.5 Hz), floor height from depth. No GPS, no compass.
import { qexp, qmul, qnorm, qmat, mv, mtv, wrap } from './math.js';
const n = 15;
export class Ekf {
  constructor(p, yaw) {
    this.p = [...p]; this.v = [0, 0, 0]; this.q = [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)]; this.bg = [0, 0, 0]; this.ba = [0, 0, 0];
    this.P = new Float64Array(225); const s = [0.005, 0.005, 0.005, 0.01, 0.01, 0.01, 0.02, 0.02, 0.002, 0.002, 0.002, 0.002, 0.1, 0.1, 0.1];
    s.forEach((x, i) => (this.P[i * 16] = x * x)); this.T = new Float64Array(225);
  }
  predict(gyro, acc, dt, sg, sa) {
    const w = gyro.map((x, k) => x - this.bg[k]), a = acc.map((x, k) => x - this.ba[k]), R = qmat(this.q), aw = mv(R, a); aw[2] -= 9.81;
    for (let k = 0; k < 3; k++) { this.p[k] += this.v[k] * dt + aw[k] * dt * dt / 2; this.v[k] += aw[k] * dt; }
    this.q = qnorm(qmul(this.q, qexp(w[0] * dt, w[1] * dt, w[2] * dt)));
    const F = []; for (let i = 0; i < n; i++) F.push([i, i, 1]);
    for (let k = 0; k < 3; k++) { F.push([k, 3 + k, dt], [6 + k, 9 + k, -dt]); for (let j = 0; j < 3; j++) F.push([3 + k, 12 + j, -R[k * 3 + j] * dt]);
      const r = [R[k * 3], R[k * 3 + 1], R[k * 3 + 2]]; // -R[a]x
      F.push([3 + k, 6, -(r[1] * a[2] - r[2] * a[1]) * dt], [3 + k, 7, -(r[2] * a[0] - r[0] * a[2]) * dt], [3 + k, 8, -(r[0] * a[1] - r[1] * a[0]) * dt]); }
    F.push([6, 7, w[2] * dt], [6, 8, -w[1] * dt], [7, 6, -w[2] * dt], [7, 8, w[0] * dt], [8, 6, w[1] * dt], [8, 7, -w[0] * dt]);
    const P = this.P, T = this.T; T.fill(0);
    for (const [i, j, f] of F) for (let c = 0; c < n; c++) T[i * n + c] += f * P[j * n + c];
    P.fill(0); for (const [i, j, f] of F) for (let c = 0; c < n; c++) P[c * n + i] += f * T[c * n + j];
    // Keep P exactly symmetric. Rounding differences otherwise grow tenfold every 100 s and wreck the filter after about 12 minutes.
    for (let i = 1; i < n; i++) for (let j = 0; j < i; j++) P[i * n + j] = P[j * n + i] = (P[i * n + j] + P[j * n + i]) / 2;
    for (let k = 0; k < 3; k++) { P[k * 16] += 4e-5 * dt; P[(3 + k) * 16] += sa * sa * dt; P[(6 + k) * 16] += sg * sg * dt; P[(9 + k) * 16] += 1e-9 * dt; P[(12 + k) * 16] += 1e-6 * dt; }
  }
  // One scalar measurement: residual r, sparse Jacobian (idx,val), variance R. Returns false when gated out.
  scalar(idx, val, r, R, gate = 16) {
    const P = this.P, PH = new Float64Array(n); let S = R;
    for (let i = 0; i < n; i++) { let s = 0; for (let k = 0; k < idx.length; k++) s += P[i * n + idx[k]] * val[k]; PH[i] = s; }
    for (let k = 0; k < idx.length; k++) S += val[k] * PH[idx[k]];
    if (gate && r * r > gate * S) return false;
    const g = r / S, dx = PH; for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) P[i * n + j] -= PH[i] * PH[j] / S;
    for (let k = 0; k < 3; k++) { this.p[k] += dx[k] * g; this.v[k] += dx[3 + k] * g; this.bg[k] += dx[9 + k] * g; this.ba[k] += dx[12 + k] * g; }
    this.q = qnorm(qmul(this.q, qexp(dx[6] * g, dx[7] * g, dx[8] * g))); return true;
  }
  // Landmark seen at body-frame point z, stored at world L. axes: 3 body-frame unit vectors with their sigmas.
  landmark(L, z, axes, sig) {
    for (let m = 0; m < 3; m++) {
      const R = qmat(this.q), h = mtv(R, [L[0] - this.p[0], L[1] - this.p[1], L[2] - this.p[2]]), u = axes[m];
      const r = u[0] * (z[0] - h[0]) + u[1] * (z[1] - h[1]) + u[2] * (z[2] - h[2]), Ru = mv(R, u);
      const c = [u[1] * h[2] - u[2] * h[1], u[2] * h[0] - u[0] * h[2], u[0] * h[1] - u[1] * h[0]]; // u^T [h]x
      if (!this.scalar([0, 1, 2, 6, 7, 8], [-Ru[0], -Ru[1], -Ru[2], c[0], c[1], c[2]], r, sig[m] ** 2, 12)) return false;
    }
    return true;
  }
  // Lidar scan: normal equations H d = g for a pose change d = [dx,dy,dyaw], measured from the pose before the update.
  // Whitened by Cholesky and applied row by row, so directions the walls cannot observe carry no weight.
  planar(g, H, s2) {
    const eps = 1e-3 * (H[0] + H[4]), l00 = Math.sqrt(H[0] + eps), l10 = H[3] / l00, l20 = H[6] / l00, l11 = Math.sqrt(Math.max(eps, H[4] + eps - l10 * l10)), l21 = (H[7] - l20 * l10) / l11, l22 = Math.sqrt(Math.max(1e-3, H[8] - l20 * l20 - l21 * l21));
    const z0 = g[0] / l00, z1 = (g[1] - l10 * z0) / l11, z2 = (g[2] - l20 * z0 - l21 * z1) / l22;
    const rows = [[l00, l10, l20, z0], [0, l11, l21, z1], [0, 0, l22, z2]], p0 = [...this.p], y0 = this.yaw();
    for (const [a, b, c, z] of rows) {
      const R = qmat(this.q), ex = this.p[0] - p0[0], ey = this.p[1] - p0[1], et = wrap(this.yaw() - y0);
      this.scalar([0, 1, 6, 7, 8], [a, b, c * R[6], c * R[7], c * R[8]], z - a * ex - b * ey - c * et, s2, 0);
    }
  }
  yaw() { const q = this.q; return Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3])); }
}

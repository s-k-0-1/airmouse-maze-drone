// True quadcopter physics plus the flight controller loop. The controller only ever receives estimates.
import { HW } from './hardware.js';
import { clamp, qexp, qmul, qnorm, qmat, mv, mtv, wrap, yawOf } from './math.js';
const G = 9.81, A = HW.arm;
export const ROTORS = [[A, A, 1], [-A, -A, 1], [A, -A, -1], [-A, A, -1]]; // x, y, spin
export class Vehicle {
  constructor(pos, yaw, rng) {
    this.p = [...pos]; this.v = [0, 0, 0]; this.q = [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)]; this.w = [0, 0, 0];
    this.thr = [0, 0, 0, 0]; this.cmd = [0, 0, 0, 0]; this.rng = rng; this.gust = [0, 0, 0]; this.acc = [0, 0, 0]; this.usedWh = 0; this.power = 0; this.ground = 0; this.contacts = 0; this.inContact = false; this.maxImpact = 0;
  }
  step(dt, world) {
    let T = 0, tx = 0, ty = 0, tz = 0, pw = HW.avionicsW; const sag = 1 - 0.12 * this.usedWh / HW.battWh;
    for (let i = 0; i < 4; i++) {
      const lim = HW.maxThrust * sag * sag; this.thr[i] += (clamp(this.cmd[i], 0, lim) - this.thr[i]) * dt / HW.motorTau;
      const f = this.thr[i], [x, y, s] = ROTORS[i]; T += f; tx += y * f; ty -= x * f; tz -= s * HW.torqueRatio * f;
      pw += f ** 1.5 / Math.sqrt(2 * 1.2 * HW.propArea) / HW.propEff;
    }
    this.power = pw; this.usedWh += pw * dt / 3600;
    const R = qmat(this.q), near = this.near ?? 1, amp = T > 2 ? 0.25 + 0.35 * (1 - near) : 0;
    for (let k = 0; k < 3; k++) this.gust[k] += -this.gust[k] * dt / 0.4 + amp * Math.sqrt(2 * dt / 0.4) * this.rng.gauss(); // recirculating air near walls
    const a = [0, 1, 2].map((k) => (R[k * 3 + 2] * T - HW.drag * this.v[k]) / HW.mass + (T > 2 ? this.gust[k] : 0)); a[2] -= G;
    const pen = this.ground + HW.legs - this.p[2];
    if (pen > 0) { a[2] += pen * 900 - this.v[2] * 45; a[0] -= this.v[0] * 25; a[1] -= this.v[1] * 25; for (let k = 0; k < 3; k++) this.w[k] *= 0.9; }
    this.acc = a; for (let k = 0; k < 3; k++) { this.v[k] += a[k] * dt; this.p[k] += this.v[k] * dt; }
    const I = HW.inertia, w = this.w;
    const wd = [(tx - (I[2] - I[1]) * w[1] * w[2]) / I[0], (ty - (I[0] - I[2]) * w[0] * w[2]) / I[1], (tz - (I[1] - I[0]) * w[0] * w[1]) / I[2]];
    for (let k = 0; k < 3; k++) w[k] += wd[k] * dt;
    this.q = qnorm(qmul(this.q, qexp(w[0] * dt, w[1] * dt, w[2] * dt)));
  }
  // Exact guard-ring contact test against ground truth. Returns clearance in metres.
  touch(world) {
    const R = qmat(this.q); let min = 1;
    for (const [x, y] of ROTORS) { const o = mv(R, [x, y, 0]); min = Math.min(min, world.clearance(this.p[0] + o[0], this.p[1] + o[1], this.p[2] + o[2] - 0.03, this.p[2] + o[2] + 0.03, 1) - HW.guardR); }
    this.near = clamp(min / 0.5, 0, 1);
    if (min <= 0) { if (!this.inContact) { this.contacts++; this.maxImpact = Math.max(this.maxImpact, Math.hypot(this.v[0], this.v[1])); } this.inContact = true; this.v[0] *= -0.3; this.v[1] *= -0.3; } else this.inContact = false;
    return min;
  }
  specificForce() { const R = qmat(this.q); return mtv(R, [this.acc[0], this.acc[1], this.acc[2] + G]); }
}
export class FlightController {
  constructor() { this.iv = [0, 0, 0]; this.on = false; }
  // est: {p,v,q}; ref: {p,v,a,yaw,yawRate}; gyro: bias-corrected body rates
  update(est, ref, gyro, dt) {
    if (!this.on) { this.iv = [0, 0, 0]; return [0, 0, 0, 0]; }
    const ac = [0, 0, 0];
    for (let k = 0; k < 3; k++) {
      const vs = ref.v[k] + clamp((ref.p[k] - est.p[k]) * 2.6, -0.8, 0.8), e = vs - est.v[k];
      this.iv[k] = clamp(this.iv[k] + e * 0.8 * dt, k < 2 ? -0.7 : -2.5, k < 2 ? 0.7 : 2.5); ac[k] = clamp((ref.a?.[k] ?? 0) + e * 5 + this.iv[k], k < 2 ? -3.2 : -4.5, k < 2 ? 3.2 : 4.5);
    }
    const f = [ac[0], ac[1], ac[2] + G], n = Math.hypot(...f), zb = f.map((x) => x / n), R = qmat(est.q);
    const thrust = HW.mass * Math.max(0, f[0] * R[2] + f[1] * R[5] + f[2] * R[8]);
    const zc = mtv(R, zb), yawE = wrap(ref.yaw - yawOf(est.q)); // tilt error in body frame
    const rs = [-zc[1] * 11, zc[0] * 11, clamp(yawE * 3 + (ref.yawRate || 0), -2.2, 2.2)];
    const I = HW.inertia, t = [I[0] * 26 * (rs[0] - gyro[0]), I[1] * 26 * (rs[1] - gyro[1]), clamp(I[2] * 9 * (rs[2] - gyro[2]), -0.12, 0.12)];
    return ROTORS.map(([x, y, s]) => clamp(thrust / 4 + t[0] * Math.sign(y) / (4 * A) - t[1] * Math.sign(x) / (4 * A) - s * t[2] / (4 * HW.torqueRatio), 0.15, HW.maxThrust));
  }
}

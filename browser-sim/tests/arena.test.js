import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { makeArena, parseMaze, randomMaze, N } from '../core/arena.js';
import { HW, PARTS } from '../core/hardware.js';
import { Ekf } from '../core/ekf.js';
import { ref, fly } from './helper.js';
const reach = (m) => { const seen = new Set([0]), q = [0]; while (q.length) { const k = q.pop(), r = Math.floor(k / N), c = k % N; for (const [a, b, w] of [[r + 1, c, m.h[r + 1][c]], [r - 1, c, m.h[r][c]], [r, c + 1, m.v[r][c + 1]], [r, c - 1, m.v[r][c]]]) if (!w && a >= 0 && b >= 0 && a < N && b < N && !seen.has(a * N + b)) { seen.add(a * N + b); q.push(a * N + b); } } return seen.size; };

test('every maze is fully reachable, with one entrance and 4 to 6 survivors', () => {
  for (let s = 0; s < 200; s++) { const m = s ? randomMaze(s) : parseMaze(ref); assert.equal(reach(m), 225, `maze ${s}`); assert.ok(m.survivors.length >= 4 && m.survivors.length <= 6);
    const gaps = m.h[0].filter((x) => !x).length + m.h[N].filter((x) => !x).length + m.v.filter((r) => !r[0]).length + m.v.filter((r) => !r[N]).length; assert.equal(gaps, 1, `maze ${s} outer gaps`); }
});
test('survivors stand clear of walls and inside the square they are scored in', () => { for (let s = 0; s < 40; s++) { const w = makeArena(s, ref); for (const p of w.survivors) assert.ok(p.cell.every((c) => c >= 0 && c < N)); } });
test('aircraft obeys the 10 kg limit and can hover with margin', () => { assert.ok(HW.mass < 10); assert.ok(Math.abs(PARTS.reduce((a, p) => a + p.g, 0) / 1000 - HW.mass) < 1e-9); assert.ok(4 * HW.maxThrust > 2 * HW.mass * 9.81); });
test('same seed gives exactly the same flight', () => { const a = fly(3, (s) => s.t > 25), b = fly(3, (s) => s.t > 25); assert.deepEqual(a.veh.p, b.veh.p); });
test('the drone software never reads ground truth', () => { for (const f of ['brain', 'planner', 'slam', 'ekf']) { const src = readFileSync(new URL(`../core/${f}.js`, import.meta.url), 'utf8').replace(/\/\/.*$/gm, ''); assert.ok(!/world\.|\bveh\b|survivors|\.maze\b/.test(src), f); } });
test('position filter stays numerically sound for a full 30 minutes', () => {
  const e = new Ekf([0, 0, 1], 0); let k = 0; for (let t = 0; t < 1800; t += 0.005, k++) { const w = Math.sin(t) * 1.5; e.predict([0, 0, w], [Math.sin(t * 2), Math.cos(t), 9.81], 0.005, 4e-4, 2e-3); if (k % 7 === 0) for (let i = 0; i < 3; i++) e.scalar([i], [1], -0.1 * e.p[i], 4e-4, 0); if (k % 36 === 0) e.scalar([6, 7, 8], [0.1, 0.1, 1], 0, 1e-4, 0); }
  for (let i = 0; i < 15; i++) { assert.ok(e.P[i * 16] > 0 && e.P[i * 16] < 1); for (let j = 0; j < i; j++) assert.ok(Math.abs(e.P[i * 15 + j] - e.P[j * 15 + i]) < 1e-6 * Math.sqrt(e.P[i * 16] * e.P[j * 16])); }
});

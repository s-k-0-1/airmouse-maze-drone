// Rulebook 2.2, Phase 4D scoring for AirMouse. Uses ground truth; never visible to the drone.
import { N } from './arena.js';
export function score(sim) {
  const { h, v } = sim.world.maze, m = sim.brain.grid, b = sim.brain; let cells = 0; const bad = [];
  for (let r = 0; r < N; r++) for (let c = 0; c < N; c++) { const ok = m.h[r][c] === h[r][c] && m.h[r + 1][c] === h[r + 1][c] && m.v[r][c] === v[r][c] && m.v[r][c + 1] === v[r][c + 1]; if (ok) cells++; else bad.push([c, r]); }
  const used = new Set(); let found = 0, wrong = 0;
  for (const t of b.tags()) { const s = sim.world.survivors.find((q) => !used.has(q.id) && q.cell[0] === t.cell[0] && q.cell[1] === t.cell[1]); if (s) { used.add(s.id); found++; } else wrong++; }
  const placed = sim.world.survivors.length, exited = b.state === 'DONE' && !b.aborted, contacts = sim.veh.contacts, crash = sim.crashed ? 1 : 0, T = b.flightTime(sim.t);
  const off = Math.max(Math.abs(sim.veh.p[0] - sim.world.pad[0]), Math.abs(sim.veh.p[1] - sim.world.pad[1])), padMiss = b.state === 'DONE' && off > 0.305 + 0.0 ? 1 : 0;
  const pts = { survivors: 40 * found, map: Math.round(220 * cells / 225), gcs: 50, exit: exited ? 50 : 0, fast: exited && T < 900 ? 25 : 0, safe: exited && !contacts && !crash ? 15 : 0, penalty: -(50 * crash + 10 * padMiss) };
  const total = Object.values(pts).reduce((a, x) => a + x, 0);
  return { pts, total, max: 600 - 240 + 40 * placed, found, placed, wrong, cells, bad, contacts, crash, time: T, padOffset: off, exited, distance: sim.dist, battery: 1 - sim.veh.usedWh / 111 };
}

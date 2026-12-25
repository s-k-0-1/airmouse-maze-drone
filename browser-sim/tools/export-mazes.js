// node tools/export-mazes.js <first> <count> : writes mazes for the Python/ArduPilot simulation, in arena metres.
import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { makeArena, OX, OY } from '../core/arena.js';
const ref = JSON.parse(readFileSync(new URL('../core/reference-maze.json', import.meta.url))), a = +(process.argv[2] ?? 0), n = +(process.argv[3] ?? 1); const out = new URL('../../flight/sim/mazes/', import.meta.url); mkdirSync(out, { recursive: true });
const r = (x) => Math.round(x * 1e4) / 1e4;
for (let s = a; s < a + n; s++) { const w = makeArena(s, ref);
  writeFileSync(new URL(`${s}.json`, out), JSON.stringify({ seed: s, h: w.maze.h, v: w.maze.v, pad: [0.5, -0.5], survivors: w.survivors.map((q) => ({ id: q.id, x: r(q.x - OX), y: r(q.y - OY), cell: q.cell, pose: q.pose })),
    boxes: w.shapes.filter((q) => q.mat !== 'floor').map((q) => ({ b: [r(q.a[0] - OX), r(q.a[1] - OY), r(q.a[2]), r(q.b[0] - OX), r(q.b[1] - OY), r(q.b[2])], m: q.mat, p: q.person || 0, t: q.part ? 1 : 0, c: q.clutter || 0 })) })); }

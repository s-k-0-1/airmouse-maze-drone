// node tools/fly.js <seed> : one mission with a report. Seed 0 is the rulebook's reference maze.
import { readFileSync } from 'node:fs';
import { makeArena } from '../core/arena.js';
import { Sim } from '../core/sim.js';
import { score } from '../core/score.js';
const seed = +(process.argv[2] ?? 0), ref = JSON.parse(readFileSync(new URL('../core/reference-maze.json', import.meta.url)));
const lim = +(process.argv[3] ?? 1800), sim = new Sim(makeArena(seed, ref), seed), w0 = Date.now(); let nxt = 0, logged = 0;
while (!sim.over && sim.t < lim && Date.now() - w0 < 55000) { sim.step(); while (logged < sim.brain.log.length) { const l = sim.brain.log[logged++]; console.log(l.t.toFixed(1).padStart(6), l.msg); }
  if (process.argv[4] && sim.t > nxt) { nxt += +process.argv[4]; const b = sim.brain, v = sim.veh; console.log(sim.t.toFixed(1), b.state, 'p', v.p.map((x) => x.toFixed(2)).join(), 'err', (sim.err * 100).toFixed(1), 'v', Math.hypot(v.v[0], v.v[1]).toFixed(2), 'done', (b.seenFrac * 225).toFixed(0), 'goal', b.goal?.cell && b.name(b.goal.cell), 'cl', sim.clear?.toFixed(2), 'match', sim.stats.match, sim.stats.fail, 'lm', sim.stats.tracked, 'W', v.power.toFixed(0)); } }
const s = score(sim); s.bad = s.bad.length; console.log(JSON.stringify(s)); console.log('wall s', (Date.now() - w0) / 1000, 'g', JSON.stringify(sim.slam.g));

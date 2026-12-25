// node tools/batch.js <first seed> <count> [label] : independent missions in parallel, scored by rulebook 2.2.
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { makeArena } from '../core/arena.js';
import { Sim } from '../core/sim.js';
import { score } from '../core/score.js';
if (!isMainThread) {
  const ref = JSON.parse(readFileSync(new URL('../core/reference-maze.json', import.meta.url)));
  parentPort.on('message', (seed) => {
    const w0 = Date.now(), sim = new Sim(makeArena(seed, ref), seed, workerData); try { while (!sim.over && sim.t < 1900 && Date.now() - w0 < 240000) sim.step(); } catch (e) { parentPort.postMessage({ seed, error: e.stack }); return; }
    const s = score(sim), e = [...sim.errs].sort((a, b) => a - b); parentPort.postMessage({ seed, ...s, bad: s.bad, state: sim.brain.state, errMed: e[e.length >> 1], errMax: e.at(-1), imuOnly: sim.insErr, fails: sim.stats.fail, whys: sim.whys?.slice(0, 3), wall: (Date.now() - w0) / 1000, tail: sim.brain.log.slice(-2).map((l) => l.msg) });
  });
} else {
  const a = +(process.argv[2] ?? 0), n = +(process.argv[3] ?? 12), label = process.argv[4], jobs = Array.from({ length: n }, (_, i) => a + i), out = [], K = Math.min(+(process.env.JOBS || 7), n);
  await Promise.all(Array.from({ length: K }, () => new Promise((res) => { const w = new Worker(new URL(import.meta.url), { workerData: JSON.parse(process.argv[5] || '{}') }), nx = () => { const j = jobs.shift(); if (j === undefined) { w.terminate(); res(); } else w.postMessage(j); }; w.on('message', (r) => { out.push(r); nx(); }); nx(); })));
  out.sort((x, y) => x.seed - y.seed); const f = (x, d = 0) => (x === undefined ? '-' : x.toFixed(d));
  for (const r of out) console.log(r.error ? `${r.seed} ERROR ${r.error}` : `seed ${String(r.seed).padStart(3)} score ${r.total}/${r.max} surv ${r.found}/${r.placed} wrong ${r.wrong} map ${r.cells}/225 time ${f(r.time)}s contacts ${r.contacts} crash ${r.crash} pad ${f(r.padOffset * 100, 1)}cm err ${f(r.errMed * 100, 1)}/${f(r.errMax * 100, 1)}cm batt ${f(r.battery * 100)}% dist ${f(r.distance)}m fails ${r.fails} ${r.whys ? '(' + r.whys.join('; ') + ')' : ''} ${r.state} wall ${f(r.wall)}s | ${r.tail.join(' / ')}`);
  if (label) { mkdirSync('results', { recursive: true }); writeFileSync(`results/${label}.json`, JSON.stringify(out.map((r) => ({ ...r, bad: r.bad?.length })), null, 1)); }
}

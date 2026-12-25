import { readFileSync } from 'node:fs';
import { makeArena } from '../core/arena.js';
import { Sim } from '../core/sim.js';
export const ref = JSON.parse(readFileSync(new URL('../core/reference-maze.json', import.meta.url)));
export const fly = (seed, until, opt) => { const s = new Sim(makeArena(seed, ref), seed, opt); while (!s.over && !until(s) && s.t < 1900) s.step(); return s; };
export const run = (s, sec) => { const e = s.t + sec; while (s.t < e && !s.over) s.step(); };

import test from 'node:test';
import assert from 'node:assert/strict';
import { score } from '../core/score.js';
import { HW } from '../core/hardware.js';
import { fly, run } from './helper.js';
test('recall brings it back to the pad', () => { const s = fly(3, (x) => x.brain.state === 'EXPLORE' && x.brain.flightTime(x.t) > 60); s.brain.recall(s.t); run(s, 240); assert.equal(s.brain.state, 'DONE'); assert.equal(s.crashed, false); assert.ok(score(s).padOffset < 0.305); });
test('abort lands where it is', () => { const s = fly(3, (x) => x.brain.flightTime(x.t) > 40), p = [...s.veh.p]; s.brain.abort(s.t); run(s, 20); assert.equal(s.brain.state, 'DONE'); assert.ok(Math.hypot(s.veh.p[0] - p[0], s.veh.p[1] - p[1]) < 1); assert.equal(score(s).pts.exit, 0); });
test('low battery sends it home', () => { const s = fly(3, (x) => x.brain.flightTime(x.t) > 40); s.veh.usedWh = HW.battWh * 0.73; run(s, 1); assert.equal(s.brain.state, 'RETURN'); });

import test from 'node:test';
import assert from 'node:assert/strict';
import { score } from '../core/score.js';
import { HW } from '../core/hardware.js';
import { fly, run } from './helper.js';
test('radio loss: carries on for 15 s, then flies home', () => { const s = fly(3, (x) => x.brain.flightTime(x.t) > 40); s.brain.link(s.t, false); run(s, 14); assert.equal(s.brain.state, 'EXPLORE'); run(s, 3); assert.equal(s.brain.state, 'RETURN'); run(s, 240); assert.equal(s.brain.state, 'DONE'); assert.ok(score(s).padOffset < 0.305); });
test('short radio dropout does not end the mission', () => { const s = fly(3, (x) => x.brain.flightTime(x.t) > 40); s.brain.link(s.t, false); run(s, 8); s.brain.link(s.t, true); run(s, 12); assert.equal(s.brain.state, 'EXPLORE'); });
test('emergency stop cuts the motors at once', () => { const s = fly(3, (x) => x.brain.flightTime(x.t) > 20); s.brain.emergencyStop(s.t); s.step(); assert.deepEqual(s.veh.cmd, [0, 0, 0, 0]); assert.equal(s.brain.motors, false); });

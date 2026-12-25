// Runs the same simulation as the command-line tests, in the background, and reports to the page.
import { makeArena, OX, OY } from '../core/arena.js';
import { Sim } from '../core/sim.js';
import { score } from '../core/score.js';
import { HW } from '../core/hardware.js';
import { yawOf } from '../core/math.js';
let sim = null, world = null, seed = 0, speed = 1, running = false, ended = 0, last = 0, lastPost = 0, logged = 0, gridSent = 0, lidarSent = null, real = 1, acc = 0, ref = null;
const refReady = fetch('../core/reference-maze.json').then((r) => r.json()).then((j) => { ref = j; });
function load(s) {
  seed = s; world = makeArena(seed, ref); sim = new Sim(world, seed); running = false; ended = 0; logged = 0; gridSent = 0; lidarSent = null; acc = 0;
  postMessage({ type: 'world', seed, shapes: world.shapes.map((q) => ({ a: q.a, b: q.b, mat: q.mat, person: q.person, clutter: q.clutter })), survivors: world.survivors, pad: world.pad }); post(true);
}
// Display only: what the lidar and camera sweep right now, used to colour the building in as it is seen.
function paint(P, seen) {
  const v = sim.veh, put = (o, d, t) => {
    const s = world.shapes[world.hit]; if (!s) return; if (s.person || s.clutter) { seen.add(world.hit); return; } const x = o[0] + d[0] * t, y = o[1] + d[1] * t;
    if (s.mat === 'floor') { P.push(x, y, 4); return; } const e = [Math.abs(x - s.a[0]), Math.abs(x - s.b[0]), Math.abs(y - s.a[1]), Math.abs(y - s.b[1])]; let k = 0; for (let i = 1; i < 4; i++) if (e[i] < e[k]) k = i; P.push(x, y, k);
  };
  const o = [v.p[0], v.p[1], v.p[2] + 0.07]; for (let i = 0; i < 240; i++) { const a = (i + Math.random()) / 240 * 2 * Math.PI, d = [Math.cos(a), Math.sin(a), 0], t = world.ray(...o, ...d, 6); if (t < 6) put(o, d, t); }
  const c = sim.camPose(v.q, v.p), C = sim.cam; for (let j = 0; j < 18; j++) for (let i = 0; i < 28; i++) { const a = (2 * (i + Math.random()) / 28 - 1) * C.tu, b = (2 * (j + Math.random()) / 18 - 1) * C.tv, n = Math.hypot(1, a, b), d = [0, 1, 2].map((k) => (c.f[k] + a * c.l[k] + b * c.u[k]) / n), t = world.ray(...c.o, ...d, 4); if (t < 4) put(c.o, d, t); }
}
function post(full) {
  const b = sim.brain, v = sim.veh, e = sim.ekf, S = sim.slam, on = running && !ended, m = { type: 'frame', t: sim.t, flight: b.flightTime(sim.t), state: sim.crashed ? 'CRASH' : b.state, running, over: !!ended, speed: real,
    p: [...v.p], q: [...v.q], v: [...v.v], est: [...S.toArena(e.p[0], e.p[1]), e.p[2], e.yaw() + S.g.th], ins: sim.ins ? [sim.ins.p[0] - OX, sim.ins.p[1] - OY] : null, motors: b.motors, thr: [...v.thr], power: v.power, battery: b.battery, err: sim.err, insErr: sim.insErr ?? 0, clear: sim.clear ?? null, tracked: sim.stats.tracked, link: b.linkLost == null, seen: b.seenFrac, abort: b.aborted };
  if (b.path && ['EXPLORE', 'RETURN'].includes(b.state)) { m.path = []; for (let s = b.path.s; s < b.path.L; s += 0.15) m.path.push(S.toArena(...b.path.at(s).p)); m.path.push(S.toArena(...b.path.at(b.path.L).p)); } m.goal = b.goal?.cell ?? null;
  m.tags = b.tags().map((t) => { const [x, y] = S.toArena(t.x, t.y); return { n: t.n, x, y, cell: t.cell, name: b.name(t.cell) }; }); m.maybe = b.tracks.filter((k) => !k.ok && k.hits > 1 && sim.t - k.seen < 2).map((k) => S.toArena(k.x, k.y));
  m.log = b.log.slice(logged); logged = b.log.length; m.boxes = sim.boxes; m.depth = sim.depthImg.slice();
  if (sim.last !== lidarSent && sim.last) { lidarSent = sim.last; m.scan = sim.last.map((q) => S.toArena(q[2], q[3])); }
  if (full || sim.t - gridSent > 0.6 || ended) { gridSent = sim.t; m.grid = b.grid; m.done = b.done; m.score = score(sim); }
  const P = [], seen = new Set(); if (on) paint(P, seen); m.paint = new Float32Array(P); m.seenShapes = [...seen];
  postMessage(m, [m.paint.buffer, m.depth.buffer]);
}
function loop() {
  const now = performance.now(), dt = Math.min(0.1, (now - last) / 1000); last = now; if (!sim || !running) return; acc = Math.min(acc + dt * speed, 0.25 * speed); const t0 = sim.t; let n = 0;
  while (acc >= 0.005) {
    if (ended) { if (sim.t > ended + 2.5) { running = false; break; } sim.veh.cmd = [0, 0, 0, 0]; sim.veh.step(0.0025, world); sim.veh.step(0.0025, world); sim.t += 0.005; } // let it settle on the ground
    else { sim.step(); if (sim.over) { ended = sim.t; sim.brain.motors = false; if (sim.crashed) sim.brain.tEnd = sim.t; } }
    acc -= 0.005; if (++n % 4 === 0 && performance.now() - now > 22) { acc = 0; break; }
  }
  real += ((sim.t - t0) / Math.max(dt, 0.001) - real) * 0.1; if (now - lastPost > 30 || !running) { lastPost = now; post(!running); }
}
setInterval(loop, 12);
onmessage = async ({ data: d }) => {
  await refReady; const b = sim?.brain;
  if (d.cmd === 'load') load(d.seed); else if (!sim) return;
  else if (d.cmd === 'start') { if (!ended) { running = true; last = performance.now(); } } else if (d.cmd === 'pause') { running = false; post(); }
  else if (d.cmd === 'speed') speed = d.v; else if (running && !ended) { if (d.cmd === 'recall') b.recall(sim.t); if (d.cmd === 'abort') b.abort(sim.t); if (d.cmd === 'stop') b.emergencyStop(sim.t); if (d.cmd === 'link') b.link(sim.t, d.up); }
};

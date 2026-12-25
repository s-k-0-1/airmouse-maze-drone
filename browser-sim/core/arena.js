// AirMouse arena: up to 15 x 15 cells of 1 m, walls on grid lines, 8 ft high, one entry/exit, launch pad outside.
import { Rng } from './math.js';
import { World } from './world.js';
export const N = 15, OX = 2, OY = 3, WALL_T = 0.05, WALL_H = 2.44, PAD = 0.61;
export function randomMaze(seed) {
  const r = new Rng(seed * 2654435 + 11);
  const h = Array.from({ length: N + 1 }, () => Array(N).fill(1)), v = Array.from({ length: N }, () => Array(N + 1).fill(1));
  const open = (a, b, c, d) => { if (a === c) v[a][Math.max(b, d)] = 0; else h[Math.max(a, c)][b] = 0; };
  const seen = new Set([0]), st = [[0, 0]];
  while (st.length) {
    const [a, b] = st[st.length - 1], n = [[a + 1, b], [a - 1, b], [a, b + 1], [a, b - 1]].filter(([x, y]) => x >= 0 && y >= 0 && x < N && y < N && !seen.has(x * N + y));
    if (!n.length) { st.pop(); continue; }
    const [c, d] = r.pick(n); open(a, b, c, d); seen.add(c * N + d); st.push([c, d]);
  }
  for (let i = 0; i < 45; i++) { const a = r.int(0, N - 2), b = r.int(0, N - 2); if (r.next() < 0.5) open(a, b, a + 1, b); else open(a, b, a, b + 1); }
  const rooms = [];
  for (let k = 0; k < 400 && rooms.length < 6; k++) {
    const a = r.int(1, N - 2), b = r.int(0, N - 2); if (rooms.some(([x, y]) => Math.abs(x - a) < 3 && Math.abs(y - b) < 3)) continue;
    rooms.push([a, b]); h[a + 1][b] = h[a + 1][b + 1] = v[a][b + 1] = v[a + 1][b + 1] = 0;
  }
  h[0][0] = 0;
  const count = r.int(4, 6);
  const spot = () => r.int(0, 1) + r.range(0.3, 0.7); // body centre clearly inside one square, as the reference drawing shows
  return { h, v, survivors: rooms.slice(0, count).map(([a, b]) => [b + spot(), a + spot()]) };
}
export function parseMaze(j) { return { h: j.h.map((s) => [...s].map(Number)), v: j.v.map((s) => [...s].map(Number)), survivors: j.survivors }; }
export function buildArena(maze, seed) {
  const w = new World('arena', seed, N + 4, N + 5, WALL_H), r = new Rng(seed * 97 + 3), T = WALL_T / 2;
  w.maze = maze; w.box(0, 0, -0.1, w.w, w.d, 0, 'floor'); const walls = [];
  for (let a = 0; a <= N; a++) for (let b = 0; b < N; b++) if (maze.h[a][b]) walls.push([OX + b - T, OY + a - T, OX + b + 1 + T, OY + a + T]);
  for (let a = 0; a < N; a++) for (let b = 0; b <= N; b++) if (maze.v[a][b]) walls.push([OX + b - T, OY + a - T, OX + b + T, OY + a + 1 + T]);
  for (const q of walls) w.box(q[0], q[1], 0, q[2], q[3], WALL_H, 'wall');
  const clear = (R) => !walls.some((q) => R[0] < q[2] + 0.02 && R[2] > q[0] - 0.02 && R[1] < q[3] + 0.02 && R[3] > q[1] - 0.02);
  w.survivors = maze.survivors.map(([cx, cy], id) => {
    let x = OX + cx, y = OY + cy; const ex = { person: id + 1 };
    // keep the torso off the wall panels
    for (let k = 0; k < 60 && !clear([x - 0.26, y - 0.26, x + 0.26, y + 0.26]); k++) { x = OX + cx + r.range(-0.3, 0.3); y = OY + cy + r.range(-0.3, 0.3); }
    const dirs = [[1, 0], [-1, 0], [0, 1], [0, -1]].filter(([a, b]) => clear([Math.min(x - 0.2, x + a * 1.1 - 0.2, x - a * 0.5 - 0.15), Math.min(y - 0.2, y + b * 1.1 - 0.2, y - b * 0.5 - 0.15), Math.max(x + 0.2, x + a * 1.1 + 0.2, x - a * 0.5 + 0.15), Math.max(y + 0.2, y + b * 1.1 + 0.2, y - b * 0.5 + 0.15)]));
    const B = (u0, v0, u1, v1, z0, z1, mat, d, part) => { const P = (u, q) => [x + u * d[0] - q * d[1], y + u * d[1] + q * d[0]], a = P(u0, v0), b = P(u1, v1); w.box(a[0], a[1], z0, b[0], b[1], z1, mat, { ...ex, part }); };
    const lying = dirs.length && r.next() < 0.7, d = dirs.length ? r.pick(dirs) : [1, 0];
    if (lying) { B(-0.25, -0.2, 0.25, 0.2, 0, 0.22, 'cloth', d, 'torso'); B(-0.48, -0.09, -0.27, 0.09, 0, 0.2, 'skin', d); B(0.25, -0.18, 1.05, -0.03, 0, 0.15, 'trousers', d); B(0.25, 0.03, 1.05, 0.18, 0, 0.15, 'trousers', d); }
    else { B(-0.13, -0.2, 0.13, 0.2, 0, 0.58, 'cloth', d, 'torso'); B(-0.1, -0.09, 0.1, 0.09, 0.6, 0.83, 'skin', d); B(0.13, -0.18, 0.24, 0.18, 0, 0.42, 'trousers', d); }
    return { id: id + 1, x, y, cell: [Math.floor(x - OX), Math.floor(y - OY)], pose: lying ? 'lying' : 'sitting' };
  });
  for (let i = 0; i < 14; i++) { // low debris and look-alike clutter on the floor
    const x = OX + r.range(0.2, N - 0.2), y = OY + r.range(1.2, N - 0.2), a = r.range(0.12, 0.3), b = r.range(0.12, 0.3), R = [x - a, y - b, x + a, y + b];
    if (!clear(R) || w.survivors.some((s) => Math.hypot(s.x - x, s.y - y) < 1.4)) continue;
    w.box(...R.slice(0, 2), 0, R[2], R[3], r.range(0.08, 0.5), r.pick(['rubble', 'rubble', 'bag', 'carton']), { clutter: 1 });
  }
  w.pad = [OX + 0.5, OY - 0.5]; w.start = [w.pad[0], w.pad[1], 0.09];
  return w.finish();
}
export function makeArena(seed, ref) { return buildArena(seed === 0 && ref ? parseMaze(ref) : randomMaze(seed), seed + 1); }

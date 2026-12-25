"""Fly the same figure on real ArduPilot with a given set of gains and measure it against the truth.
python3 tools/tune.py <instance> <label> NAME=VALUE ..."""
import json
import math
import os
import struct
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).parents[1]))
_d = Path(f'/tmp/airmouse{sys.argv[1] if len(sys.argv) > 1 else 0}')
_d.mkdir(exist_ok=True)
(_d / 'clock').write_bytes(struct.pack('<d', 1000.0))
os.environ['AIRMOUSE_CLOCK'] = str(_d / 'clock')
from airmouse import clock  # noqa: E402
from airmouse.lidar import Lidar  # noqa: E402
from airmouse.app import Shape  # noqa: E402
from airmouse.link import GUIDED, LAND, Link, wrap  # noqa: E402
from airmouse.nav import Nav, warm_up  # noqa: E402
from sim.proc import ROOT, Rig  # noqa: E402

LEGS, TURN = [(2.5, 2.0), (3.7, 2.0), (3.7, 3.0), (1.3, 3.0), (1.3, 1.0), (2.5, 1.0)], 1.7
k, label, sets = int(sys.argv[1]), sys.argv[2], [a.split('=') for a in sys.argv[3:]]
cfg = yaml.safe_load(open(ROOT / 'config/drone.yaml'))
cfg['mission'].update({a: float(b) for a, b in sets if a.islower()})
warm_up()
extra = Path(f'/tmp/tune{k}.parm')
extra.write_text(''.join(f'{a},{b}\n' for a, b in sets if a.isupper()))
rig = Rig('gym', k, params=[extra], speed=2)
link = Link(rig.url, log=lambda s: None)
try:
    nav = Nav(link, cfg)
    fixes, send = [], link.vision

    def spy(ts, x, y, z, *a):
        p = link.pos.at(ts) or (0,) * 7
        fixes.append((ts, clock.now(), x, y, *p[:2]))
        send(ts, x, y, z, *a)
    link.vision = spy
    lid = Lidar(str(rig.out / 'lidar'), nav.on_scan)
    lid.start()
    t0 = clock.now()
    while not link.armed:
        rig.drain()
        clock.sleep(0.5)
        if rig.fc.poll() is not None or clock.now() - t0 > 45:
            raise SystemExit(f'{label}: did not arm {[t for _, t in link.texts][-3:]}')
        if link.ok:
            link.origin()
            link.command(401)
            p = link.now()[0]
            if nav.aligned and p and clock.now() - t0 > 15 and math.hypot(p[0] - nav.pose0[0], p[1] - nav.pose0[1]) < 0.05:
                link.set_mode(GUIDED)
                link.arm()
    ta = clock.now() - t0
    link.takeoff(1.15)
    clock.sleep(4.5)
    T0, ref, hard = clock.now(), [], None
    while (t := clock.now() - T0) < 36:
        if t < 3:
            p, v, a = (0.5, -0.5), (0, 0), (0, 0)
        elif t < 7:
            f = (t - 3) / 4
            s, d = f * f * (3 - 2 * f), 6 * f * (1 - f) / 4
            p, v, a = (0.5, -0.5 + 2.5 * s), (0, 2.5 * d), (0, 0)
        elif t < 10:
            f = (t - 7) / 3
            s, d = f * f * (3 - 2 * f), 6 * f * (1 - f) / 3
            p, v, a = (0.5 + 2 * s, 2.0), (2 * d, 0), (0, 0)
        elif t < 16:
            p, v, a = (2.5, 2.0), (0, 0), (0, 0)
        else:  # like a mission: stop-and-go legs, corners and full-speed turns, through the same motion filter
            if hard is None:
                hard, s, v0, leg, yaw = Shape(), 0.0, 0.0, 0, math.pi / 2
            A, B = LEGS[leg % len(LEGS)], LEGS[(leg + 1) % len(LEGS)]
            n = math.dist(A, B)
            v0 = min(v0 + 1.0 * 0.02, 1.0, math.sqrt(2 * 1.0 * max(n - s, 0)) + 0.02)
            s = min(n, s + v0 * 0.02)
            u = ((B[0] - A[0]) / n, (B[1] - A[1]) / n)
            want = math.atan2(u[1], u[0]) + (0.9 if leg % 3 == 0 else -1.2 if leg % 3 == 1 else 0)
            turn = min(max(wrap(want - yaw), -TURN * 0.02), TURN * 0.02)
            yaw = wrap(yaw + turn)
            p, v, a = hard.step((A[0] + u[0] * s, A[1] + u[1] * s), (u[0] * v0, u[1] * v0), 0.02)
            p, v, a = tuple(p), tuple(v), tuple(a)
            if s >= n:
                s, v0, leg = 0.0, 0.0, leg + 1
        link.setpoint((*p, 1.15), (*v, 0), (*a, 0), yaw if hard else math.pi / 2, 0.8 * turn / 0.02 if hard else 0)
        n = link.now()
        ref.append((clock.now(), *p, *n[0][:3], n[1][3], t, n[0][4], n[0][5], *v))
        clock.sleep(0.02)
    link.set_mode(LAND)
    R = np.array(ref)
    T = np.array([(d['wall'], *d['p'], *d['rate'], *d['thr'], *d['v']) for d in map(json.loads, open(rig.out / 'truth.jsonl').read().split('\n')[:-1]) if R[0, 0] < d['wall'] < R[-1, 0]])
    np.savez(f'/tmp/tune_{label}.npz', R=R, T=T, F=np.array(fixes))
    I = lambda c: np.interp(T[:, 0], R[:, 0], R[:, c])
    t = I(7)
    E = np.hypot(T[:, 1] - I(1), T[:, 2] - I(2))
    est = np.hypot(T[:, 1] - I(3), T[:, 2] - I(4))
    h, m = (t > 11) & (t < 16), t > 17
    dv = np.hypot(T[:, 11] - I(10), T[:, 12] - I(11))
    lean = np.array([math.degrees(math.acos(min(1, 1 - 2 * (q[1] ** 2 + q[2] ** 2)))) for q in (d['q'] for d in map(json.loads, open(rig.out / 'truth.jsonl').read().split('\n')[:-1]) if R[0, 0] < d['wall'] < R[-1, 0])])
    print(f'{label:12s} SWING speed error p95 {np.percentile(dv[m], 95):.2f} max {dv[m].max():.2f} m/s | leaning over 16 deg {100 * (lean[m] > 16).mean():.0f}% of the time')
    print(f'{label:12s} armed {ta:.0f}s hover: err med {np.median(E[h]) * 100:4.1f} max {E[h].max() * 100:4.1f} cm | moving: err med {np.median(E[m]) * 100:4.1f} p95 {np.percentile(E[m], 95) * 100:4.1f} max {E[m].max() * 100:4.1f} cm | '
          f'position error med {np.median(est[m]) * 100:.1f} max {est.max() * 100:.1f} cm | height {np.abs(T[m, 3] - 1.15).max() * 100:4.1f} cm | rate rms hover {np.sqrt((T[h, 4:6] ** 2).mean()):.2f} moving {np.sqrt((T[m, 4:6] ** 2).mean()):.2f} rad/s, vmax {np.hypot(T[:, 11], T[:, 12]).max():.2f} missed {nav.slam.fails}', flush=True)
finally:
    link.close()
    rig.stop()

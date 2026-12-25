"""Whole missions in seconds: same navigation code, but a perfect controller instead of ArduPilot. For finding bugs, not for proof.
python3 -m sim.quick <maze> ..."""
import json
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

from airmouse import app as A
from airmouse.brain import Brain
from airmouse.link import Series, wrap
from airmouse.nav import Nav, warm_up

from .proc import ROOT
from .server import DH, DW, Camera
from .world import NS, World, clearance, scan_ray, seed_rng


def run(maze, limit=1800, slips=(), **mission):
    """slips: (second, x, y): the position estimate suddenly jumps by that much."""
    cfg = yaml.safe_load(open(ROOT / 'config/drone.yaml'))
    cfg['mission'].update(mission)
    w, rng, s = World(maze), np.random.default_rng(int(maze) + 9), np.zeros(NS)
    seed_rng(int(maze))
    p, yaw, v, bias = np.array([w.pad[0] + rng.normal() * 0.015, w.pad[1] + rng.normal() * 0.015, 0.09]), math.pi / 2 + rng.normal() * 0.02, np.zeros(2), np.zeros(2)
    est = np.array([0.5, -0.5])
    link = SimpleNamespace(pos=Series(), att=Series(), armed=False, vision=None, on_range=None)
    fix = []
    link.vision = lambda t, x, y, z, r, pi, h, e, zok=True: fix.append((x, y, h, e))
    nav = Nav(link, cfg, lambda *a: None)
    log = []
    b = Brain(nav.slam, cfg, log.append)
    cam = Camera('/dev/null', cfg['camera'])
    app = SimpleNamespace(carry=False, gate=True, nav=nav, link=link, cfg=cfg, brain=b, pitch=math.radians(cfg['camera']['pitch_deg']), off=cfg['camera']['offset'], view=None)
    t, k, scan, ang, eyaw, gap, wall = 100.0, 0, [], 0.0, math.pi / 2, 9.0, time.time()
    dt, errs, shape, off = 0.02, [], A.Shape(), []
    while t < 100 + limit and b.state != 'DONE':
        t, k = t + dt, k + 1
        if slips and b.t0 and t - b.t0 > slips[0][0]:
            est, slips = est + np.array(slips[0][1:]), slips[1:]
        if b.state in ('EXPLORE', 'RETURN'):
            P, V, acc = shape.step((b.ref[0] + b.push[0], b.ref[1] + b.push[1]), b.vel, dt, b.acc)  # the same motion filter as in flight
            off.append(math.hypot(shape.P[0] - b.ref[0] - b.push[0], shape.P[1] - b.ref[1] - b.push[1]))
            acc = np.clip((np.array(P) - est) * 9 + (np.array(V) - v) * 5 + np.array(acc), -3, 3) + rng.normal(size=2) * 0.8
            v = v + acc * dt
        elif b.state == 'LAND':
            v, p[2] = v * 0.9, p[2] - 0.3 * dt
            if p[2] < 0.1:
                b.state, b.t_end = 'DONE', t
        elif b.state == 'TAKEOFF':
            p[2] = min(1.15, p[2] + 0.6 * dt)
        p[:2] += v * dt
        est = est + v * dt + rng.normal(size=2) * 0.004 * math.sqrt(dt)
        d = min(max(wrap(b.yaw - eyaw), -1.7 * dt), 1.7 * dt) if link.armed else 0.0
        yaw, eyaw = yaw + d, eyaw + d
        s[:3], s[6], s[9] = p, math.cos(yaw / 2), math.sin(yaw / 2)
        link.pos.add(t, (*est, p[2], 0.0, *v, 0.0)), link.att.add(t, (0.0, 0.0, 0.0, wrap(eyaw)))
        nav.height.z = p[2]
        for _ in range(40):
            ang += 360 * 5.5 / 2000
            if ang >= 360:
                ang -= 360
                nav.on_scan(scan)
                scan = []
                if fix:
                    x, y, h, e = fix[-1]
                    fix.clear()
                    if link.armed:
                        q, P = est + 0.0, 0.7 if e < 0.2 else 0.1
                        est, eyaw = est + P * (np.array([x, y]) - q), wrap(eyaw + 0.7 * wrap(h - eyaw))
                    else:
                        est, eyaw = np.array([x, y]), h
            q = scan_ray(w.B, w.cs, w.ci, s, np.array([0, 0, 0.07]), ang, 13.0)
            scan.append((t, ang, q + rng.normal() * (0.008 + 0.005 * q) if 0.15 < q < 12 else 0.0))
        if k % 5 == 0:
            cam.shoot(s, w, t, rng)
            _, _, D, dets = cam.q.popleft()
            A.App.look(app, t, D, dets)
        nav.ref = b.ref
        b.pose, b.gap, b.push = (*est, p[2], wrap(eyaw), *v), nav.gap, nav.push
        if b.state == 'WAIT' and nav.slam.sn >= 5:
            link.armed = True
            b.begin(t)
        elif b.state != 'WAIT':
            if k % 3 == 0:
                b.dt = 0.06
                b.think(t)
            b.track(t, dt)
            gap = min(gap, clearance(w.B, w.cs, w.ci, p[0], p[1], 0.9, 1.4))
            errs.append(math.hypot(*(est - p[:2])))
    b.refresh()
    h, V = b.grid
    ok = (h[:-1] == w.h[:-1]) & (h[1:] == w.h[1:]) & (V[:, :-1] == w.v[:, :-1]) & (V[:, 1:] == w.v[:, 1:])
    left, wrong = [q['cell'] for q in w.survivors], 0
    for g in b.tags():
        if list(g['cell']) in left:
            left.remove(list(g['cell']))
        else:
            wrong += 1
    return {'maze': maze, 'state': b.state, 'cells': int(ok.sum()), 'missed': len(left), 'placed': len(w.survivors), 'wrong': wrong, 'time': round(b.flight_time(t)), 'closest': round(gap, 2), 'err_cm': round(float(np.median(errs)) * 100, 1), 'err_max_cm': round(max(errs) * 100, 1),
            'pad_cm': round(float(np.abs(p[:2] - w.pad).max()) * 100, 1), 'fails': nav.slam.fails, 'searched': f'{b.searched}/{b.pictures}', 'repairs': nav.slam.repairs, 'late_err_cm': round(float(np.percentile(errs[-3000:], 95)) * 100, 1), 'filter_cm': round(max(off) * 100, 1), 'wall_s': round(time.time() - wall), 'end': log[-1][:80]}


if __name__ == '__main__':
    warm_up()
    for m in sys.argv[1:]:
        print(json.dumps(run(m)), flush=True)

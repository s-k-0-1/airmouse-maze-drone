"""First contact: start everything, align on the pad, take off, hover, fly small steps, land. No mission logic."""
import json
import math
import os
import struct
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).parents[1]))
_d = Path(f'/tmp/airmouse{sys.argv[1] if len(sys.argv) > 1 else 0}')
_d.mkdir(exist_ok=True)
(_d / 'clock').write_bytes(struct.pack('<d', 1000.0))
os.environ['AIRMOUSE_CLOCK'] = str(_d / 'clock')
from airmouse import clock  # noqa: E402
from airmouse.lidar import Lidar  # noqa: E402
from airmouse.link import GUIDED, LAND, Link  # noqa: E402
from airmouse.nav import Nav, warm_up  # noqa: E402
from sim.proc import ROOT, Rig  # noqa: E402

k = int(sys.argv[1]) if len(sys.argv) > 1 else 0
cfg = yaml.safe_load(open(ROOT / 'config/drone.yaml'))
warm_up()
rig = Rig(0, k)
link = None
try:
    link = Link(rig.url)
    nav = Nav(link, cfg)
    lid = Lidar(str(rig.out / 'lidar'), nav.on_scan)
    lid.start()
    t0 = clock.now()

    def truth():
        return json.loads(open(rig.out / 'truth.jsonl').read().strip().split('\n')[-1])

    def show(tag):
        p, a = link.now()
        T = truth()
        q = T['q']
        ty = math.degrees(math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))) - 90
        print(f'{clock.now() - t0:5.1f} {tag:9s} est', [round(x, 2) for x in p[:3]] if p else None, 'true', [round(x, 2) for x in T['p']], 'z', None if nav.height.z is None else round(nav.height.z, 2), 'yaw', a and round(math.degrees(a[3]) - 90, 1), round(ty, 1), 'thr', T['thr'],
              'scans', nav.scans, nav.good, nav.slam.why, f'jump {nav.jump:.3f} ekf {link.ekf} lag {T["lag"]}', flush=True)

    while clock.now() - t0 < 25:
        rig.drain()
        if rig.fc.poll() is not None:
            raise SystemExit('firmware stopped')
        clock.sleep(1)
        if link.ok:
            link.origin()
            link.command(401)  # run the arming checks early
        if int(clock.now() - t0) % 4 == 0:
            show('pad')
        p, _ = link.now()
        if nav.aligned and p and math.hypot(p[0] - nav.pose0[0], p[1] - nav.pose0[1]) < 0.05 and clock.now() - t0 > 9:
            break
    link.set_mode(GUIDED)
    clock.sleep(0.5)
    for _ in range(20):
        link.arm()
        clock.sleep(1)
        rig.drain()
        if link.armed:
            break
    else:
        raise SystemExit('would not arm')
    print('mode', link.mode, 'armed', link.armed, link.acks)
    link.takeoff(1.15)
    for _ in range(6):
        clock.sleep(1)
        show('up')
    x0, y0 = 0.5, -0.5
    for n, (dx, dy) in enumerate([(0, 0), (0, 0.5), (0, 0), (0.0, 0.0)]):
        for i in range(100):
            link.setpoint((x0 + dx, y0 + dy, 1.15), (0, 0, 0), (0, 0, 0), math.pi / 2 + (0.5 if n == 2 else 0), 0)
            clock.sleep(0.02)
            if i % 50 == 49:
                show(f'step {n}')
    link.set_mode(LAND)
    for _ in range(8):
        clock.sleep(1)
        show('land')
        if not link.armed:
            break
finally:
    if link:
        link.close()
    rig.stop()

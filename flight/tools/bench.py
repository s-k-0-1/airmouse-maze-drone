"""Checks every part on the real drone. PROPELLERS OFF. Never arms, never spins a motor.
python3 tools/bench.py [seconds]"""
import math
import sys
import time
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).parents[1]))
from airmouse import clock  # noqa: E402
from airmouse.app import ROOT  # noqa: E402
from airmouse.brain import Brain  # noqa: E402
from airmouse.camera import D455, SimCamera  # noqa: E402
from airmouse.lidar import Lidar  # noqa: E402
from airmouse.link import Link  # noqa: E402
from airmouse.nav import Nav, warm_up  # noqa: E402


def main(cfg, secs=40):
    warm_up()
    L, scans, frames, took, flow = Link(cfg['link']['fc'], cfg['link']['baud'], lambda s: print('  ', s)), [], [], [], []
    last_scan = []
    nav = Nav(L, cfg)

    def on_scan(s):
        t = time.perf_counter()
        nav.on_scan(s)
        last_scan[:] = [s]
        took.append((time.perf_counter() - t) * 1000)
        scans.append((len(s), sum(1 for q in s if q[2] > 0), clock.now() - s[-1][0]))
    lid = Lidar(cfg['ports']['lidar'], on_scan)
    cam_name = str(cfg['ports']['camera'])
    on_frame = lambda t, D, d: frames.append((clock.now(), clock.now() - t, float((D > 0).mean()), len(d or [])))
    cam = D455(cfg['camera'], on_frame) if cam_name == 'd455' else SimCamera(cam_name.split(':', 1)[1], on_frame)
    old = L._handle

    def spy(m, now):
        if m.get_type() == 'OPTICAL_FLOW':
            flow.append((m.quality, m.flow_comp_m_x, m.flow_comp_m_y))
        old(m, now)
    L._handle = spy
    lid.start(), cam.start()
    print(f'Listening for {secs} s. Put the drone 0.5 m in front of the maze wall, or in the pad position.')
    t0 = clock.now()
    while clock.now() - t0 < secs:
        clock.sleep(1)
        if L.ok and int(clock.now() - t0) % 4 == 0:
            L.origin()
    b, ok = Brain(nav.slam, cfg, lambda s: None), []

    def test(name, good, text):
        ok.append(bool(good))
        print(('PASS  ' if good else 'FAIL  ') + f'{name}: {text}')
    print()
    test('Flight controller', L.ok, f'{L.volts:.1f} V, motors {"ON" if L.armed else "off"}' if L.beat else 'no answer: check TX/RX crossed, SERIAL7 settings, baud')
    test('Range sensor (MTF-01)', L.rng is not None and clock.now() - L.last.get('DISTANCE_SENSOR', 0) < 1, f'{L.rng} m')
    test('Optical flow (MTF-01)', len(flow) > 5, f'{len(flow)} messages, quality {np.mean([f[0] for f in flow[-20:]]) if flow else 0:.0f}')
    if scans:
        n, good, lag = np.mean(scans[2:] or scans, 0)
        test('RPLIDAR A1', 4.5 < lid.hz < 8 and good > 100, f'{lid.hz:.1f} turns/s, {n:.0f} points per turn, {good:.0f} valid, model {lid.info[0] if lid.info else "?"}')
        s = min((q for q in last_scan[0] if q[2] > 0.15), key=lambda q: q[2])
        print(f'      closest thing: {s[2]:.2f} m at {s[1]:.0f} deg clockwise from the front (hold a board in front: this must read about 0; otherwise change lidar.yaw_deg)')
        test('Laser processing time', np.percentile(took, 95) < 80, f'typical {np.median(took):.0f} ms, slow {np.percentile(took, 95):.0f} ms')
    else:
        test('RPLIDAR A1', False, f'no scans, {lid.errors} errors')
    if len(frames) > 5:
        f = np.array(frames[3:])
        test('Camera and person detector', len(f) / (f[-1, 0] - f[0, 0]) > 4, f'{(len(f) - 1) / (f[-1, 0] - f[0, 0]):.1f} pictures/s, delay {f[:, 1].mean() * 1000:.0f} ms, depth in {f[:, 2].mean() * 100:.0f}% of the picture, people seen now: {int(f[-1, 3])}')
    else:
        test('Camera and person detector', False, f'{len(frames)} pictures')
    test('Lines up with the maze wall', nav.aligned, f'x {nav.pose0[0]:.2f} y {nav.pose0[1]:.2f} heading {math.degrees(nav.pose0[2]) - 90:+.1f} deg' if nav.aligned else nav.slam.why or 'no scans')
    p = L.now()[0]
    d = math.hypot(p[0] - nav.pose0[0], p[1] - nav.pose0[1]) if p else 9
    test('Controller uses the laser position', nav.aligned and d < 0.07, f'difference {d * 100:.0f} cm')
    b.t0, b.state, b.ref = 0.0, 'EXPLORE', [nav.pose0[0], nav.pose0[1], 1.15]
    q = []
    for _ in range(5):
        t = time.perf_counter()
        b.refresh(), b.choose()
        q.append((time.perf_counter() - t) * 1000)
    test('Planning time', max(q[1:]) < 200, f'{np.median(q):.0f} ms')
    L.close()
    lid.running = cam.running = False
    print('\nALL PASSED' if all(ok) else f'\n{ok.count(False)} FAILED: do not fly')
    return all(ok)


if __name__ == '__main__':
    sys.exit(0 if main(yaml.safe_load(open(ROOT / 'config/drone.yaml')), int(sys.argv[1]) if len(sys.argv) > 1 else 40) else 1)

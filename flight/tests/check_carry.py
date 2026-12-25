"""python3 -m tests.check_carry <instance> [degrees] : the carry test on real ArduPilot with a simulated person walking the drone through maze 317.
degrees: the MTF-01 is mounted turned by this much; the program must notice."""
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

from sim.proc import ROOT, Rig
from sim.world import World


def walk(w, steps):
    """A walk through open cells, going back at dead ends."""
    seen, way, out = {(0, 0)}, [(0, 0)], [(0, 0)]
    while way and len(out) < steps:
        x, y = way[-1]
        for nx, ny, wall in ((x, y + 1, w.h[y + 1, x]), (x + 1, y, w.v[y, x + 1]), (x, y - 1, w.h[y, x]), (x - 1, y, w.v[y, x])):
            if 0 <= nx < 15 and 0 <= ny < 15 and not wall and (nx, ny) not in seen:
                seen.add((nx, ny)), way.append((nx, ny)), out.append((nx, ny))
                break
        else:
            way.pop()
            if way:
                out.append(way[-1])
    return out


if __name__ == '__main__':
    k, turn = int(sys.argv[1]), float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    w, rig = World('317'), Rig('317', k, speed=2)
    out = rig.out
    sets = [f'link.fc={rig.url}', f'ports.lidar={out}/lidar', f'ports.camera=sim:{out}/camera', f'gcs.port={8080 + k}']
    app = subprocess.Popen([sys.executable, '-u', '-m', 'airmouse.app', '--carry', '--out', str(out), '--set', *sets], cwd=ROOT, env=dict(os.environ, NUMBA_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', AIRMOUSE_CLOCK=str(out / 'clock')), stdout=open(out / 'app.out', 'w'), stderr=subprocess.STDOUT)
    stop = []
    threading.Thread(target=lambda: [(rig.drain(), time.sleep(0.2)) for _ in iter(lambda: bool(stop), True)], daemon=True).start()
    T = lambda: json.loads((out / 'truth.jsonl').read_bytes()[-1500:].split(b'\n')[-2])
    try:
        time.sleep(11)
        if turn:
            rig.fault(json.dumps({'flow_turn': turn}))
        rig.fault(json.dumps({'carry': [[0.5, -0.5, 1.1]] + [[a + 0.5, b + 0.5, 1.1] for a, b in walk(w, 34)]}))
        t0 = T()['t']
        while T()['t'] - t0 < 75:
            time.sleep(0.3)
        p = T()['p']
    finally:
        app.send_signal(signal.SIGINT)
        app.wait(20)
        stop.append(1)
        rig.stop()
    log = (out / 'app.log').read_text().split('\n')
    print('\n'.join(q for q in log if 'PASS' in q or 'FAIL' in q or 'map:' in q or 'ERROR' in q or 'marked' in q or 'confirmed' in q)[-900:])
    F = [json.loads(q) for q in (out / 'carry.jsonl').read_text().split('\n')[:-1]] if (out / 'carry.jsonl').exists() else []
    print('\n'.join(str(q) for q in F[:: max(1, len(F) // 12)]))
    r = json.loads((out / 'result.json').read_text())
    h, v = np.array(r['h']), np.array(r['v'])
    known = (h >= 0).sum() + (v >= 0).sum()
    bad = ((h >= 0) & (h != w.h)).sum() + ((v >= 0) & (v != w.v)).sum()
    true = [q['cell'] for q in w.survivors]
    print('wrong walls:', [('across y, line %d cell %d' % tuple(q)) for q in np.argwhere((h >= 0) & (h != w.h))], [('across x, cell %d line %d' % tuple(q)) for q in np.argwhere((v >= 0) & (v != w.v))])
    print(f"walls judged {known}, wrong {bad} | people marked {len(r['tags'])}, of these wrong {sum(list(q['cell']) not in true for q in r['tags'])} | position error at the end {100 * np.hypot(r['home'][0] - p[0], r['home'][1] - p[1]):.1f} cm")

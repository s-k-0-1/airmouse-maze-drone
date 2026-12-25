"""Full missions on real ArduPilot firmware, scored against the truth by rulebook 2.2.
python3 -m sim.fly <maze> [instance] [--fault name@seconds] [--set mission.speed=1.2 ...]"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np
import yaml

from .proc import ROOT, Rig


def score(maze, out):
    w, T = json.loads((ROOT / f'sim/mazes/{maze}.json').read_text()), [json.loads(s) for s in (out / 'truth.jsonl').read_text().split('\n')[:-1]]
    r = json.loads((out / 'result.json').read_text()) if (out / 'result.json').exists() else None
    e = T[-1]
    s = {'maze': maze, 'contacts': e['contacts'], 'crash': e['crash'], 'soc': e['soc'], 'landed': e['p'][2] < 0.2, 'end': e['p'], 'lag': max(q['lag'] for q in T)}
    F = [json.loads(q) for q in (out / 'flight.jsonl').read_text().split('\n')[:-1]] if (out / 'flight.jsonl').exists() else []
    tw, P = np.array([q['wall'] for q in T]), np.array([q['p'] for q in T])
    if F:
        ft = np.array([q['t'] for q in F])
        er = np.hypot(*[np.interp(ft, tw, P[:, c]) - np.array([q['pose'][c] for q in F]) for c in (0, 1)])
        fly = P[:, 2] > 0.5
        s.update(err_med=round(float(np.median(er)) * 100, 1), err_max=round(float(er.max()) * 100, 1), gap=min(q['clear'] for q in T), height=[round(float(P[fly, 2].min()), 2), round(float(P[fly, 2].max()), 2)] if fly.any() else None)
    if r is None:
        return {**s, 'error': 'no result', 'total': 0}
    h, v, H, V = np.array(w['h']), np.array(w['v']), np.array(r['h']), np.array(r['v'])
    ok = (H[:-1] == h[:-1]) & (H[1:] == h[1:]) & (V[:, :-1] == v[:, :-1]) & (V[:, 1:] == v[:, 1:])
    left, found, wrong = [q['cell'] for q in w['survivors']], 0, 0
    for g in r['tags']:
        if list(g['cell']) in left:
            left.remove(list(g['cell']))
            found += 1
        else:
            wrong += 1
    out_ok = not r['aborted'] and s['landed'] and not e['crash']
    pad = max(abs(e['p'][0] - w['pad'][0]), abs(e['p'][1] - w['pad'][1]))
    n = len(w['survivors'])
    total = 40 * found + round(220 * int(ok.sum()) / 225) + 50 + (50 if out_ok else 0) + (25 if out_ok and r['time'] < 900 else 0) + (15 if out_ok and not e['contacts'] else 0) - 50 * e['crash'] - (10 if out_ok and pad > 0.305 else 0)
    return {**s, 'found': found, 'placed': n, 'wrong': wrong, 'cells': int(ok.sum()), 'time': r['time'], 'pad_cm': round(pad * 100, 1), 'aborted': r['aborted'], 'fails': r['fails'], 'scans': r['scans'], 'total': total, 'max': 360 + 40 * n, 'stats': r['stats'], 'bat': r['battery'], 'log': r['log']}


def main():
    a = argparse.ArgumentParser()
    a.add_argument('maze')
    a.add_argument('instance', nargs='?', type=int, default=0)
    a.add_argument('--fault', nargs='*', default=[])
    a.add_argument('--set', nargs='*', default=[])
    a.add_argument('--limit', type=float, default=1700)
    a.add_argument('--speed', type=float, default=1, help='faster than real time; also makes this PC look slower to the program')
    a.add_argument('--gcs', action='store_true')
    a.add_argument('--config')
    a.add_argument('--drone', nargs='*', default=[], help='name=value: the simulated drone differs from what the software was told, e.g. mass_kg=2.4')
    a.add_argument('--param', nargs='*', default=[], help='NAME=value for the flight controller')
    a.add_argument('--stop', type=float, help='seconds in the air, for short trials')
    a = a.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))  # always clean up the programs started here
    k, out = a.instance, Path(f'/tmp/airmouse{a.instance}')
    for f in ('result.json', 'flight.jsonl'):
        (out / f).unlink(missing_ok=True)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'extra.parm').write_text(''.join(q.replace('=', ',') + '\n' for q in a.param))
    if a.drone:
        cfg = yaml.safe_load(open(a.config or ROOT / 'config/drone.yaml'))
        for q in a.drone:
            n, val = q.split('=')
            if n not in cfg['airframe']:
                sys.exit(f'{n} is not in the airframe section of drone.yaml')
            cfg['airframe'][n] = [float(z) for z in val.split(',')] if ',' in val else float(val)
        a.config = str(out / 'drone.yaml')
        Path(a.config).write_text(yaml.safe_dump(cfg))
    rig = Rig(a.maze, k, config=a.config, params=[out / 'extra.parm'], speed=a.speed)
    sets = [f'link.fc={rig.url}', f'ports.lidar={out}/lidar', f'ports.camera=sim:{out}/camera', f'gcs.port={8080 + k}', 'mission.exit_when_done=true', *([] if a.gcs else ['mission.auto_start=true']), *a.set]
    env = dict(os.environ, NUMBA_NUM_THREADS='1', OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', AIRMOUSE_CLOCK=str(out / 'clock'))
    app = subprocess.Popen([sys.executable, '-u', '-m', 'airmouse.app', '--out', str(out), '--set', *sets], cwd=ROOT, env=env, stdout=open(out / 'app.out', 'w'), stderr=subprocess.STDOUT)
    t0, up, todo, down = 0.0, None, [f.split('@') for f in a.fault], None
    fresh = time.time()
    try:
        now = 0.0
        while now < a.limit:
            time.sleep(0.2 / max(1, a.speed))
            if time.time() - fresh > 60:
                print('simulation stands still')
                break
            rig.drain()
            L = (out / 'truth.jsonl').read_bytes()[-2000:].split(b'\n')
            T = json.loads(L[-2]) if len(L) > 2 else None
            if T and T['t'] > now:
                now, fresh = T['t'], time.time()
            if T and up is None and T['p'][2] > 0.5:
                up = now
            for f in list(todo):
                if up and now - up > float(f[1]):
                    todo.remove(f)
                    print(f'fault: {f[0]} at {f[1]} s', flush=True)
                    if f[0] == 'jetson':
                        app.kill()
                    elif f[0] in ('home', 'land', 'stop'):
                        urllib.request.urlopen(urllib.request.Request(f'http://127.0.0.1:{8080 + k}/?c={f[0]}', method='POST', headers={'X-Airmouse': '1', 'X-Key': ''}), timeout=3)
                    else:
                        rig.fault(f[0])
            if a.stop and up and now - up > a.stop:
                break
            if T and T['crash']:
                time.sleep(1.0)
                break
            if app.poll() is not None:
                if T and sum(T['thr']) < 0.5:
                    down = down or now
                if (down and now - down > 1.5) or not up:
                    break
            if rig.fc.poll() is not None:
                print('firmware stopped')
                break
    finally:
        app.kill() if a.stop else app.terminate()
        try:
            app.wait(5)
        except subprocess.TimeoutExpired:
            app.kill()
        rig.stop()
    s = score(a.maze, out)
    F = [json.loads(q) for q in (out / 'flight.jsonl').read_text().split('\n')[:-1]] if (out / 'flight.jsonl').exists() else []
    G = [math.dist(q['pose'][:2], q['sp']) for q in F if q['s'] in ('EXPLORE', 'RETURN')]
    if G:
        s['track'] = [round(float(np.percentile(G, q)) * 100, 1) for q in (50, 95, 100)]
    if F and (out / 'truth.jsonl').exists():  # height: what the program believed against the truth
        T = [json.loads(q) for q in (out / 'truth.jsonl').read_text().split('\n')[:-1]]
        G = [(q['t'], q['pose'][2]) for q in F if q['s'] in ('EXPLORE', 'RETURN')][30:]
        if G:
            s['z_err'] = round(100 * float(np.abs(np.interp([q[0] for q in G], [q['wall'] for q in T], [q['p'][2] for q in T]) - [q[1] for q in G]).max()), 1)
    (out / 'score.json').write_text(json.dumps(s))
    g = s.get
    print(f"maze {a.maze:>4} score {g('total')}/{g('max')} survivors {g('found')}/{g('placed')} wrong {g('wrong')} map {g('cells')}/225 time {g('time')}s contacts {g('contacts')} crash {g('crash')} pad {g('pad_cm')}cm err {g('err_med')}/{g('err_max')}cm track {g('track')}cm closest {g('gap')}m height {g('height')} zerr {g('z_err')}cm "
          f"battery {g('soc')} lost scans {g('fails')}/{g('scans')} end {[round(x, 2) for x in s['end']]} lag {g('lag')} {g('stats')} {g('error', '')} | " + ' / '.join(m for _, m in g('log', [])[-3:]), flush=True)


if __name__ == '__main__':
    main()

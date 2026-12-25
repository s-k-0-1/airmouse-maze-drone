"""The program that runs on the Jetson.  python3 -m airmouse.app --config config/drone.yaml"""
import argparse
import json
import math
import signal
import threading
import time
import traceback
from collections import deque
from pathlib import Path

import numpy as np
import yaml

from . import clock
from .brain import Brain, lying, mark
from .camera import D455, SimCamera
from .gcs import Gcs
from .lidar import Lidar
from .link import GUIDED, LAND, Link, rotation
from .nav import Nav, warm_up

ROOT = Path(__file__).parents[1]
CELL_V = [3.3, 3.6, 3.7, 3.75, 3.8, 3.85, 3.92, 4.0, 4.1, 4.2]
CELL_Q = [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.75, 0.9, 1]
FLYING = ('TAKEOFF', 'EXPLORE', 'RETURN', 'LAND')


def read_params(*files):
    out = {}
    for f in files:
        for ln in Path(f).read_text().splitlines():
            ln = ln.split('#')[0].strip()
            if ln:
                a, b = ln.replace(',', ' ').split()
                out[a] = float(b)
    return out


LOW = 3  # depth points (of 64 x 42) that make a picture worth searching for people


def sight(app, t):
    """Where the camera was and how it looked when a picture was taken."""
    c, b = app.cfg['camera'], app.brain
    p, a = (app.nav.hand if app.carry else app.link.pos).at(t), app.link.att.at(t)
    if not p or not a or b.state not in ('EXPLORE', 'RETURN', 'CARRY'):
        return None
    R = np.array(rotation(a[0], a[1], a[3]))
    cp, sp = math.cos(app.pitch), math.sin(app.pitch)
    hv = c.get('view') or (math.radians(c['hfov_deg']), math.radians(c['vfov_deg']))
    return np.array(p[:3]) + R @ np.array(app.off, float), R @ np.array([cp, 0, -sp]), R[:, 1].copy(), R @ np.array([sp, 0, cp]), math.tan(hv[0] / 2), math.tan(hv[1] / 2)


class Shape:
    """Turns the wanted path into motion the drone can really fly: position, speed and acceleration always agree."""

    def __init__(self, amax=2.5, jerk=25.0, w=7.0, late=0.12):
        self.late, self.past = late, []
        self.P, self.V, self.A, self.amax, self.jerk, self.w = None, [0.0, 0.0], [0.0, 0.0], amax, jerk, w

    def step(self, p, v, dt, acc=(0.0, 0.0)):
        if self.P is None:
            self.P = list(p)
        a = [acc[k] + self.w ** 2 * (p[k] - self.P[k]) + 2 * self.w * (v[k] - self.V[k]) for k in (0, 1)]
        n = math.hypot(*a)
        f = min(1.0, self.amax / n) if n > 0 else 1.0
        d = [a[k] * f - self.A[k] for k in (0, 1)]
        n = math.hypot(*d)
        g = min(1.0, self.jerk * dt / n) if n > 0 else 1.0
        for k in (0, 1):  # stays below the controller's own limits, so it can follow exactly
            self.A[k] += d[k] * g
            self.P[k] += self.V[k] * dt + self.A[k] * dt * dt / 2
            self.V[k] += self.A[k] * dt
        # The drone needs about 0.12 s to lean. Position and speed are asked for that much later than the
        # acceleration, or the controller would correct a second time for an error that is about to vanish.
        self.past.append((tuple(self.P), tuple(self.V)))
        n = int(round(self.late / max(dt, 0.005)))
        self.past = self.past[-n - 1:]
        P, V = self.past[0]
        return P, V, self.A


class App:
    def __init__(self, cfg, out=None, carry=False):
        self.carry, self.cfg, self.out = carry, cfg, Path(out or cfg.get('log_dir', Path.home() / 'airmouse_logs')) / ('' if out else time.strftime('%Y%m%d-%H%M%S'))
        self.out.mkdir(parents=True, exist_ok=True)
        self.logfile = open(self.out / 'app.log', 'w', buffering=1)
        self.running, self.cmds, self.frames, self.bat = True, deque(), deque(maxlen=4), None
        self.log('Preparing')
        warm_up()
        c = cfg['camera']
        self.link = Link(cfg['link']['fc'], cfg['link'].get('baud', 921600), self.log)
        self.nav = Nav(self.link, cfg, self.log)
        self.brain = Brain(self.nav.slam, cfg, self.log)
        if carry:
            self.nav.carry = self.nav.height.hand = True
            self.link.flow_hz = 20
            self.link.on_flow = lambda *q: self.nav.flow.append(q)
        self.lidar = Lidar(cfg['ports']['lidar'], self.nav.on_scan)
        frame = lambda *f: self.frames.append(f)
        cam = str(cfg['ports']['camera'])
        self.gate = cam != 'd455'
        self.camera = D455(c, frame, self.log, self.wanted) if cam == 'd455' else SimCamera(cam.split(':', 1)[1], frame)
        self.pitch, self.off = math.radians(c['pitch_deg']), c['offset']
        self.params, self.t_pilot, self.ready, self.checks, self.view = None, None, False, {}, None
        self.slips, self.waiting, self.trail, self.stats = 0, None, [], {'loop_max_ms': 0.0, 'think_max_ms': 0.0}
        self.lidar.start(), self.camera.start()
        self.gcs = Gcs(self, cfg['gcs'])

    def log(self, *a):
        s = ' '.join(str(x) for x in a)
        print(s, flush=True)
        self.logfile.write(f'{clock.now():.3f} {s}\n')

    # ---- before flight ----
    def check_params(self):
        want, bad = read_params(ROOT / 'params/common.parm'), []
        for k, v in want.items():
            if k == 'MOT_THST_HOVER':  # learned in flight
                continue
            g = self.link.get_param(k)
            if g is None or abs(g - v) > 1e-3 * max(1, abs(v)):
                bad.append(f'{k} is {g}, should be {v:g}')
        for b in bad:
            self.log('Setting differs:', b)
        self.params = bad

    def preflight(self):
        L, now = self.link, clock.now()
        rec = lambda k, s: now - L.last.get(k, 0) < s
        p, _ = L.now()
        q = self.nav.pose0
        self.checks = {
            'Flight controller': L.ok, 'Laser scanner': self.lidar.ok, 'Camera': self.camera.ok,
            'Optical flow': rec('OPTICAL_FLOW', 2), 'Range sensor': rec('DISTANCE_SENSOR', 1),
            'Settings': self.params == [], 'Lined up with the maze': self.nav.aligned and now - self.nav.last_good < 1,
            'Controller agrees on position': bool(p) and math.hypot(p[0] - q[0], p[1] - q[1]) < 0.07 and abs(p[2] - (self.nav.height.z or 9)) < 0.1,
            'Battery': (self.bat or 0) > self.cfg['mission'].get('battery_start', 0.6),
            'Controller arming checks': bool(getattr(L, 'sensors', 0) & 0x10000000)}
        self.ready = all(self.checks.values())
        bad = ', '.join(k for k, v in self.checks.items() if not v)
        if bad != self.waiting:
            self.waiting = bad
            self.log('Waiting for:', bad or 'nothing, ready to fly')

    def start_flight(self):
        if self.carry:
            self.log('Carry test: this program will not start the motors')
            return
        if not self.ready or self.brain.state != 'WAIT':
            return
        self.log('START')
        L = self.link
        for _ in range(6):
            L.set_mode(GUIDED)
            clock.sleep(0.15)
            if L.mode == GUIDED:
                L.arm()
                clock.sleep(0.6)
            if L.armed:
                break
        if not (L.armed and L.mode == GUIDED):
            self.log('Controller refused to arm')
            return
        clock.sleep(1.0)  # motors idle, position settles
        L.takeoff(self.brain.alt)
        self.pose()
        self.brain.begin(clock.now())

    # ---- in flight ----
    def pose(self):
        p, a = self.link.now()
        if p and a:
            self.brain.pose = (p[0], p[1], p[2], a[3], p[4], p[5])
        return p is not None

    def wanted(self, t, D):
        """Is it worth running the person detector on this picture? Only if the depth shows something low that is not a wall."""
        q = sight(self, t)
        return q is not None and lying(D, *q, self.brain.known, np.zeros_like(self.brain.times)) >= LOW

    def look(self, t, D, dets):
        """One camera frame: floor seen, people found. dets None: the person detector was not needed."""
        c, b, q = self.cfg['camera'], self.brain, sight(self, t)
        if q is None:
            return
        o, f, l, u, tu, tv = q
        b.pictures += 1
        spots = np.zeros_like(b.times)
        n = lying(D, *q, b.known, spots)
        if self.gate and n < LOW:  # simulated camera: leave out what the real one would not search
            dets = None
        if dets is not None:
            b.searched += 1
            b.searched_at(spots)
        mark(b.mask, D, o, f, l, u, tu, tv)
        def visible(x, y):
            dx, dy = x - o[0], y - o[1]
            if not 1.0 < math.hypot(dx, dy) < 3:
                return False
            a1, a2 = dx * f[0] + dy * f[1], dx * l[0] + dy * l[1]
            return a1 > 0 and abs(a2 / a1) < tu * 0.7 and b.pl.los(o[0], o[1], x, y)

        self.view = (D, dets or [])
        if dets is None:
            b.nobody(spots, visible)
            return
        H, W, found = *D.shape, []
        for x0, y0, x1, y1, tx, ty, conf in dets:
            torso = tx >= 0
            cx, cy = (tx, ty) if torso else ((x0 + x1) / 2, (y0 + y1) / 2)
            i, j = int(min(max(cx, 0), 0.999) * W), int(min(max(cy, 0), 0.999) * H)
            r = 1 if torso else 2
            q = D[max(0, j - r):j + r + 1, max(0, i - r):i + r + 1]
            q = q[q > 0]
            if len(q) < 3:
                continue
            m, h, v = float(np.median(q)), (1 - 2 * cx) * tu, (1 - 2 * cy) * tv
            g = o + m * (f + h * l + v * u)
            if not -0.4 < g[2] < 2.0:
                continue
            an, back = math.atan2(g[1] - o[1], g[0] - o[0]), 0.1 if torso else 0.0  # depth hits the front of the body
            found.append((float(g[0] + back * math.cos(an)), float(g[1] + back * math.sin(an)), 1.0 if torso else 0.2))

        def looked(x, y):  # the picture showed that place, or the thing lying there: no person found counts against one
            i, j = max(0, int(x * 2)), max(0, int(y * 2))
            return visible(x, y) or spots[max(0, j - 1):j + 2, max(0, i - 1):i + 2].sum() >= 10
        b.detections(t, found, looked)

    def watch(self, t):
        """Failures the mission has to react to."""
        L, b, n = self.link, self.brain, self.nav
        if b.state not in FLYING:
            return
        if L.ok and not L.armed and t - b.t0 > 3:
            b.state, b.t_end = 'DONE', t
            b.say(t, 'Landed after abort' if b.aborted else 'Landed on the launch pad. Mission complete')
            return
        if b.state != 'LAND' and L.ok and L.mode != GUIDED:
            self.t_pilot = self.t_pilot or t
            if t - self.t_pilot > 0.3:  # the safety pilot or the controller itself took over: never fight it
                b.say(t, f'Controller left automatic flight (mode {L.mode}). Handing over')
                b.aborted, b.state, b.path = True, 'LAND', None
                self.hands_off = True
            return
        self.t_pilot = None
        age = t - n.last_good
        if age < 0.7:
            if b.lost is not None:
                b.say(t, f'Laser position back after {t - b.lost:.1f} s')
            b.lost = None
        elif b.state != 'LAND':
            if b.lost is None:
                b.lost = t
                b.say(t, 'No laser position: holding still')
            if t - b.lost > 3:  # optical flow still holds the position well enough for a short move to clear floor
                b.land_here(t, 'Laser position lost: landing here', reach=0.9)
        if b.state != 'LAND' and t - b.t0 > 3 and t - n.height.t > 1.0:
            b.land_here(t, 'Height sensor lost: landing here')
        if not self.camera.ok and b.state == 'EXPLORE' and t - self.camera.last > 4:
            b.home_now(t, 'Camera lost: flying home')
        if (self.bat or 1) < 0.1 and b.state != 'LAND':
            b.land_here(t, 'Battery nearly empty: landing here')

    def safely(self, f, *a):
        """A mistake in planning must not stop the program while flying: keep holding position, land if it repeats."""
        try:
            f(*a)
            self.slips = max(0, self.slips - 0.02)
        except Exception:
            self.slips += 1
            self.log('PROGRAM ERROR', traceback.format_exc())
            if self.slips > 5:
                self.brain.land_here(clock.now(), 'Repeated program errors: landing here', blind=True)

    def battery(self, dt):
        L, c = self.link, self.cfg.get('battery', {})
        if L.volts < 5:
            return
        v = (L.volts + L.amps * c.get('resistance', 0.012)) / c.get('cells', 6)
        q = min(float(np.interp(v, CELL_V, CELL_Q)), max(0.0, L.left))
        self.bat = q if self.bat is None else self.bat + (q - self.bat) * min(1, dt / 4)
        self.brain.battery = self.bat

    def command(self, c):
        t, b = clock.now(), self.brain
        self.log('Ground station:', c)
        if c == 'start':
            self.start_flight()
        elif c == 'home':
            b.home_now(t, 'Emergency recall: flying home')
        elif c == 'land':
            b.land_here(t, 'Mission abort: landing here')
        elif c == 'stop' and self.link.armed:
            self.link.kill()
            b.say(t, 'EMERGENCY STOP: motors off')
            b.aborted, b.state, b.t_end = True, 'DONE', t

    def run(self):
        L, b, n = self.link, self.brain, self.nav
        self.hands_off, self.sent_land = False, 0.0
        self.shape = Shape()
        last, k, t_log = clock.now(), 0, 0.0
        flight = open(self.out / 'flight.jsonl', 'w', buffering=1)
        checker = None
        while self.running:
            t = clock.now()
            dt, last, k = min(0.1, max(0.002, t - last)), t, k + 1
            while self.cmds:
                self.command(self.cmds.popleft())
            while self.frames:
                self.safely(self.look, *self.frames.popleft())
            if b.state != 'CARRY':
                self.pose()
            if k % 10 == 0:
                self.battery(0.2)
            if k % 6 == 0 and L.armed and t - n.last_scan > 0.3:
                n.bridge(t)
            if self.carry and b.state in ('WAIT', 'CARRY'):
                self.carried(t, k)
            if b.state in ('WAIT', 'CARRY'):
                if L.ok and k % 50 == 0:
                    L.origin()
                    L.command(401)
                    if checker is None and L.last.get('LOCAL_POSITION_NED'):
                        checker = threading.Thread(target=self.check_params, daemon=True)
                        checker.start()
                if k % 10 == 0 and b.state == 'WAIT':
                    self.preflight()
                    if self.ready and self.cfg['mission'].get('auto_start'):
                        self.start_flight()
                        last = clock.now()
            else:
                n.ref = b.ref
                b.gap, g = n.gap, 0.4 * dt  # the shift away from walls moves slowly: no jumps in the target
                b.push = tuple(p + min(max(q - p, -g), g) for p, q in zip(b.push, n.push))
                b.link(t, self.gcs.linked(t))
                self.safely(self.watch, t)
                if k % 3 == 0:
                    b.dt = 0.06
                    q = time.perf_counter()
                    self.safely(b.think, t)
                    self.stats['think_max_ms'] = max(self.stats['think_max_ms'], (time.perf_counter() - q) * 1000)
                self.safely(self.steer, t, dt)
                if b.state == 'DONE' and b.t_end and t - b.t_end > 1:
                    b.refresh()
                    self.save(t)
                    if self.cfg['mission'].get('exit_when_done'):
                        break
                    b.state = 'FINISHED'
            if t - t_log > 0.1 and b.state in FLYING:
                t_log = t
                self.trail.append((round(b.pose[0], 2), round(b.pose[1], 2)))
                flight.write(json.dumps({'t': round(t, 3), 's': b.state, 'pose': [round(x, 3) for x in b.pose], 'ref': [round(x, 3) for x in b.ref], 'sp': [round(x, 3) for x in self.shape.P or (0, 0)], 'sv': [round(x, 2) for x in self.shape.V], 'sa': [round(x, 2) for x in self.shape.A], 'bv': [round(x, 2) for x in b.vel], 'yaw': round(b.yaw, 3), 'gap': round(n.gap, 2), 'push': [round(x, 2) for x in b.push], 'jump': round(n.jump, 3), 'err': round(n.weak), 'goal': [b.name(b.goal['cell']) if b.goal.get('cell') else 'home', b.goal['scout']] if b.goal else None, 'done': int(b.done.sum()), 'plans': b.plans, 'blocks': b.blocks, 'fails': n.slam.fails, 'repairs': n.slam.repairs, 'bat': round(self.bat or 0, 3), 'ekf': L.ekf, 'mode': L.mode}) + '\n')
            w = 0.02 - (clock.now() - t)
            if b.state in FLYING and t - b.t0 > 1:
                self.stats['loop_max_ms'] = max(self.stats['loop_max_ms'], 20 - w * 1000)
            if w > 0:
                clock.sleep(w)
        if self.carry:
            self.brain.refresh()
            self.report()
            self.save(clock.now())
        self.close()

    def carried(self, t, k):
        """Propellers off, walked through the maze by hand: map, survivors and the direction of the flow sensor."""
        b, n = self.brain, self.nav
        if self.link.armed:
            self.log('Motors are armed: stopping the carry test')
            self.running = False
            return
        q = n.hand.at(t)
        if b.state == 'WAIT':
            if n.aligned and q and q[2] > 0.8:
                b.state, b.t0 = 'CARRY', t
                b.say(t, 'Carry test: walk slowly, hold the drone level at 1.1 m')
            return
        if q:
            b.pose = (*n.pose0[:2], q[2], n.pose0[2], q[4], q[5])
        if k % 30 == 0:
            self.safely(b.refresh)
            self.trail.append((round(b.pose[0], 2), round(b.pose[1], 2)))
        if k % 500 == 0:
            self.report()

    def report(self):
        ok, s = self.nav.flow_check()
        self.log(('PASS  ' if ok else 'WAIT  ' if ok is None else 'FAIL  ') + 'Optical flow direction: ' + s)
        self.log(f'      map: {int(self.brain.done.sum())} cells finished, {len(self.brain.tags())} people marked, laser fixes lost {self.nav.slam.fails}, slips repaired {self.nav.slam.repairs}')
        return ok

    def steer(self, t, dt):
        b, L = self.brain, self.link
        b.track(t, dt)
        if self.hands_off:
            return
        if b.state in ('EXPLORE', 'RETURN'):
            P, V, A = self.shape.step((b.ref[0] + b.push[0], b.ref[1] + b.push[1]), b.vel, dt, b.acc)
            L.setpoint((*P, b.ref[2]), (*V, 0), (*A, 0), b.yaw, b.rate)
        elif b.state == 'LAND' and L.mode != LAND and t - self.sent_land > 0.3:
            L.set_mode(LAND)
            self.sent_land = t

    def save(self, t):
        b, n = self.brain, self.nav
        h, v = b.grid
        (self.out / 'result.json').write_text(json.dumps({'h': h.tolist(), 'v': v.tolist(), 'tags': b.tags(), 'aborted': b.aborted, 'time': round(b.flight_time(t), 1), 'log': [(round(a, 1), m) for a, m in b.log], 'done': int(b.done.sum()), 'pictures': b.pictures, 'searched': b.searched,
                                                          'scans': n.scans, 'fails': n.slam.fails, 'why': n.slam.why, 'battery': self.bat, 'stats': self.stats, 'home': [round(x, 3) for x in b.pose]}))
        self.log('Saved', self.out / 'result.json')

    def close(self):
        self.running = self.lidar.running = self.camera.running = False
        self.gcs.close()
        self.link.close()


def main():
    a = argparse.ArgumentParser()
    a.add_argument('--config', default=str(ROOT / 'config/drone.yaml'))
    a.add_argument('--out')
    a.add_argument('--carry', action='store_true', help='propellers off: walk the drone through the maze by hand to test map, person detector and flow sensor')
    a.add_argument('--set', nargs='*', default=[], help='section.name=value')
    a = a.parse_args()
    cfg = yaml.safe_load(open(a.config))
    for s in a.set:
        k, v = s.split('=', 1)
        x, y = k.split('.')
        cfg.setdefault(x, {})[y] = yaml.safe_load(v)
    app = App(cfg, a.out, a.carry)
    signal.signal(signal.SIGTERM, lambda *_: setattr(app, 'running', False))
    signal.signal(signal.SIGINT, lambda *_: setattr(app, 'running', False))
    app.run()


if __name__ == '__main__':
    main()

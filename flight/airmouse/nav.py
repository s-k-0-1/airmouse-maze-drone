"""Turns laser scans into position fixes for the flight controller's own filter (EKF3)."""
import math
import threading

import numpy as np

from .link import Series, rotation, wrap
from .slam import Slam


class Height:
    """Height above the floor from the MTF-01, not fooled when the drone passes over a person lying down.

    Three facts keep it honest: nothing lies below the drone while it climbs from the pad; a person or box appears as a
    sudden step in the measured distance, never gradually; and nothing on the floor is wider than about a metre."""

    def __init__(self, offset):
        self.off, self.z, self.h, self.odd, self.t = offset, None, 0.0, 0, 0.0
        self.hand, self.jump = False, 0.0
        self.up, self.m, self.steps, self.where = False, None, [], None  # reached flying height, last distance, recent steps, place of the step

    def update(self, t, rng, tilt, vz, xy=None):
        if not 0.02 < rng < 7.5:
            return
        m = (rng - self.off) * tilt
        if self.z is None or t - self.t > 1:
            self.z, self.t, self.m = m, t, m
            return
        dt, self.t = t - self.t, t
        if self.hand:  # carried: no speed from the controller
            if abs(m - self.z) < 0.15 or t - self.jump > 2.5:
                self.z += (m - self.z) * min(1.0, dt / 0.08)
                self.jump = t
            return
        self.steps = (self.steps + [abs(m - self.m - vz * dt) - 0.5 * dt])[-5:]  # a late message is not a step
        self.m = m
        self.z += vz * dt
        if not self.up:  # climbing from the pad: only floor below
            self.z += (m - self.z) * 0.3
            self.h, self.up = 0.0, self.z > 0.95
            return
        if self.h and xy and self.where and math.hypot(xy[0] - self.where[0], xy[1] - self.where[1]) > 1.3:
            self.h, self.odd, self.z = 0.0, 0, m  # no object is this wide: what is measured is the floor
            return
        for h in (0.0, self.h):  # the real floor is always tried first
            e = m + h - self.z
            if abs(e) < 0.09:
                self.h, self.odd = h, 0
                self.z += e * 0.12
                return
        self.odd += 1
        if self.odd >= 3:
            if max(self.steps) > 0.07 and self.z - m > 0.1:  # the surface below changed, not the drone
                self.h, self.odd, self.where = self.z - m, 0, xy
            else:  # no step, or a low one: the drone itself moved, or rises a little over somebody's legs
                self.h = 0.0 if self.h < 0.1 else self.h
                self.z += (m + self.h - self.z) * 0.1


class Nav:
    def __init__(self, link, cfg, log=print):
        self.link, self.slam, self.log = link, Slam(), log
        self.off, self.yaw0 = cfg['lidar']['offset'], math.radians(cfg['lidar'].get('yaw_deg', 0))
        self.rng = (cfg['lidar']['min_m'], cfg['lidar']['max_m'])
        self.start = cfg['mission']['start_xy']
        self.height = Height(cfg.get('flow_height_m', -0.05))
        self.lock, self.scans, self.good, self.last_good = threading.Lock(), 0, 0, 0.0
        self.pose0 = [self.start[0], self.start[1], math.pi / 2]  # before the first fix: where the drone was put down
        self.weak, self.points, self.push, self.gap, self.jump, self.d = 0.0, None, (0.0, 0.0), 9.0, 0.0, (0, 0, 0)
        self.err = cfg['mission'].get('laser_error_m', 0.04)
        self.ref, self.scan = None, None
        self.carry, self.hand, self.cv, self.old, self.flow, self.pairs, self.sums = False, Series(), [0.0, 0.0], None, [], [], []  # carried by hand
        self.push_max = cfg['mission'].get('push_max', 0.2)
        link.on_range = self.on_range

    def on_range(self, t, r):
        p, a = self.link.pos.at(t), self.link.att.at(t)
        if a:
            self.height.update(t, r, math.cos(a[0]) * math.cos(a[1]), p[6] if p else 0.0, p[:2] if p else None)

    @property
    def aligned(self):
        return self.slam.sn > 0

    def on_scan(self, scan):
        """scan: list of (time, angle clockwise in degrees, distance)."""
        link, t1 = self.link, scan[-1][0]
        a1 = link.att.at(t1)
        if a1 is None:
            return
        self.last_scan = t1
        S = np.array(scan)
        self.scan = S  # as measured, for display
        ok = (S[:, 2] > self.rng[0]) & (S[:, 2] < self.rng[1])
        if self.carry:  # the person carrying the drone stands close behind it: not a wall
            ang = (S[:, 1] - math.degrees(self.yaw0)) % 360
            ok &= ~((np.abs(ang - 180) < 70) & (S[:, 2] < 1.0))
        S = S[ok]
        if len(S) < 80:
            return
        # the drone moves during one turn of the laser: place every return with the pose at its own moment
        # until the motors are armed the drone is standing on the pad and its position comes from the laser alone
        first = not (self.aligned and link.armed and link.pos.at(t1))
        T = np.linspace(S[0, 0], S[-1, 0], 24)
        K = []
        old = self.old if self.carry and self.aligned and self.old and t1 - self.old[0] < 1 else None
        z0 = self.height.z or 0.09
        if old:  # in the hand: position from the laser alone, turning from the controller's gyro
            hand = lambda t: (self.pose0[0] + self.cv[0] * (t - old[0]), self.pose0[1] + self.cv[1] * (t - old[0]), self.pose0[2] + wrap((link.att.at(t) or a1)[3] - old[1]))
        for t in T:
            a, p = link.att.at(t), link.pos.at(t)
            if old:
                (x, y, yaw), z = hand(t), z0
            elif first:
                x, y, z, yaw = self.pose0[0], self.pose0[1], z0, self.pose0[2]
            else:
                x, y, z, yaw = p[0], p[1], p[2], a[3]
            R = rotation(a[0], a[1], yaw)
            o = [x + sum(R[0][k] * self.off[k] for k in range(3)), y + sum(R[1][k] * self.off[k] for k in range(3)), z + sum(R[2][k] * self.off[k] for k in range(3))]
            K.append([*o, *R[0][:2], *R[1][:2], *R[2][:2]])
        K = np.array(K)
        Q = np.column_stack([np.interp(S[:, 0], T, K[:, k]) for k in range(9)])
        an = -np.radians(S[:, 1]) + self.yaw0
        c, s, r = np.cos(an), np.sin(an), S[:, 2]
        X, Y, Z = Q[:, 0] + (Q[:, 3] * c + Q[:, 4] * s) * r, Q[:, 1] + (Q[:, 5] * c + Q[:, 6] * s) * r, Q[:, 2] + (Q[:, 7] * c + Q[:, 8] * s) * r
        low = Z > (0.35 if Q[0, 2] > 0.6 else 0.05)  # returns from the floor are not walls
        rays = np.column_stack((Q[:, 0], Q[:, 1], X, Y))[low]
        step = max(1, len(rays) // 380)
        rays = rays[::step]
        p1 = link.pos.at(t1)
        if old:
            px, py, yaw = hand(t1)
        elif first:
            px, py, yaw = self.pose0
        else:
            px, py, yaw = p1[0], p1[1], a1[3]
        if len(rays) < 60:
            return
        with self.lock:
            # a waiting drone must not repaint its map; low down (take-off, landing) the laser hits people and boxes, not only walls
            m = self.slam.update(rays, px, py, Q[-1, 2] > 1.0 if not first or self.carry and self.slam.sn >= 8 else self.slam.sn < 8)
        self.scans += 1
        z, zok = self.height.z if self.height.z is not None else 0.09, True
        if link.armed and t1 - self.height.t > 0.5 and p1:  # MTF-01 silent: leave the height to the barometer
            z, zok = p1[2], False
        if m is None:
            if self.aligned and self.slam.miss <= 4:  # say honestly that this is only a prediction
                link.vision(t1, px, py, z, a1[0], a1[1], yaw, 0.6, zok)
            return
        dx, dy, dt, weak = m
        x, y, h = px + dx, py + dy, wrap(yaw + dt)
        if self.carry:
            self.carried(t1, x, y, z, h, a1[3])
        if first:
            self.pose0 = [x, y, h]
        self.good, self.last_good, self.jump, self.d = self.good + 1, t1, math.hypot(dx, dy), (dx, dy, dt)
        # Along a plain straight wall the laser cannot tell how far it has moved. The fix is then mostly the
        # controller's own guess, and must be sent back as uncertain or the two would confirm each other's drift.
        err = min(1.0, math.sqrt(self.err ** 2 + 9 / max(weak, 9)))
        self.weak = weak
        link.vision(t1, x, y, z, a1[0], a1[1], h, err, zok)
        self.points = rays[:, 2:4]
        self.avoid(rays, x, y)

    def carried(self, t, x, y, z, h, gyro):
        if self.old and 0.05 < t - self.old[0] < 1:
            dt = t - self.old[0]
            v = [(x - self.pose0[0]) / dt, (y - self.pose0[1]) / dt]
            self.cv = [min(1.5, max(-1.5, 0.4 * a + 0.6 * b)) for a, b in zip(self.cv, v)]
            f = [q[1:] for q in self.flow if self.old[0] < q[0] <= t and q[3] > 60]
            if f and z > 0.5:  # what the laser says the MTF-01 should see, and what it reports, averaged over about a second
                c, s = math.cos(h), math.sin(h)
                self.sums.append(((-s * v[0] + c * v[1]) / z, (c * v[0] + s * v[1]) / z, float(np.mean([q[0] for q in f])), float(np.mean([q[1] for q in f]))))
                if len(self.sums) >= 6:
                    m = np.mean(self.sums, 0)
                    self.sums = []
                    if math.hypot(m[0], m[1]) > 0.1:
                        self.pairs.append(m)
        self.flow = [q for q in self.flow if q[0] > t]
        self.old = (t, gyro)
        self.hand.add(t, (x, y, z, 0.0, *self.cv, 0.0))

    def flow_check(self):
        """Does the MTF-01 see motion in the same direction and size as the laser? Returns ok, text."""
        if len(self.pairs) < 20:
            return None, f'walk further ({len(self.pairs)} of 20 measurements)'
        P = np.array(self.pairs)
        if min(P[:, 0].std(), P[:, 1].std()) < 0.04:
            return None, 'walk forwards and also sideways'
        M = np.linalg.lstsq(P[:, :2], P[:, 2:], rcond=None)[0].T
        turn, size, mirror = math.degrees(math.atan2(M[1, 0] - M[0, 1], M[0, 0] + M[1, 1])), math.sqrt(abs(np.linalg.det(M))), np.linalg.det(M) < 0
        if mirror:
            return False, 'the MTF-01 reports one direction mirrored: wrong output format or mounted lens up. Do not fly'
        if abs(turn) > 20:
            return False, f'the MTF-01 is mounted turned by about {abs(turn):.0f} degrees: its arrow must point forward. Do not fly'
        if not 0.7 < size < 1.35:
            return False, f'the MTF-01 reports {size:.2f} times the real speed. Do not fly'
        return True, f'same direction as the laser ({turn:+.0f} degrees), size {size:.2f}'

    def bridge(self, t):
        """Laser silent: height still comes from the MTF-01. The sideways position is only the controller's own guess, marked as poor."""
        p, a = self.link.pos.at(t), self.link.att.at(t)
        if p and a and self.height.z is not None and t - self.height.t < 0.5:
            self.link.vision(t, p[0], p[1], self.height.z, a[0], a[1], a[3], 0.5)

    def avoid(self, rays, x, y):
        """Last line of defence, straight from the newest scan: shift the planned point away from anything close to it.
        Measured from the planned point, not from the drone: otherwise the shift and the drone chase each other."""
        self.gap = float(np.hypot(x - rays[:, 2], y - rays[:, 3]).min())
        if self.ref is None or math.hypot(self.ref[0] - x, self.ref[1] - y) > 0.5:
            self.push = (0.0, 0.0)
            return
        x0, y0 = self.ref[0], self.ref[1]
        near = rays[np.hypot(x0 - rays[:, 2], y0 - rays[:, 3]) < 0.8, 2:4]
        a = b = 0.0
        for k in range(10 if len(near) else 0):  # small steps away from whatever is closest: ends 0.42 m clear, or in the middle
            dx, dy = x0 + a - near[:, 0], y0 + b - near[:, 1]
            d = np.hypot(dx, dy)
            i = int(d.argmin())
            if d[i] >= 0.42 or d[i] < 0.02:
                break
            f = min(0.42 - d[i], 0.12 / (k + 1)) / d[i]
            a, b = a + dx[i] * f, b + dy[i] * f
        n = math.hypot(a, b)
        f = self.push_max / n if n > self.push_max else 1.0
        self.push = (float(a * f), float(b * f))


def warm_up():
    """Compile the fast code before it is needed."""
    from . import planner, slam
    s = Slam()
    a = np.linspace(0, 2 * math.pi, 120)
    r = np.column_stack((np.full(120, 0.5), np.full(120, 0.5), 0.5 + 0.45 * np.cos(a), 0.5 + 0.45 * np.sin(a)))
    for k in range(3):
        slam.insert(r.copy(), k + 1, s.st, s.mx, s.my, s.cn, s.lo)
    s.sn = 3
    s.update(r.copy(), 0.5, 0.5)
    s.sn = 0
    s.update(r.copy(), 0.5, 0.5)
    s.grid()
    slam.purge(s.lo, s.cn)
    p = planner.Planner(s, 1.0, 0.8, 0.8)
    s.lo[:] = -1
    p.flood(0.5, 0.5)
    q = p.path(0.5, 0.5, 2.5, 1.5)
    q.blocked(s.lo)
    p.near(1.0, 1.0)
    p.los(0.5, 0.5, 1.0, 1.0, 0.2)
    from . import brain
    z = np.zeros((brain.N, brain.N), bool)
    brain.pick(brain.viewpoints(p.g, p.d), s.lo, p.d, z, z, np.zeros((brain.N ** 2, brain.N ** 2), bool), 0.5, 0.5, 0.0)
    e = np.eye(3)
    brain.mark(np.zeros((150, 150), np.uint8), np.ones((42, 64)), np.ones(3), e[0], e[1].copy(), e[2], 1.0, 0.5)
    n = 2 * brain.N
    brain.lying(np.ones((42, 64)), np.ones(3), e[0], e[1].copy(), e[2], 1.0, 0.5, np.zeros((n, n), np.uint8), np.zeros((n, n), np.int32))

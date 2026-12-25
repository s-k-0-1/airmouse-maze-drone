"""Mission logic: where to look next, confirm survivors, come home. Works only on estimates."""
import math

import numpy as np
from numba import njit

from .link import wrap
from .planner import HARD, INF, Planner, los, near  # noqa: F401
from .slam import N, RES, idx

SUB = 10  # floor-seen mask: 10 x 10 per cell


@njit(cache=True, nogil=True)
def mark(mask, D, o, f, l, u, tu, tv):
    """Which floor squares the camera has looked at, from the depth picture."""
    H, W = D.shape
    for j in range(H):
        for i in range(W):
            m = D[j, i]
            if m <= 0 or m > 3.6:
                continue
            a, b = (1 - 2 * (i + 0.5) / W) * tu, (1 - 2 * (j + 0.5) / H) * tv
            x, y, z = o[0] + m * (f[0] + a * l[0] + b * u[0]), o[1] + m * (f[1] + a * l[1] + b * u[1]), o[2] + m * (f[2] + a * l[2] + b * u[2])
            if z >= 1:
                continue
            p, q = int(math.floor(x * SUB)), int(math.floor(y * SUB))
            if z > 0.13 and m < 2.3:  # something lies here: never a place to land
                if 0 <= p < N * SUB and 0 <= q < N * SUB:
                    mask[q, p] = 2
            for r in range(max(0, q - 1), min(N * SUB, q + 2)):
                for c in range(max(0, p - 1), min(N * SUB, p + 2)):
                    if mask[r, c] == 0:
                        mask[r, c] = 1


@njit(cache=True, nogil=True)
def lying(D, o, f, l, u, tu, tv, known, spots):
    """How many depth points belong to something low that does not stand on the wall grid: a person, a bag, a box.
    known: half-metre squares that are already decided. spots: gets the points per square."""
    H, W = D.shape
    n = 0
    spots[:] = 0
    for j in range(H):
        for i in range(W):
            m = D[j, i]
            if m <= 0 or m > 3.8:
                continue
            a, b = (1 - 2 * (i + 0.5) / W) * tu, (1 - 2 * (j + 0.5) / H) * tv
            z = o[2] + m * (f[2] + a * l[2] + b * u[2])
            if z < 0.09 or z > 1.0:
                continue
            x, y = o[0] + m * (f[0] + a * l[0] + b * u[0]), o[1] + m * (f[1] + a * l[1] + b * u[1])
            if -0.1 < x < N + 0.1 and -0.1 < y < N + 0.1 and abs(x - round(x)) > 0.11 and abs(y - round(y)) > 0.11:
                q, p = min(max(int(y * 2), 0), 2 * N - 1), min(max(int(x * 2), 0), 2 * N - 1)
                spots[q, p] += 1
                n += 1 - known[q, p]
    return n


@njit(cache=True, nogil=True)
def viewpoints(g, d):
    V, n = np.empty((N * N, 5)), 0
    for r in range(N):
        for c in range(N):
            x, y, q = near(g, d, c + 0.5, r + 0.5, 0.15)
            if q < 1e8:
                V[n, 0], V[n, 1], V[n, 2], V[n, 3], V[n, 4] = r, c, x, y, q
                n += 1
    return V[:n]


@njit(cache=True, nogil=True)
def pick(V, lo, d, done, seen, tried, px, py, yaw):
    """Cheapest place from which an unchecked cell can be looked at."""
    def w(a):
        return abs((a + math.pi) % (2 * math.pi) - math.pi)
    best, bc = (-1, -1, 0.0), 1e9
    for r in range(N):
        for c in range(N):
            if done[r, c]:
                continue
            tx, ty, looked = c + 0.5, r + 0.5, seen[r, c]
            for k in range(V.shape[0]):
                vr, vc, x, y, q = V[k]
                L, own = math.hypot(x - tx, y - ty), int(vr) == r and int(vc) == c
                if (not (own or L < 1.6)) if looked else (L < 0.9 or L > 2.9):
                    continue
                if q > bc or tried[r * N + c, int(vr) * N + int(vc)]:
                    continue
                yw = yaw if own else math.atan2(ty - y, tx - x)
                head = math.atan2(y - py, x - px) if q > 0.4 else yaw
                cost = q + 0.55 * w(yw - head) + 0.25 * w(head - yaw) + (0.6 if looked else 0.0)
                if cost >= bc or not los(lo, d, x, y, tx, ty, 0.0):
                    continue
                best, bc = (r * N + c, k, yw), cost
    return best


class Track:
    def __init__(self, i, x, y):
        self.id, self.x, self.y, self.fx, self.hits, self.miss, self.ok, self.n, self.seen = i, x, y, [], 0, 0, False, 0, 0.0

    def spread(self):
        """How far apart the sightings of the body are, metres. One person: always the same place."""
        F = np.array([f[:2] for f in self.fx if f[2] >= 1])
        return float(np.sqrt(((F - np.median(F, 0)) ** 2).sum(1).mean())) if len(F) > 1 else 9.0

    def body(self):
        return sum(f[2] >= 1 for f in self.fx)


class Brain:
    def __init__(self, slam, cfg, log=print):
        m = cfg['mission']
        self.cfg, self.slam, self.logf = m, slam, log
        self.pl = Planner(slam, m['speed'], m['corner_accel'], m['accel'])
        self.alt, self.home = m['altitude_m'], tuple(m['start_xy'])
        self.state, self.path, self.goal, self.log = 'WAIT', None, None, []
        self.ref, self.vel, self.acc, self.yaw, self.rate = [*self.home, 0.0], [0.0, 0.0], [0.0, 0.0], math.pi / 2, 0.0
        self.why, self.allowed, self.cap = '', 0.0, 0.5
        self.bend = [0.0, 0.0]
        self.pictures = self.searched = 0
        self.times, self.known = np.zeros((2 * N, 2 * N), np.int32), np.zeros((2 * N, 2 * N), np.uint8)  # how often each square was searched, and which are decided
        self.settle = None  # set while flying to a landing place
        self.scouts, self.again, self.most = 0, False, 0
        self.lead, self.fork, self.plans, self.blocks, self.turn = [], tuple(self.home), 0, 0, 0.0
        self.pose = (*self.home, 0.0, math.pi / 2, 0.0, 0.0)  # x, y, z, yaw, vx, vy
        self.mask, self.grid = np.zeros((N * SUB, N * SUB), np.uint8), slam.grid()
        self.done, self.seen = np.zeros((N, N), bool), np.zeros((N, N), bool)
        self.tried, self.gave, self.scouted = np.zeros((N * N, N * N), bool), set(), set()
        self.tracks, self.count, self.gid = [], 0, 0
        self.t0 = self.t_end = None
        self.t_next = self.t_grid = self.dwell = 0.0
        self.brake = self.aborted = False
        self.battery, self.gap, self.push, self.idle, self.link_lost, self.lost, self.frac = 1.0, 9.0, (0.0, 0.0), 0, None, None, 0.0

    def say(self, t, msg):
        self.log.append((0 if self.t0 is None else t - self.t0, msg))
        self.logf(f'[{self.log[-1][0]:6.1f}] {msg}')

    def flight_time(self, t):
        return 0.0 if self.t0 is None else (self.t_end or t) - self.t0

    # ---- people ----
    def nobody(self, spots, visible):
        """The picture was not searched because nothing lies on the floor: that also speaks against a possible person there."""
        for k in self.tracks:
            a, b = max(0, int(k.x * 2)), max(0, int(k.y * 2))
            if not k.ok and visible(k.x, k.y) and spots[max(0, b - 1):b + 2, max(0, a - 1):a + 2].sum() == 0:
                k.miss += 1

    def searched_at(self, spots):
        """The person detector has looked at these squares. After enough looks a square is decided and not searched again."""
        self.times += spots >= 2
        self.known[:] = self.times > 40
        for k in self.tracks:
            if not k.ok and k.hits >= 3 and k.hits > 0.4 * (k.hits + k.miss):  # still undecided
                a, b = int(k.x * 2), int(k.y * 2)
                self.known[max(0, b - 1):b + 2, max(0, a - 1):a + 2] = 0

    def detections(self, t, found, visible):
        """found: list of (x, y, weight): 1 = body centre seen, 0.2 = only a part."""
        for x, y, w in found:
            tr, best = None, 1.3
            for k in self.tracks:
                r = math.hypot(k.x - x, k.y - y)
                if r < (0.9 if w >= 1 and k.body() else 1.3) and r < best and self.pl.los(k.x, k.y, x, y):
                    best, tr = r, k
            if tr is None:
                self.gid += 1
                tr = Track(self.gid, x, y)
                self.tracks.append(tr)
            tr.hits, tr.seen = tr.hits + 1, t
            tr.fx = (tr.fx + [(x, y, w)])[-80:]
            F = [f for f in tr.fx if f[2] >= 1] if tr.body() > 2 else tr.fx
            tr.x, tr.y = float(np.median([f[0] for f in F])), float(np.median([f[1] for f in F]))
        i = 0
        while i < len(self.tracks):  # one person must not become two tags
            for j in range(len(self.tracks) - 1, i, -1):
                a, b = self.tracks[i], self.tracks[j]
                if math.hypot(a.x - b.x, a.y - b.y) > 0.7 or not self.pl.los(a.x, a.y, b.x, b.y):
                    continue
                k, d = (b, a) if b.ok and not a.ok else (a, b)
                k.hits, k.fx, k.seen = k.hits + d.hits, (d.fx + k.fx)[-80:], max(k.seen, d.seen)
                self.tracks.remove(d)
                if k is b:
                    i -= 1
                    break
            i += 1
        for k in self.tracks:
            if k.seen != t and visible(k.x, k.y):
                k.miss += 1
            if not k.ok and k.hits >= 10 and k.body() >= 5 and k.hits > 0.55 * (k.hits + k.miss) and k.spread() < 0.25:
                self.count += 1
                k.ok, k.n = True, self.count
                self.say(t, f'Survivor {k.n} confirmed in {self.name(self.cell(k))}')
            elif k.ok and k.hits < 0.3 * (k.hits + k.miss):  # later views disagree: it was not a person
                k.ok = False
                self.say(t, f'Tag {k.n} in {self.name(self.cell(k))} withdrawn')

    @staticmethod
    def cell(k):
        return min(max(int(math.floor(k.x)), 0), N - 1), min(max(int(math.floor(k.y)), 0), N - 1)

    @staticmethod
    def name(c):
        return f'{chr(65 + c[0])}{c[1] + 1}'

    def tags(self):
        return [{'n': k.n, 'x': round(k.x, 2), 'y': round(k.y, 2), 'cell': self.cell(k)} for k in self.tracks if k.ok]

    # ---- decisions ----
    def refresh(self):
        self.grid = h, v = self.slam.grid()
        self.pl.panels = [(b, a, b + 1, a) for a, b in np.argwhere(h == 1)] + [(b, a, b, a + 1) for a, b in np.argwhere(v == 1)]
        s = (self.mask > 0).reshape(N, SUB, N, SUB)[:, 1:-1, :, 1:-1].sum((1, 3))
        self.seen = s >= 42
        self.done = self.seen & (h[:-1] >= 0) & (h[1:] >= 0) & (v[:, :-1] >= 0) & (v[:, 1:] >= 0)
        for i in self.gave:
            self.done[i // N, i % N] = True
        for k in self.tracks:  # possible person: look again
            if not k.ok and k.hits >= 2 and k.hits + k.miss < 16 and not self.known[min(max(int(k.y * 2), 0), 2 * N - 1), min(max(int(k.x * 2), 0), 2 * N - 1)]:
                a, b = self.cell(k)
                if b * N + a not in self.gave:
                    self.done[b, a] = self.seen[b, a] = False
        self.frac = float(self.done.mean())
        if self.done.sum() > self.most:  # progress: scouting may start afresh
            self.most, self.scouts = int(self.done.sum()), 0

    def turnoff(self, blocked=False):
        """Where a new plan leaves the old one: a little ahead when moving, right here when stopped or blocked."""
        o = self.path
        if o is None or blocked or o.v < 0.25 or o.L - o.s < 0.1:
            self.lead, self.fork = [], (self.ref[0], self.ref[1])
        else:
            n = max(1, int(min(0.2 + 0.4 * o.v, o.L - o.s) / 0.05))
            q = [o.at(o.s + 0.05 * k)[0] for k in range(n + 1)]
            self.lead, self.fork = [(float(a[0]), float(a[1])) for a in q[:-1]], (float(q[-1][0]), float(q[-1][1]))

    def choose(self, blocked=False):
        pl, yaw = self.pl, self.pose[3]
        self.turnoff(blocked)
        pl.flood(*self.fork)
        V = viewpoints(pl.g, pl.d)
        if len(V) == 0:
            return None
        key, k, yw = pick(V, self.slam.lo, pl.d, self.done, self.seen, self.tried, self.fork[0], self.fork[1], yaw)
        if key >= 0:
            return {'x': V[k, 2], 'y': V[k, 3], 'yaw': yw, 'cell': (key % N, key // N), 'key': key, 'from': int(V[k, 0]) * N + int(V[k, 1]), 'scout': False}
        U, best, sc = np.argwhere(~self.done), None, 1e9  # nothing in direct view: scout the reachable square closest to an unchecked one
        if len(U) == 0:
            return None
        if self.scouts >= 6 + 2 * min(len(U), 12):  # enough: one stubborn cell must not cost the whole battery
            return None
        for r, c, x, y, q in V:
            i = int(r) * N + int(c)
            m = float(np.hypot(U[:, 0] - r, U[:, 1] - c).min())
            if m >= 2.6:
                continue
            m += 0.05 * q
            if i not in self.scouted and m < sc:
                sc, best = m, {'x': x, 'y': y, 'yaw': yaw, 'cell': (int(c), int(r)), 'key': i, 'from': i, 'scout': True}
        return best

    def go(self, x, y, yaw):
        old, p = self.path, self.pl.path(*self.fork, x, y, self.lead)
        if p is None or len(p.P) < 2:
            return False
        if old is not None and old.v > 0:
            p.v = max(0.0, float(p.at(0.05)[1] @ old.at(old.s)[1])) * old.v
            p.a = old.a
        p.yaw, self.path, self.dwell, self.plans = yaw, p, 0.0, self.plans + 1
        return True

    def sharp(self, x, y):
        """The new way would need a sharp turn while moving: slow down on the old one first."""
        o = self.path
        if o is None or o.v < 0.2:
            return False
        p = self.pl.path(*self.fork, x, y)
        return p is None or p.L < 0.1 or float(p.at(0.15)[1] @ o.at(o.s + 0.05 * len(self.lead))[1]) < 0.8

    def home_now(self, t, why):
        if self.state == 'EXPLORE':
            self.say(t, why)
            self.state, self.goal, self.t_next = 'RETURN', None, t

    def spot(self, reach=2.0):
        """Closest floor that the camera has seen to be empty: x, y or None."""
        x0, y0, best, bc = self.ref[0], self.ref[1], None, reach
        self.lead, self.fork = [], (x0, y0)
        self.pl.flood(x0, y0)
        people = [(k.x, k.y) for k in self.tracks if k.hits >= 2]
        for i in range(-15, 16):
            for j in range(-15, 16):
                x, y = x0 + 0.1 * i, y0 + 0.1 * j
                k = idx(x, y)
                if k < 0 or self.pl.g[k] >= INF or self.pl.d[k] < 0.38:
                    continue
                c = float(self.pl.g[k]) * RES / 10
                p, q = int(x * SUB), int(y * SUB)
                if c >= bc or not (3 <= p < N * SUB - 3 and 3 <= q < N * SUB - 3):
                    continue
                if (self.mask[q - 3:q + 4, p - 3:p + 4] != 1).any() or any(math.hypot(a - x, e - y) < 0.9 for a, e in people):
                    continue
                best, bc = (x, y), c
        return best

    def land_here(self, t, why, blind=False, reach=2.0):
        """Land close by. As long as the position is known, on empty floor and never on a survivor."""
        if self.state not in ('TAKEOFF', 'EXPLORE', 'RETURN') or (self.settle is not None and not blind):
            return
        self.say(t, why)
        s = None if blind or self.state == 'TAKEOFF' else self.spot(reach)
        self.aborted = True
        if s and self.go(s[0], s[1], self.pose[3]):
            self.state, self.settle, self.brake = 'RETURN', t + 8, False
            self.goal = {'x': s[0], 'y': s[1], 'cell': None, 'scout': False}
        else:
            self.state, self.path = 'LAND', None

    def begin(self, t):
        self.t0, self.state, self.yaw = t, 'TAKEOFF', self.pose[3]
        self.ref = [self.pose[0], self.pose[1], self.pose[2]]
        self.say(t, 'Take-off')

    def link(self, t, up):
        if up == (self.link_lost is None):
            return
        self.link_lost = None if up else t
        self.say(t, 'Radio link restored' if up else 'Radio link lost: carrying on alone')

    def think(self, t):
        if self.state not in ('EXPLORE', 'RETURN'):
            return
        if t >= self.t_grid:
            self.t_grid = t + 0.6
            self.refresh()
        if self.state == 'EXPLORE':
            if self.battery < self.cfg['battery_home']:
                self.home_now(t, 'Low battery: flying home')
            elif self.flight_time(t) > self.cfg['time_limit_s']:
                self.home_now(t, 'Time limit near: flying home')
            elif self.link_lost is not None and t - self.link_lost > 15:
                self.home_now(t, 'No radio link for 15 s: flying home')
        p = self.path
        blocked = p is not None and t >= self.t_next and p.blocked(self.slam.lo)
        if self.settle is not None:  # on the way to a landing place
            if blocked or t > self.settle:
                self.state, self.path = 'LAND', None
            return
        if self.state == 'EXPLORE':
            g = self.goal
            fin = g is not None and not g['scout'] and self.done[g['cell'][1], g['cell'][0]]
            if g and p is not None and p.s >= p.L - 0.02 and not fin:
                looked = g['scout'] or self.seen[g['key'] // N, g['key'] % N]
                if looked or abs(wrap(self.pose[3] - g['yaw'])) < 0.12:
                    self.dwell += self.dt
                if self.dwell > (1.2 if looked else 0.7):
                    if g['scout']:
                        self.scouted.add(g['key'])
                        self.scouts += 1
                    self.tried[g['key'], g['from']] = True
                    self.goal = None
            if self.goal is None or fin or (blocked and t >= self.t_next):
                if self.brake and p is not None and p.v > 0.2 and not blocked:
                    return
                self.blocks += blocked
                b = self.choose(blocked)
                if b:
                    self.idle = 0
                    if not blocked and not self.brake and self.sharp(b['x'], b['y']):
                        self.brake = True
                        return
                    self.brake, self.goal = False, b
                    if not self.go(b['x'], b['y'], b['yaw']):
                        self.gave.add(b['key'])
                        self.goal = None
                elif self.idle < 60:  # nothing reachable yet: hover, keep scanning, retry
                    self.idle += 1
                    if self.idle == 20 and not self.again:  # look at everything once more, but only once
                        self.again, self.tried[:] = True, False
                else:
                    left = int((~self.done).sum())
                    self.brake, self.state, self.goal = False, 'RETURN', None
                    self.say(t, f'{left} cells could not be checked. Flying to the exit' if left else 'All cells checked. Flying to the exit')
            self.t_next = t + 0.25
        if self.state == 'RETURN' and (self.goal is None or blocked):
            if self.path is not None and self.path.v > 0.2 and not blocked:
                self.brake = True
                return
            self.brake = False
            self.turnoff(blocked)
            self.pl.flood(*self.fork)
            h = self.pl.near(*self.home, 0.1)
            if h and self.go(h[0], h[1], math.pi / 2):
                self.goal = {'x': h[0], 'y': h[1], 'cell': None, 'scout': False}
            self.t_next = t + 0.25

    # ---- where the controller should be right now, 50 Hz ----
    def track(self, t, dt):
        x, y, z, yaw, vx, vy = self.pose
        want, self.acc, p = self.yaw, [0.0, 0.0], self.path
        if self.state == 'TAKEOFF':
            if z > self.alt - 0.1:
                self.ref = [x, y, self.alt]
                self.state = 'EXPLORE'
                self.say(t, 'Entering the maze')
        elif self.state in ('EXPLORE', 'RETURN') and p is not None:
            self.ref[2] = self.alt
            q, d, v = p.at(p.s)
            ex, ey = x - self.ref[0], y - self.ref[1]
            ahead = ex * d[0] + ey * d[1]
            lag = math.hypot(ex * d[1] - ey * d[0], min(0.0, ahead))  # being ahead is not lag
            rem = p.L - p.s
            if rem > 0.35:
                a = p.at(p.s + 0.55)[0] - q
                want = math.atan2(a[1], a[0])
            else:
                want = self.yaw if p.yaw is None else p.yaw
            if self.goal and self.state == 'EXPLORE' and rem < 0.05 and (self.goal['scout'] or self.seen[self.goal['key'] // N, self.goal['key'] % N]):
                want = self.yaw + 0.9
            e = abs(wrap(want - yaw))
            cap = min(1.5, max(0.3, 1.5 - 1.2 * (e - 0.5)))
            # limits come on gradually: a limit that switches on and off makes the drone rock
            cap = min(cap, max(0.2, 1.2 - 4 * max(0.0, lag - 0.1)), max(0.3, 0.3 + 6 * (self.gap - 0.33)))
            self.cap += (cap - self.cap) * min(1.0, dt / 0.15) if cap < self.cap else (cap - self.cap) * min(1.0, dt / 0.5)
            cap = min(self.cap, 9.0)
            if self.lost is not None:
                cap = 0.0 if self.settle is None else 0.25  # no laser fix: stop and wait for it, or creep to the landing place
            elif self.brake:
                cap = min(cap, 0.1)
            if self.lost is not None and self.settle is None:
                self.why = 'No laser position: stopping'
            elif self.gap < 0.36:
                self.why = 'Close to a wall: slowing down'
            elif self.brake:
                self.why = 'Slowing down for a new route'
            elif lag > 0.15:
                self.why = 'Pushed off its path: slowing until it is back'
            elif abs(wrap(want - yaw)) > 0.9:
                self.why = 'Turning to face the way ahead'
            elif rem < 0.05:
                self.why = 'Looking around'
            elif v < 0.75 * self.pl.lim[0]:
                self.why = 'Slowing down to stop and look' if rem < 0.5 else 'Slowing down for a corner'
            else:
                self.why = 'Way ahead is clear'
            self.allowed = float(min(v, cap))
            # speed along the path changes gently: the drone can follow it exactly and nothing has to catch up later
            soon = p.at(p.s + 0.12 * p.v)[2] if rem > 0.12 * p.v else 0.0
            a = min(max((min(v, soon, cap) - p.v) / 0.12, -1.6), self.cfg['accel'])
            j = self.cfg.get('jerk', 12.0) * dt
            p.a += min(max(a - p.a, -j), j)
            p.v = max(0.0, p.v + p.a * dt)
            p.s = min(p.L, p.s + p.v * dt)
            if rem < 0.005:
                p.v = p.a = 0.0
            q, d, _ = p.at(p.s)
            self.ref[0], self.ref[1] = float(q[0]), float(q[1])
            for k in range(2):
                n = float(d[k]) * p.v
                self.bend[k] += ((n - self.vel[k]) / dt - self.bend[k]) * min(1.0, dt / 0.05)
                self.vel[k], self.acc[k] = n, min(2.0, max(-2.0, self.bend[k]))
            if self.state == 'RETURN' and self.goal and rem < 0.02 and math.hypot(vx, vy) < 0.12 and math.hypot(ex, ey) < 0.08:
                self.state = 'LAND'
                self.say(t, 'Out of the maze. Landing' if self.settle is None else 'Clear floor below. Landing')
        else:
            self.vel, self.bend = [0.0, 0.0], [0.0, 0.0]
        e = wrap(want - self.yaw)
        m, q = self.cfg.get('turn_rate', 1.5), self.cfg.get('turn_accel', 3.0)  # turns start and stop gently
        r = math.copysign(min(m, math.sqrt(2 * q * abs(e)), abs(e) / dt), e)
        self.turn += min(max(r - self.turn, -1.33 * q * dt), 1.33 * q * dt)
        self.yaw, self.rate = wrap(self.yaw + self.turn * dt), 0.8 * self.turn

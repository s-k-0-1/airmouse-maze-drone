"""Clearance map, shortest safe routes through space the laser has seen to be free, and speed along them."""
import math

import numpy as np
from numba import njit

from .slam import CELLS, GH, GW, OX, OY, RES, idx

HARD = 0.33  # the guard ring reaches 0.26 m from the centre
ROOM = 0.46  # wanted from the drone's centre to any wall; a corridor's middle is 0.475 from its walls
INF = 1 << 30


@njit(cache=True, nogil=True)
def room(occ, out):
    """Distance to the nearest wall square, at most 1 m. Exact, and only as far as needed: about ten times less work than a full transform."""
    R, g = 20, np.empty(CELLS, np.int32)
    for i in range(GW):  # along columns
        d = R
        for j in range(GH):
            d = 0 if occ[j * GW + i] else min(d + 1, R)
            g[j * GW + i] = d
        d = R
        for j in range(GH - 1, -1, -1):
            d = 0 if occ[j * GW + i] else min(d + 1, R)
            if d < g[j * GW + i]:
                g[j * GW + i] = d
    for j in range(GH):  # along rows
        o = j * GW
        for i in range(GW):
            b = g[o + i] * g[o + i]
            k = 1
            while k * k < b:
                if i >= k:
                    q = g[o + i - k]
                    if q * q + k * k < b:
                        b = q * q + k * k
                if i + k < GW:
                    q = g[o + i + k]
                    if q * q + k * k < b:
                        b = q * q + k * k
                k += 1
            out[o + i] = min(1.0, math.sqrt(b) * RES)


@njit(cache=True, nogil=True)
def flood(lo, d, s, local):
    """Travel cost from the drone to everywhere: Dijkstra with a ring of 256 buckets."""
    g, par = np.full(CELLS, INF, np.int32), np.full(CELLS, -1, np.int32)
    head, nxt, val = np.full(256, -1, np.int32), np.empty(CELLS * 8, np.int32), np.empty(CELLS * 8, np.int32)
    n, left, c, sx, sy = 0, 1, 0, s % GW, s // GW
    A, E, W = (1, -1, 0, 0, 1, 1, -1, -1), (0, 0, 1, -1, 1, -1, 1, -1), (10, 10, 10, 10, 14, 14, 14, 14)
    g[s] = 0
    val[0], nxt[0], head[0], n = s, -1, 0, 1
    while left > 0:
        k = c & 255
        while head[k] >= 0:
            e = head[k]
            head[k] = nxt[e]
            i = val[e]
            left -= 1
            if g[i] != c:
                continue
            X, Y = i % GW, i // GW
            for m in range(8):
                x, y = X + A[m], Y + E[m]
                if x < 2 or x > GW - 3 or y < 2 or y > GH - 3:
                    continue
                j = y * GW + x
                near = abs(x - sx) + abs(y - sy) < 10
                if d[j] < (local if near else HARD) or (lo[j] > -0.3 and not near):
                    continue
                w = c + int(round(W[m] * (1 + 20 * max(0.0, 0.48 - d[j]) + 5 * max(0.0, 0.6 - d[j]))))
                if w < g[j] and n < CELLS * 8:
                    g[j], par[j] = w, i
                    val[n], nxt[n], head[w & 255] = j, head[w & 255], n
                    n += 1
                    left += 1
        c += 1
    return g, par


@njit(cache=True, nogil=True)
def fine(d, x, y):
    """Clearance between the 5 cm squares."""
    u, v = (x + OX) / RES - 0.5, (y + OY) / RES - 0.5
    i, j = int(math.floor(u)), int(math.floor(v))
    if i < 0 or j < 0 or i >= GW - 1 or j >= GH - 1:
        return 0.0
    a, b, k = u - i, v - j, j * GW + i
    return float((d[k] * (1 - a) + d[k + 1] * a) * (1 - b) + (d[k + GW] * (1 - a) + d[k + GW + 1] * a) * b)


@njit(cache=True, nogil=True)
def los(lo, d, x0, y0, x1, y1, clear):
    m = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / RES)))
    for k in range(m + 1):
        i = idx(x0 + (x1 - x0) * k / m, y0 + (y1 - y0) * k / m)
        if i < 0 or lo[i] > 0.6 or (clear > 0 and (fine(d, x0 + (x1 - x0) * k / m, y0 + (y1 - y0) * k / m) < clear or lo[i] >= -0.3)):
            return False
    return True


@njit(cache=True, nogil=True)
def near(g, d, x, y, r):
    """Best reachable spot close to a point: x, y, travel cost (inf if none)."""
    b, ox, oy, oc = 1e9, x, y, 1e9
    m = int(round(r / RES))
    for a in range(-m, m + 1):
        for e in range(-m, m + 1):
            i = idx(x + a * RES, y + e * RES)
            if i < 0 or g[i] >= INF:
                continue
            q = g[i] * RES / 10
            c = q + 3 * RES * math.hypot(a, e) + max(0.0, 0.45 - d[i]) * 4
            if c < b:
                b, ox, oy, oc = c, x + a * RES, y + e * RES, q
    return ox, oy, oc


@njit(cache=True, nogil=True)
def even(R):
    """The same line with evenly spaced points, 5 cm apart. Drops folds and double points."""
    n = 1
    Q = R.copy()
    for k in range(1, R.shape[0]):  # leave out points that do not lead forward
        dx, dy = R[k, 0] - Q[n - 1, 0], R[k, 1] - Q[n - 1, 1]
        last = k == R.shape[0] - 1
        if dx * dx + dy * dy < 0.0004 and not last:
            continue
        if n > 1:
            ux, uy = Q[n - 1, 0] - Q[n - 2, 0], Q[n - 1, 1] - Q[n - 2, 1]
            if dx * ux + dy * uy < 0 and math.hypot(dx, dy) < 0.12:
                if last and n > 2:
                    n -= 1
                elif not last:
                    continue
        Q[n, 0], Q[n, 1] = R[k, 0], R[k, 1]
        n += 1
    S = np.zeros(n)
    for k in range(1, n):
        S[k] = S[k - 1] + math.hypot(Q[k, 0] - Q[k - 1, 0], Q[k, 1] - Q[k - 1, 1])
    m = max(1, int(round(S[n - 1] / 0.05)))
    out, j = np.empty((m + 1, 2)), 0
    for k in range(m + 1):
        s = S[n - 1] * k / m
        while j < n - 2 and S[j + 1] < s:
            j += 1
        f = min(1.0, max(0.0, (s - S[j]) / max(S[j + 1] - S[j], 1e-9))) if n > 1 else 0.0
        e = min(j + 1, n - 1)
        out[k, 0], out[k, 1] = Q[j, 0] + (Q[e, 0] - Q[j, 0]) * f, Q[j, 1] + (Q[e, 1] - Q[j, 1]) * f
    return out


@njit(cache=True, nogil=True)
def smooth(R, d, keep=0):
    """Elastic band: every point is pulled between its neighbours and pushed off the walls, all together."""
    R = even(R)
    for it in range(60):
        if it % 15 == 14:
            R = even(R)
        n = R.shape[0]
        S = R.copy()
        for k in range(max(1, keep), n - 1):
            w = min(2, k, n - 1 - k)
            x, y = R[k, 0], R[k, 1]
            ax, ay = (R[k - w, 0] + R[k + w, 0]) / 2 - x, (R[k - w, 1] + R[k + w, 1]) / 2 - y
            gap = ROOM - fine(d, x, y)
            px = py = 0.0
            if gap > 0:
                gx, gy = fine(d, x + 0.05, y) - fine(d, x - 0.05, y), fine(d, x, y + 0.05) - fine(d, x, y - 0.05)
                g = math.hypot(gx, gy)
                if g > 0.02:
                    px, py = gx / g * min(gap, 0.03), gy / g * min(gap, 0.03)
            S[k, 0], S[k, 1] = x + 0.5 * ax + 0.5 * px, y + 0.5 * ay + 0.5 * py
        R = S
    return even(R)


@njit(cache=True, nogil=True)
def blocked(P, S, s, lo):
    for k in range(P.shape[0]):
        if S[k] < s + 0.2:
            continue
        i = idx(P[k, 0], P[k, 1])
        if i < 0:
            return True
        for a in range(-5, 6):
            for b in range(-5, 6):
                j = i + a * GW + b
                if a * a + b * b <= 30 and 0 <= j < CELLS and lo[j] > 1.2:
                    return True
    return False


class Path:
    def __init__(self, P, d, vmax, alat, amax):
        self.P, m = P, len(P)
        seg = np.hypot(*np.diff(P, axis=0).T)
        self.S = np.concatenate(([0.0], np.cumsum(seg)))
        self.L = float(self.S[-1])
        V = np.empty(m)
        for k in range(m):
            a, b, p = P[max(0, k - 4)], P[min(m - 1, k + 4)], P[k]
            u, v = p - a, b - p
            lu, lv = math.hypot(*u), math.hypot(*v)
            kap = abs(math.atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1])) / ((lu + lv) / 2) if lu > 0.02 and lv > 0.02 else 0.0
            V[k] = min(vmax, math.sqrt(alat / (kap + 1e-3)), 0.35 + 5 * max(0.0, fine(d, p[0], p[1]) - 0.3))
        # one steady speed through a group of bends instead of a short sprint between them
        n = 7
        E = np.pad(V, n, 'edge')
        lo = np.array([E[k:k + 2 * n + 1].min() for k in range(m)])
        V = np.convolve(np.pad(lo, n, 'edge'), np.ones(2 * n + 1) / (2 * n + 1), 'valid')
        V[-1] = 0
        for k in range(m - 2, -1, -1):
            V[k] = min(V[k], math.sqrt(V[k + 1] ** 2 + 2 * 0.7 * amax * seg[k]))
        self.V, self.s, self.v, self.a, self.yaw = V, 0.0, 0.0, 0.0, None

    def at(self, s):
        """Position, direction, allowed speed."""
        s = min(max(s, 0.0), self.L)
        if len(self.S) < 2:
            return self.P[0], np.zeros(2), 0.0
        a = min(int(np.searchsorted(self.S, s, side='right')) - 1, len(self.S) - 2)
        l = max(self.S[a + 1] - self.S[a], 1e-9)
        f, e = (s - self.S[a]) / l, self.P[a + 1] - self.P[a]
        c, h = self.P[max(0, a - 1)], self.P[min(len(self.P) - 1, a + 2)]  # direction over 15 cm: no steps between points
        g = h - c
        n = math.hypot(*g)
        return self.P[a] + e * f, (g / n if n > 1e-6 else e / l), max(self.V[a] + (self.V[a + 1] - self.V[a]) * f, 0.08 if self.L - s > 0.02 else 0.0)

    def blocked(self, lo):
        return bool(blocked(self.P, self.S, self.s, lo))


class Planner:
    def __init__(self, slam, vmax, alat, amax):
        self.s, self.lim, self.panels = slam, (vmax, alat, amax), []
        self.d, self.g, self.par = np.zeros(CELLS, np.float32), np.full(CELLS, INF, np.int32), np.full(CELLS, -1, np.int32)

    def clearance(self):
        occ = self.s.lo > 0.6
        for a, b, c, e in self.panels:  # a panel seen in part is solid for its full 1 m
            for k in range(26):
                i = idx(a + (c - a) * k / 25, b + (e - b) * k / 25)
                if i >= 0:
                    occ[i] = True
        room(occ, self.d)

    def flood(self, x, y):
        self.clearance()
        s = idx(x, y)
        if s >= 0:
            self.g, self.par = flood(self.s.lo, self.d, s, min(HARD, max(0.2, float(self.d[s]) - 0.03)))

    def los(self, x0, y0, x1, y1, clear=0.0):
        return bool(los(self.s.lo, self.d, x0, y0, x1, y1, clear))

    def near(self, x, y, r=0.15):
        q = near(self.g, self.d, x, y, r)
        return q if q[2] < 1e9 else None

    def path(self, x0, y0, x1, y1, lead=()):
        """lead: the piece of the old way that is still flown before turning off, so that a new plan never kinks."""
        i = idx(x1, y1)
        if i < 0 or self.g[i] >= INF:
            return None
        P = [(x1, y1)]
        while self.par[i] >= 0:
            i = self.par[i]
            P.append(((i % GW + 0.5) * RES - OX, (i // GW + 0.5) * RES - OY))
        P.reverse()
        P[0] = (x0, y0)
        if len(P) == 1:  # already there: a route of (almost) no length, so that the drone still turns and looks
            P.append((x1, y1))
        Q, a = [P[0]], 0
        while a < len(P) - 1:
            b = min(len(P) - 1, a + 60)
            while b > a + 1 and not self.los(*P[a], *P[b], ROOM):
                b -= 1
            Q.append(P[b])
            a = b
        R = [tuple(q) for q in lead] + [Q[0]]
        for (a, b), (c, e) in zip(Q, Q[1:]):
            m = max(1, round(math.hypot(c - a, e - b) / 0.05))
            R += [(a + (c - a) * t / m, b + (e - b) * t / m) for t in range(1, m + 1)]
        return Path(smooth(np.array(R, float), self.d, min(3, len(lead))), self.d, *self.lim)

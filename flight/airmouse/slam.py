"""2D laser map and position. The map lives in the arena frame: x right, y into the maze, metres.

Each scan is matched to the map, to the arena's 1 m wall grid, and to the predicted motion, all in one solve.
"""
import math

import numpy as np
from numba import njit

RES, GW, GH, OX, OY, N = 0.05, 380, 400, 2.0, 3.0, 15
CELLS = GW * GH


@njit(cache=True, nogil=True)
def idx(x, y):
    i, j = int(math.floor((x + OX) / RES)), int(math.floor((y + OY) / RES))
    return -1 if i < 2 or j < 2 or i >= GW - 2 or j >= GH - 2 else j * GW + i


@njit(cache=True, nogil=True)
def solve3(H, b):
    a, e, i, B, C, F = H[0, 0], H[1, 1], H[2, 2], H[0, 1], H[0, 2], H[1, 2]
    A1, A2, A3 = e * i - F * F, C * F - B * i, B * F - C * e
    d = a * A1 + B * A2 + C * A3
    return ((A1 * b[0] + A2 * b[1] + A3 * b[2]) / d, (A2 * b[0] + (a * i - C * C) * b[1] + (B * C - a * F) * b[2]) / d,
            (A3 * b[0] + (B * C - a * F) * b[1] + (a * e - B * B) * b[2]) / d)


@njit(cache=True, nogil=True)
def line_at(q, i0, x, y, mx, my, cn, lo):
    """Fit a line to mapped wall points near (x, y) in one viewing layer. Returns ok, nx, ny, distance."""
    o, best, bi = q * CELLS, 1.0, -1
    for a in range(-2, 3):
        for e in range(-2, 3):
            i = i0 + a * GW + e
            if cn[o + i] and lo[i] > 0.6:
                d = (mx[o + i] - x) ** 2 + (my[o + i] - y) ** 2
                if d < best:
                    best, bi = d, i
    if bi < 2 * GW + 2 or bi >= CELLS - 2 * GW - 2:
        return False, 0.0, 0.0, 9.0
    ox, oy, k, sx, sy, xx, xy, yy = float(mx[o + bi]), float(my[o + bi]), 0, 0.0, 0.0, 0.0, 0.0, 0.0
    for a in range(-2, 3):
        for e in range(-2, 3):
            i = bi + a * GW + e
            if cn[o + i] and lo[i] > 0.6:
                u, v = mx[o + i] - ox, my[o + i] - oy
                k += 1
                sx += u
                sy += v
                xx += u * u
                xy += u * v
                yy += v * v
    if k < 3:
        return False, 0.0, 0.0, 9.0
    sx, sy = sx / k, sy / k
    xx, xy, yy = xx / k - sx * sx, xy / k - sx * sy, yy / k - sy * sy
    tr, dd = xx + yy, math.sqrt(max(0.0, (xx - yy) ** 2 / 4 + xy * xy))
    if tr / 2 - dd > 0.12 * (tr / 2 + dd):  # corner or blob, not a wall
        return False, 0.0, 0.0, 9.0
    an = 0.5 * math.atan2(2 * xy, xx - yy)
    nx, ny = -math.sin(an), math.cos(an)
    return True, nx, ny, nx * (ox + sx - x) + ny * (oy + sy - y)


@njit(cache=True, nogil=True)
def match(P, px, py, mx, my, cn, lo, use_map, sxy, syaw, s_map, s_grid):
    """P: x, y, view x, view y. Returns dx, dy, dyaw, wall points used, grid points used, weakest-direction information."""
    dx = dy = dt = weak = 0.0
    used = ug = 0
    for it in range(8):
        H, b, used, ug = np.zeros((3, 3)), np.zeros(3), 0, 0
        c, s, lim = math.cos(dt), math.sin(dt), (0.2 if it < 2 else 0.1)
        for n in range(P.shape[0]):
            rx, ry = P[n, 0] - px, P[n, 1] - py
            X, Y = c * rx - s * ry, s * rx + c * ry
            x, y = px + dx + X, py + dy + Y
            if use_map:
                i0 = idx(x, y)
                if i0 >= 0:
                    # Panels are 5 cm thick: the two faces are kept apart by the side they are seen from.
                    ux, uy = c * P[n, 2] - s * P[n, 3], s * P[n, 2] + c * P[n, 3]
                    q0 = (1 if ux > 0 else 0) + (2 if uy > 0 else 0)
                    for q in (q0, q0 ^ 2, q0 ^ 1):
                        ok, nx, ny, r = line_at(q, i0, x, y, mx, my, cn, lo)
                        if not ok or (q != q0 and ((q ^ q0) == 2) != (abs(nx) > abs(ny))):
                            continue
                        if abs(r) < lim:
                            w = 1 / (1 + (r / 0.03) ** 2) / (s_map * s_map)
                            J = (nx, ny, -nx * Y + ny * X)
                            used += 1
                            for e in range(3):
                                b[e] += w * J[e] * r
                                for f in range(3):
                                    H[e, f] += w * J[e] * J[f]
                        break
            ex, ey = x - round(x), y - round(y)  # walls stand on whole metres
            ax, ay = abs(ex), abs(ey)
            if s_grid > 0 and min(ax, ay) < 0.15 and max(ax, ay) > 0.2 and -0.3 < x < N + 0.3 and -0.3 < y < N + 0.3:
                nx, ny = (1.0, 0.0) if ax < ay else (0.0, 1.0)
                # the laser sees a face, half a panel in front of the grid line
                half = 0.025 * (-1 if (P[n, 2] if nx else P[n, 3]) > 0 else 1)
                r = half - (ex if nx else ey)
                w = 1 / (1 + (r / 0.08) ** 2) / (s_grid * s_grid)
                J = (nx, ny, -nx * Y + ny * X)
                ug += 1
                for e in range(3):
                    b[e] += w * J[e] * r
                    for f in range(3):
                        H[e, f] += w * J[e] * J[f]
        weak = (H[0, 0] + H[1, 1]) / 2 - math.hypot((H[0, 0] - H[1, 1]) / 2, H[0, 1])
        H[0, 0] += 1 / sxy ** 2  # predicted motion: holds the direction the walls cannot show
        H[1, 1] += 1 / sxy ** 2
        H[2, 2] += 1 / syaw ** 2
        b[0] -= dx / sxy ** 2
        b[1] -= dy / sxy ** 2
        b[2] -= dt / syaw ** 2
        d = solve3(H, b)
        dx, dy, dt = dx + d[0], dy + d[1], dt + d[2]
        if abs(d[0]) + abs(d[1]) + abs(d[2]) < 2e-4:
            break
    return dx, dy, dt, used, ug, weak


@njit(cache=True, nogil=True)
def off_grid(P):
    """How far all visible walls stand beside the 1 m grid, in one common step: x, y, and how sure (0 = cannot tell).
    P: x, y, view x, view y in scan order."""
    c, s, n, out = np.zeros(2), np.zeros(2), np.zeros(2), np.zeros(4)
    for k in range(P.shape[0] - 2):
        dx, dy = P[k + 2, 0] - P[k, 0], P[k + 2, 1] - P[k, 1]
        L = math.hypot(dx, dy)
        if L < 0.02 or L > 0.45:
            continue
        a = 0 if abs(dx) < 0.25 * L else 1 if abs(dy) < 0.25 * L else -1  # wall across x, or across y
        if a < 0:
            continue
        half = 0.025 * (-1 if P[k + 1, 2 + a] > 0 else 1)
        q = 2 * math.pi * (P[k + 1, a] - half)
        c[a] += L * math.cos(q)
        s[a] += L * math.sin(q)
        n[a] += L
    for a in range(2):
        if n[a] > 0.8:  # metres of wall seen
            r = math.hypot(c[a], s[a]) / n[a]
            out[a], out[2 + a] = math.atan2(s[a], c[a]) / (2 * math.pi), r
    return out


@njit(cache=True, nogil=True)
def purge(lo, cn):
    """Forget mapped wall points that do not stand on the 1 m grid."""
    for i in range(CELLS):
        if lo[i] > 0:
            x, y = (i % GW + 0.5) * RES - OX, (i // GW + 0.5) * RES - OY
            if abs(x - round(x)) > 0.1 and abs(y - round(y)) > 0.1:
                lo[i] = 0.0
                for q in range(4):
                    cn[q * CELLS + i] = 0


@njit(cache=True, nogil=True)
def insert(R, n, st, mx, my, cn, lo):
    """R: ox, oy, x, y of every return."""
    for k in range(R.shape[0]):
        ox, oy, x, y = R[k]
        i = idx(x, y)
        if i < 0:
            continue
        j = i + CELLS * ((1 if x > ox else 0) + (2 if y > oy else 0))
        w = min(int(cn[j]), 25)
        mx[j], my[j] = (mx[j] * w + x) / (w + 1), (my[j] * w + y) / (w + 1)
        if cn[j] < 60000:
            cn[j] += 1
        if st[i] != n:
            st[i] = n
            lo[i] = min(6.0, lo[i] + 0.9)
    for k in range(R.shape[0]):
        ox, oy, x, y = R[k]
        L = math.hypot(x - ox, y - oy)
        if L < 0.05:
            continue
        ux, uy, t, L = (x - ox) / L, (y - oy) / L, 0.0, L - 0.06
        while t < L:
            i = idx(ox + ux * t, oy + uy * t)
            t += RES * 0.9
            if i < 0:
                break
            if st[i] == n or st[i] == -n:
                continue
            st[i] = -n
            lo[i] = max(-4.0, lo[i] - 0.22)  # gentle, so thin wall ends survive


@njit(cache=True, nogil=True)
def edge(lo, x0, y0, x1, y1):
    nx, ny, wall, opened = y1 - y0, x0 - x1, 0, 0
    for k in range(13):
        t = 0.17 + 0.66 * k / 12
        X, Y, occ, fr, m = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, False, 0, 0
        for h in range(-3, 4):
            i = idx(X + nx * h * 0.04, Y + ny * h * 0.04)
            if i < 0:
                continue
            m += 1
            if lo[i] > 0.6:
                occ = True
            elif lo[i] < -0.3:
                fr += 1
        if occ:
            wall += 1
        elif fr >= m - 1:
            opened += 1
    return 1 if wall >= 5 else 0 if opened >= 6 else -1


@njit(cache=True, nogil=True)
def grid_map(lo):
    h, v = np.empty((N + 1, N), np.int8), np.empty((N, N + 1), np.int8)
    for a in range(N + 1):
        for b in range(N):
            h[a, b] = edge(lo, b, a, b + 1, a)
            v[b, a] = edge(lo, a, b, a, b + 1)
    return h, v


class Slam:
    def __init__(self):
        self.lo, self.st, self.sn = np.zeros(CELLS, np.float32), np.zeros(CELLS, np.int32), 0
        self.mx, self.my, self.cn = np.zeros(4 * CELLS, np.float32), np.zeros(4 * CELLS, np.float32), np.zeros(4 * CELLS, np.uint16)
        self.miss, self.fails, self.why, self.settled, self.align = 0, 0, '', 0, 0
        self.slip, self.doubt, self.repairs = None, 0, 0

    def update(self, rays, px, py, learn=True):
        """rays: ox, oy, x, y in the predicted frame; px, py: drone position at the end of the scan.
        Returns (dx, dy, dyaw, information) or None when the scan does not fit."""
        P = np.column_stack((rays[:, 2:4], rays[:, 2:4] - rays[:, 0:2]))
        if self.sn == 0:  # still on the pad: line up with the arena's front wall before mapping anything
            dx, dy, dt, _, ug, _ = match(P, px, py, self.mx, self.my, self.cn, self.lo, False, 0.05, 0.05, 0.06, 0.1)
            self.align += 1
            if ug < 25 or math.hypot(dx, dy) > 0.15 or abs(dt) > 0.1:
                self.why = f'pad alignment: {ug} grid points, {dx:.2f} {dy:.2f} {dt:.3f}'
                return None
            self.settled = self.settled + 1 if math.hypot(dx, dy) < 0.02 and abs(dt) < 0.008 else 0
            if self.settled >= 4:
                self.apply(rays, px, py, dx, dy, dt)
            return dx, dy, dt, 1e4
        loose = self.miss > 3
        dx, dy, dt, used, ug, weak = match(P, px, py, self.mx, self.my, self.cn, self.lo, True, 0.1 if loose else 0.03, 0.03 if loose else 0.012, 0.06, 0.12)
        good = used >= min(40, 0.3 * len(P)) and math.hypot(dx, dy) <= (0.3 if loose else 0.2) and abs(dt) <= 0.08
        fixed = self.repair(P, px, py, *((dx, dy, dt) if good else (0.0, 0.0, 0.0)))
        if fixed:
            dx, dy = fixed
            dt = dt if good else 0.0
            self.miss, self.repairs = 0, self.repairs + 1
            purge(self.lo, self.cn)
            self.apply(rays, px, py, dx, dy, dt, learn)
            return dx, dy, dt, 1e4
        if not good:
            self.miss, self.fails = self.miss + 1, self.fails + 1
            self.why = f'{used}/{len(P)} matched, step {dx:.2f} {dy:.2f} {dt:.3f}'
            return None
        self.miss = 0
        self.apply(rays, px, py, dx, dy, dt, learn and self.slip is None)  # in doubt: do not draw
        return dx, dy, dt, weak

    def repair(self, P, px, py, dx, dy, dt):
        """Every wall stands on the 1 m grid. If all walls in view are beside it by the same step, the position has slipped,
        however well the scan fits a map that was drawn with the slip. Two scans in a row must agree."""
        c, s = math.cos(dt), math.sin(dt)
        X, Y = P[:, 0] - px, P[:, 1] - py
        Q = np.column_stack((px + dx + c * X - s * Y, py + dy + s * X + c * Y, c * P[:, 2] - s * P[:, 3], s * P[:, 2] + c * P[:, 3]))
        gx, gy, rx, ry = off_grid(Q)
        g = (gx if rx > 0.9 else 0.0, gy if ry > 0.9 else 0.0)
        if max(abs(g[0]), abs(g[1])) < 0.09:
            self.slip = None
            return None
        old, self.slip = self.slip, g
        if old is None or math.dist(old, g) > 0.06:
            return None
        self.slip = None
        return dx - g[0], dy - g[1]

    def apply(self, rays, px, py, dx, dy, dt, learn=True):
        c, s = math.cos(dt), math.sin(dt)
        for k in (0, 2):
            a, b = rays[:, k] - px, rays[:, k + 1] - py
            rays[:, k], rays[:, k + 1] = px + dx + c * a - s * b, py + dy + s * a + c * b
        if not learn:
            return
        self.sn += 1
        insert(rays, self.sn, self.st, self.mx, self.my, self.cn, self.lo)

    def grid(self):
        return grid_map(self.lo)

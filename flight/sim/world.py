"""The true maze and the true aircraft. Only the simulator sees this. Frame: x right, y into the maze, z up (metres)."""
import json
import math
from pathlib import Path

import numpy as np
from numba import njit

G = 9.80665
GO = 4            # grid cells start at -GO metres
GN = 24           # cells per side


class World:
    def __init__(self, seed):
        m = json.loads((Path(__file__).parent / 'mazes' / f'{seed}.json').read_text())
        self.seed, self.h, self.v = seed, np.array(m['h']), np.array(m['v'])
        self.pad, self.survivors = m['pad'], m['survivors']
        self.B = np.array([b['b'] for b in m['boxes']], float)
        self.person = np.array([b['p'] for b in m['boxes']], np.int32)
        self.torso = np.array([b['t'] for b in m['boxes']], np.int32)
        self.clutter = np.array([b['c'] for b in m['boxes']], np.int32)
        cells = [[] for _ in range(GN * GN)]
        for i, b in enumerate(self.B):
            for y in range(max(0, math.floor(b[1]) + GO), min(GN - 1, math.floor(b[4]) + GO) + 1):
                for x in range(max(0, math.floor(b[0]) + GO), min(GN - 1, math.floor(b[3]) + GO) + 1):
                    cells[y * GN + x].append(i)
        self.cs = np.cumsum([0] + [len(c) for c in cells]).astype(np.int32)
        self.ci = np.array([i for c in cells for i in c], np.int32)

    def ray(self, o, d, far):
        return ray(self.B, self.cs, self.ci, o[0], o[1], o[2], d[0], d[1], d[2], far)


@njit(cache=True, nogil=True)
def ray(B, cs, ci, ox, oy, oz, dx, dy, dz, far):
    """Nearest hit along a unit direction. Returns (distance, box index); -1 nothing, -2 floor. The roof is a net."""
    best, hit = far, -1
    if dz < -1e-9 and -oz / dz < best:
        best, hit = -oz / dz, -2
    dx = dx if abs(dx) > 1e-12 else 1e-12
    dy = dy if abs(dy) > 1e-12 else 1e-12
    dz = dz if abs(dz) > 1e-12 else 1e-12
    ix, iy, iz = 1 / dx, 1 / dy, 1 / dz
    cx, cy = int(math.floor(ox)) + GO, int(math.floor(oy)) + GO
    sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
    tx = ((cx - GO + (1 if dx > 0 else 0)) - ox) * ix
    ty = ((cy - GO + (1 if dy > 0 else 0)) - oy) * iy
    t0 = 0.0
    while t0 < best and 0 <= cx < GN and 0 <= cy < GN:
        c = cy * GN + cx
        for k in range(cs[c], cs[c + 1]):
            i = ci[k]
            a, b = (B[i, 2] - oz) * iz, (B[i, 5] - oz) * iz
            if a > b:
                a, b = b, a
            p, q = (B[i, 0] - ox) * ix, (B[i, 3] - ox) * ix
            if p > q:
                p, q = q, p
            a, b = max(a, p), min(b, q)
            p, q = (B[i, 1] - oy) * iy, (B[i, 4] - oy) * iy
            if p > q:
                p, q = q, p
            a, b = max(a, p), min(b, q)
            if a <= b and 0 <= a < best:
                best, hit = a, i
        if tx < ty:
            t0 = tx
            tx += abs(ix)
            cx += sx
        else:
            t0 = ty
            ty += abs(iy)
            cy += sy
    return (best, hit) if hit != -1 else (far, -1)


@njit(cache=True, nogil=True)
def clearance(B, cs, ci, x, y, z0, z1):
    best = 1.0
    cx, cy = int(math.floor(x)) + GO, int(math.floor(y)) + GO
    for r in range(max(0, cy - 1), min(GN - 1, cy + 1) + 1):
        for c in range(max(0, cx - 1), min(GN - 1, cx + 1) + 1):
            for k in range(cs[r * GN + c], cs[r * GN + c + 1]):
                b = B[ci[k]]
                if b[5] <= z0 or b[2] >= z1:
                    continue
                best = min(best, math.hypot(max(b[0] - x, 0.0, x - b[3]), max(b[1] - y, 0.0, y - b[4])))
    return best


@njit(cache=True, nogil=True)
def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


@njit(cache=True, nogil=True)
def seed_rng(s):
    np.random.seed(s)


# state: 0:3 p, 3:6 v, 6:10 q, 10:13 w, 13:17 thrust, 17:20 gust, 20 used Wh, 21 power, 22 contacts, 23 in contact,
#        24 worst impact, 25:28 specific force, 28 clearance to walls
NS = 29


@njit(cache=True, nogil=True)
def step(s, thr, dt, A, B, cs, ci, check):
    """A: mass, Ix, Iy, Iz, arm, max thrust, motor tau, torque ratio, prop area, prop eff, avionics W, battery Wh, drag, leg, guard r, gust"""
    mass, arm, tmax = A[0], A[4], A[5]
    # ArduPilot quad X order: 1 front right CCW, 2 rear left CCW, 3 front left CW, 4 rear right CW (body x forward, y left)
    X, Y, S = (1, -1, 1, -1), (-1, 1, 1, -1), (1, 1, -1, -1)
    T = tx = ty = tz = 0.0
    pw, sag = A[10], 1 - 0.12 * s[20] / A[11]
    for i in range(4):
        s[13 + i] += (min(max(thr[i], 0.0), 1.0) * tmax * sag * sag - s[13 + i]) * dt / A[6]
        f = s[13 + i]
        T += f
        tx += Y[i] * arm * f
        ty -= X[i] * arm * f
        tz -= S[i] * A[7] * f
        pw += max(f, 0.0) ** 1.5 / math.sqrt(2 * 1.2 * A[8]) / A[9]
    s[21] = pw
    s[20] += pw * dt / 3600
    R = rot(s[6:10])
    amp = A[15] * (0.25 + 0.35 * (1 - min(max(s[28] / 0.5, 0.0), 1.0))) if T > 2 else 0.0
    a = np.zeros(3)
    for k in range(3):
        s[17 + k] += -s[17 + k] * dt / 0.4 + amp * math.sqrt(2 * dt / 0.4) * np.random.normal()
        a[k] = (R[k, 2] * T - A[12] * s[3 + k]) / mass + (s[17 + k] if T > 2 else 0.0)
    a[2] -= G
    pen = A[13] - s[2]
    if pen > 0:  # legs on the floor
        a[2] += pen * 900 - s[5] * 45
        a[0] -= s[3] * 25
        a[1] -= s[4] * 25
        for k in range(3):
            s[10 + k] *= 1 - 40 * dt
        # legs also hold it level
        tx += -8.0 * R[2, 1] * pen / 0.01
        ty += 8.0 * R[2, 0] * pen / 0.01
    wx, wy, wz = s[10], s[11], s[12]
    s[10] += (tx - (A[3] - A[2]) * wy * wz) / A[1] * dt
    s[11] += (ty - (A[1] - A[3]) * wx * wz) / A[2] * dt
    s[12] += (tz - (A[2] - A[1]) * wx * wy) / A[3] * dt
    for k in range(3):
        s[3 + k] += a[k] * dt
        s[k] += s[3 + k] * dt
    a[2] += G
    for k in range(3):
        s[25 + k] = R[0, k] * a[0] + R[1, k] * a[1] + R[2, k] * a[2]
    w, x, y, z = s[6:10].copy()
    hx, hy, hz = s[10] * dt / 2, s[11] * dt / 2, s[12] * dt / 2
    s[6], s[7], s[8], s[9] = w - x * hx - y * hy - z * hz, x + w * hx + y * hz - z * hy, y + w * hy + z * hx - x * hz, z + w * hz + x * hy - y * hx
    s[6:10] /= math.sqrt((s[6:10] ** 2).sum())
    if check:
        best = 1.0
        for i in range(4):
            px, py = X[i] * arm, Y[i] * arm
            ox, oy, oz = R[0, 0] * px + R[0, 1] * py, R[1, 0] * px + R[1, 1] * py, R[2, 0] * px + R[2, 1] * py
            best = min(best, clearance(B, cs, ci, s[0] + ox, s[1] + oy, s[2] + oz - 0.03, s[2] + oz + 0.03) - A[14])
        s[28] = best
        if best <= 0:
            if s[23] == 0:
                s[22] += 1
                s[24] = max(s[24], math.hypot(s[3], s[4]))
            s[23] = 1
            s[3] *= -0.3
            s[4] *= -0.3
        else:
            s[23] = 0


@njit(cache=True, nogil=True)
def scan_ray(B, cs, ci, s, off, ang, far):
    """RPLIDAR: angle in degrees, clockwise seen from above, 0 = forward."""
    R = rot(s[6:10])
    c, n = math.cos(-ang * math.pi / 180), math.sin(-ang * math.pi / 180)
    o = s[0:3] + R[:, 0] * off[0] + R[:, 1] * off[1] + R[:, 2] * off[2]
    d = R[:, 0] * c + R[:, 1] * n
    return ray(B, cs, ci, o[0], o[1], o[2], d[0], d[1], d[2], far)[0]


@njit(cache=True, nogil=True)
def depth_image(B, cs, ci, s, off, pitch, tu, tv, W, H, far):
    """Perfect depth picture (forward distance, 0 = none) and what each pixel hits."""
    R = rot(s[6:10])
    cp, sp = math.cos(pitch), math.sin(pitch)
    f, l, u = R[:, 0] * cp - R[:, 2] * sp, R[:, 1].copy(), R[:, 0] * sp + R[:, 2] * cp
    o = s[0:3] + R[:, 0] * off[0] + R[:, 1] * off[1] + R[:, 2] * off[2]
    Z, I = np.zeros((H, W)), np.full((H, W), -1, np.int32)
    for j in range(H):
        for i in range(W):
            a, b = (1 - 2 * (i + 0.5) / W) * tu, (1 - 2 * (j + 0.5) / H) * tv
            n = math.sqrt(1 + a * a + b * b)
            t, h = ray(B, cs, ci, o[0], o[1], o[2], (f[0] + a * l[0] + b * u[0]) / n, (f[1] + a * l[1] + b * u[1]) / n, (f[2] + a * l[2] + b * u[2]) / n, far)
            if h != -1:
                Z[j, i], I[j, i] = t / n, h
    return Z, I

"""Simulated drone hardware for the real ArduPilot firmware.

ArduPilot runs its own code and sends motor signals here. This returns what the real parts would measure:
  gyro and accelerometer          -> ArduPilot JSON interface
  MTF-01 flow and range           -> MAVLink on a serial port, as the real sensor does
  RPLIDAR A1                      -> its real serial protocol on a virtual serial port
  D455 depth and person detector  -> local socket, replaces the camera driver only
"""
import argparse
import errno
import json
import math
import mmap
import os
import pty
import signal
import socket
import struct
import time
import tty
from collections import deque
from pathlib import Path

import numpy as np
import yaml
from pymavlink.dialects.v20 import common as mav2

from .world import NS, World, depth_image, ray, rot, scan_ray, seed_rng, step

DW, DH = 64, 42
CELL_V = [3.0, 3.6, 3.7, 3.75, 3.8, 3.85, 3.92, 4.0, 4.1, 4.2]  # resting volts of a LiPo cell
CELL_Q = [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.75, 0.9, 1]


class RpLidar:
    """Speaks the RPLIDAR A1 standard-scan protocol on a pseudo terminal."""

    def __init__(self, link, cfg):
        self.m, s = pty.openpty()
        tty.setraw(self.m), tty.setraw(s)
        os.set_blocking(self.m, False)
        link = Path(link)
        link.unlink(missing_ok=True)
        link.symlink_to(os.ttyname(s))
        self.slave, self.cfg, self.scanning, self.buf, self.out = s, cfg, False, b'', bytearray()
        self.ang, self.acc, self.start, self.alive = 0.0, 0.0, True, True

    def commands(self):
        try:
            self.buf += os.read(self.m, 256)
        except OSError as e:
            if e.errno not in (errno.EAGAIN, errno.EIO):
                raise
        while len(self.buf) >= 2:
            if self.buf[0] != 0xA5:
                self.buf = self.buf[1:]
                continue
            c, self.buf = self.buf[1], self.buf[2:]
            if c in (0x25, 0x40):
                self.scanning = False
                self.out.clear()
            elif c == 0x50:
                self.out += b'\xA5\x5A\x14\x00\x00\x00\x04' + bytes([24, 29, 1, 7]) + bytes(16)
            elif c == 0x52:
                self.out += b'\xA5\x5A\x03\x00\x00\x00\x06' + bytes(3)
            elif c == 0x20:
                self.out += b'\xA5\x5A\x05\x00\x00\x40\x81'
                self.scanning, self.start = True, True

    def tick(self, w, s, dt, rng):
        c = self.cfg
        if not self.scanning or not self.alive:
            return
        self.acc += c['samples_per_s'] * dt
        self.acc_t += dt
        while self.acc >= 1:
            self.acc -= 1
            self.ang += 360 * c['hz'] / c['samples_per_s']
            if self.ang >= 360:
                self.ang -= 360
                self.start = True
            t = scan_ray(w.B, w.cs, w.ci, s, np.array(c['offset']), self.ang + c['yaw_deg'], c['max_m'] + 1)
            if self.body and abs(self.ang - 180 - 12 * math.sin(1.3 * self.acc_t)) < 38 and s[2] > 0.5:  # the person carrying the drone, behind it
                t = min(t, 0.42 + 0.05 * math.sin(0.9 * self.acc_t) + 0.1 * (abs(self.ang - 180) / 38) ** 2)
            d = 0.0
            if c['min_m'] < t < c['max_m'] and rng.random() > 0.01:
                d = t + rng.normal() * (0.008 + 0.005 * t)
            q, st = (15 if d else 0), int(self.start)
            self.start = False
            a = int(self.ang * 64) & 0x7FFF
            self.out += struct.pack('<BBBH', q << 2 | (1 - st) << 1 | st, (a & 0x7F) << 1 | 1, a >> 7, int(d * 4000))

    def flush(self):
        if self.out:
            try:
                n = os.write(self.m, bytes(self.out[:2048]))
                del self.out[:n]
            except BlockingIOError:
                if len(self.out) > 20000:
                    self.out.clear()


class Mtf01:
    """MicoAir MTF-01 in its ArduPilot MAVLink mode: OPTICAL_FLOW and DISTANCE_SENSOR."""

    def __init__(self, port):
        self.port, self.sock, self.alive, self.next_try = port, None, True, 0
        self.mav = mav2.MAVLink(None, srcSystem=1, srcComponent=158)

    def send(self, s, w, t, rng, ms):
        if not self.alive:
            return
        if self.sock is None:
            if time.monotonic() < self.next_try:
                return
            self.next_try = time.monotonic() + 0.5
            try:
                self.sock = socket.create_connection(('127.0.0.1', self.port), 0.05)
                self.sock.setblocking(False)
                self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                self.sock = None
                return
        R = rot(s[6:10])
        o = s[0:3] + R @ np.array([-0.05, 0.0, -0.05])
        rngm = ray(w.B, w.cs, w.ci, *o, *(-R[:, 2]), 9.0)[0]
        v = R.T @ s[3:6]
        good = 0.02 < rngm < 8
        d = max(rngm, 0.03)
        # firmware convention, body x forward / y right
        fx = v[1] / d + s[10] + rng.normal() * 0.03
        fy = v[0] / d - s[11] + rng.normal() * 0.03
        fx, fy = math.cos(self.turn) * (fx - s[10]) - math.sin(self.turn) * (fy + s[11]) + s[10], math.sin(self.turn) * (fx - s[10]) + math.cos(self.turn) * (fy + s[11]) - s[11]
        msgs = [self.mav.optical_flow_encode(ms * 1000, 0, int(np.clip(fx * 50, -32000, 32000)), int(np.clip(fy * 50, -32000, 32000)), 0, 0, 150 if good and rngm > 0.08 else 0, rngm),
                self.mav.distance_sensor_encode(ms, 1, 800, int(np.clip((rngm + rng.normal() * 0.01) * 100, 1, 900)), 0, 0, 25, 0)]
        try:
            self.sock.setblocking(False)
            self.sock.sendall(b''.join(m.pack(self.mav) for m in msgs))
            self.sock.recv(4096)
        except BlockingIOError:
            pass
        except OSError:
            self.sock = None


class Camera:
    """Depth picture plus a stand-in person detector. Rates are assumptions until a real network is tested."""
    HIT, FULL, MIN, FALSE = 0.85, 25, 8, 0.03

    def __init__(self, port, cfg):
        self.addr, self.cfg, self.q, self.alive = str(port), cfg, deque(), True
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)  # this Ubuntu drops big network packets, even local ones
        self.sock.setblocking(False)

    def shoot(self, s, w, t, rng):
        c = self.cfg
        Z, I = depth_image(w.B, w.cs, w.ci, s, np.array(c['offset'], float), math.radians(c['pitch_deg']), math.tan(math.radians(c['hfov_deg'] / 2)), math.tan(math.radians(c['vfov_deg'] / 2)), DW, DH, 8.0)
        ok = (Z >= c['min_m']) & (Z < c['max_m'])
        D = np.where(ok, Z + rng.normal(size=Z.shape) * Z * Z * 0.2 / (447 * 0.095), 0)
        dets = []
        ids = np.where(I >= 0, w.person[np.maximum(I, 0)], 0)
        for p in np.unique(ids[ids > 0]):
            m = ids == p
            n = int(m.sum())
            if n < self.MIN or rng.random() > self.HIT * min(n / self.FULL, 1):
                continue
            tor = m & (w.torso[np.maximum(I, 0)] == 1)
            dets.append(self.box(m) + (self.mid(tor) if tor.sum() >= 5 else (-1.0, -1.0)) + (0.8,))
        cl = np.where(I >= 0, w.clutter[np.maximum(I, 0)], 0)
        for i in np.unique(I[cl > 0]):
            m = I == i
            if m.sum() >= self.MIN and rng.random() < self.FALSE:
                dets.append(self.box(m) + self.mid(m) + (0.55,))
        self.q.append((t + 0.07, 1000.0 + t, D, dets))

    @staticmethod
    def box(m):
        j, i = np.nonzero(m)
        return (i.min() / DW, j.min() / DH, (i.max() + 1) / DW, (j.max() + 1) / DH)

    @staticmethod
    def mid(m):
        j, i = np.nonzero(m)
        return ((i.mean() + 0.5) / DW, (j.mean() + 0.5) / DH)

    def flush(self, t):
        while self.q and self.q[0][0] <= t:  # processing delay of the real pipeline
            _, stamp, D, dets = self.q.popleft()
            if self.alive:
                b = struct.pack('<dBBB', stamp, DW, DH, len(dets)) + (D * 1000).astype('<u2').tobytes() + b''.join(struct.pack('<7f', *d) for d in dets)
                try:
                    self.sock.sendto(b, self.addr)
                except OSError:
                    pass  # nobody is listening yet


def walk(s, h, t, dt):
    """Somebody carries the drone along a path: uneven speed, a little tilt."""
    P = h['path']
    while len(P) > 1 and np.hypot(*(P[0] - s[:3])[:2]) < 0.12:
        P.pop(0)
    d = P[0] - s[:3]
    n = np.hypot(d[0], d[1])
    want = np.array([d[0] / max(n, 1e-6), d[1] / max(n, 1e-6), 0.0]) * min(0.45 + 0.12 * math.sin(1.1 * t), 1.5 * n)
    want[2] = np.clip(d[2], -0.4, 0.4)
    a = np.clip((want - h['v']) / 0.35, -1.5, 1.5)
    h['v'] = h['v'] + a * dt
    s[:3] += h['v'] * dt
    s[3:6] = h['v']
    yr = np.clip(2 * ((math.atan2(d[1], d[0]) - h['yaw'] + math.pi) % (2 * math.pi) - math.pi), -0.8, 0.8) if n > 0.15 and s[2] > 0.8 else 0.0
    h['yaw'] += yr * dt
    r, p = 0.05 * math.sin(2.1 * t), 0.04 * math.sin(1.7 * t + 1)
    wr, wp = (r - h['rp'][0]) / dt, (p - h['rp'][1]) / dt
    if abs(wr) > 1 or abs(wp) > 1:
        wr = wp = 0.0
    h['rp'] = (r, p)
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(h['yaw'] / 2), math.sin(h['yaw'] / 2)
    s[6:10] = cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy
    s[10:13] = wr, wp, yr
    s[13:17] = 0
    s[25:28] = rot(s[6:10]).T @ (a + np.array([0, 0, 9.81]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--maze', default='0')
    ap.add_argument('--instance', type=int, default=0)
    ap.add_argument('--config', default=str(Path(__file__).parents[1] / 'config' / 'drone.yaml'))
    ap.add_argument('--out', default='/tmp/airmouse0')
    ap.add_argument('--seed', type=int, default=None)
    a = ap.parse_args()
    C = yaml.safe_load(open(a.config))
    F, out = C['airframe'], Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    open(out / 'clock', 'r+b' if (out / 'clock').exists() else 'wb').write(struct.pack('<d', 1000.0))
    seed = a.seed if a.seed is not None else int(a.maze) if a.maze.isdigit() else 1
    w, rng, k = World(a.maze), np.random.default_rng(seed + 5), a.instance
    seed_rng(seed)
    A = np.array([F['mass_kg'], *F['inertia'], F['arm_m'], F['motor_max_thrust_n'], F['motor_tau_s'], F['torque_ratio'], F['prop_area_m2'], F['prop_efficiency'], F['avionics_w'], F['battery_wh'], F['drag'], F['leg_m'], F['guard_radius_m'], F['gust']], float)
    s = np.zeros(NS)
    yaw = math.pi / 2 + rng.normal() * math.radians(1.2)  # put down by hand: a few cm and degrees off
    s[0], s[1], s[2] = w.pad[0] + rng.normal() * 0.015, w.pad[1] + rng.normal() * 0.015, F['leg_m']
    s[6], s[9], s[28] = math.cos(yaw / 2), math.sin(yaw / 2), 1.0
    gb, ab = rng.normal(size=3) * 0.004, rng.normal(size=3) * 0.05
    fc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fc.bind(('127.0.0.1', 9002 + 10 * k))
    fc.settimeout(0.5)
    ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ctl.bind(('127.0.0.1', 19004 + 10 * k))
    ctl.setblocking(False)
    lidar, flow, cam = RpLidar(out / 'lidar', C['lidar']), Mtf01(5764 + 10 * k), Camera(out / 'camera', C['camera'])
    log = open(out / 'truth.jsonl', 'w', buffering=1)
    t, n, last, crashed, dead, busy, t0, slow = 0.0, 0, -1, 0, False, 0.0, None, 0
    hand, flow.turn, lidar.body, lidar.acc_t = None, 0.0, False, 0.0
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    np.set_printoptions(precision=6)
    e = 0.65
    warm = s.copy()  # compile everything before the controller starts
    step(warm, np.zeros(4), 0.0025, A, w.B, w.cs, w.ci, True)
    scan_ray(w.B, w.cs, w.ci, warm, np.array(C['lidar']['offset']), 0.0, 13.0)
    cam.shoot(warm, w, 0.0, rng)
    cam.q.clear()
    clk = mmap.mmap(os.open(out / 'clock', os.O_RDWR), 8)
    base = 1000.0  # simulation clock, seconds
    due = [0.0, 0.01, 0.0]  # flow, camera, truth log
    print('world ready', flush=True)
    while not stop:
        try:
            pkt, addr = fc.recvfrom(256)
        except socket.timeout:
            continue
        b0 = time.perf_counter()
        magic, rate, frame = struct.unpack_from('<HHI', pkt)
        if magic != 18458 or frame == last:
            continue
        last = frame
        if t0 is None:
            t0 = time.monotonic()
        pwm = np.array(struct.unpack_from('<4H', pkt, 8), float)
        x = np.clip((pwm - 1000) / 1000, 0, 1)
        thr = (1 - e) * x + e * x * x
        dt = 1.0 / max(rate, 100)
        n += 1
        if hand:
            walk(s, hand, t, dt)
        else:
            step(s, thr, dt, A, w.B, w.cs, w.ci, n % 4 == 0 and s[2] > 0.15)
        t += dt
        clk[:8] = struct.pack('<d', base + t)
        R = rot(s[6:10])
        # body forward-left-up to ArduPilot forward-right-down; arena x,y,z to east,north,up
        vib = 0.12 if s[13:17].sum() > 2 else 0.01
        g = s[10:13] + gb + rng.normal(size=3) * vib * 0.06
        f = s[25:28] + ab + rng.normal(size=3) * vib * 2
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = -math.asin(max(-1, min(1, -R[2, 0])))
        head = math.atan2(R[0, 0], R[1, 0])
        volts = 6 * np.interp(1 - s[20] / A[11], CELL_Q, CELL_V) - 0.012 * s[21] / 23
        fc.sendto((f'\n{{"timestamp":{t:.6f},"imu":{{"gyro":[{g[0]:.6f},{-g[1]:.6f},{-g[2]:.6f}],"accel_body":[{f[0]:.5f},{-f[1]:.5f},{-f[2]:.5f}]}},'
                   f'"position":[{s[1]:.5f},{s[0]:.5f},{-s[2]:.5f}],"attitude":[{roll:.6f},{pitch:.6f},{head:.6f}],"velocity":[{s[4]:.5f},{s[3]:.5f},{-s[5]:.5f}],'
                   f'"battery":{{"voltage":{volts:.3f},"current":{s[21] / volts:.3f}}}}}\n').encode(), addr)
        lidar.tick(w, s, dt, rng)
        q = max(1, int(rate / 100))
        if n % q == 0:
            lidar.commands()
            lidar.flush()
            cam.flush(t)
            try:
                for key, val in json.loads(ctl.recv(1024)).items():
                    if key == 'battery':
                        s[20] = A[11] * (1 - val)
                    elif key == 'carry':
                        lidar.body = True
                        hand = {'path': [np.array(q, float) for q in val], 'yaw': math.atan2(2 * s[6] * s[9], 1 - 2 * s[9] ** 2), 'v': np.zeros(3), 'rp': (0.0, 0.0)}
                    elif key == 'flow_turn':
                        flow.turn = math.radians(val)
                    elif key == 'push':
                        s[17:20] += np.array(val) / 0.4  # a shove as a real force that fades in 0.4 s: the motion sensors feel it
                    else:
                        {'lidar': lidar, 'flow': flow, 'camera': cam}[key].alive = val
            except BlockingIOError:
                pass
        if t >= due[0]:
            due[0] += 0.02
            flow.send(s, w, t, rng, int(t * 1000))
        if t >= due[1]:
            due[1] += 0.1
            cam.shoot(s, w, t, rng)
        if not crashed and (s[24] > 0.8 or (s[2] > 0.25 and R[2, 2] < 0.4) or s[22] > 25):
            crashed = 1
        busy += time.perf_counter() - b0
        if t >= due[2]:
            due[2] += 0.05
            m = json.dumps({'t': round(t, 3), 'wall': round(base + t, 4), 'p': s[:3].round(4).tolist(), 'v': s[3:6].round(3).tolist(), 'q': s[6:10].round(5).tolist(), 'clear': round(s[28], 3), 'contacts': int(s[22]), 'impact': round(s[24], 2),
                            'crash': crashed, 'soc': round(1 - s[20] / A[11], 4), 'w': round(s[21]), 'thr': s[13:17].round(2).tolist(), 'rate': s[10:13].round(3).tolist(), 'load': round(busy / t, 3), 'lag': round(time.monotonic() - t0 - t, 3)})
            log.write(m + '\n')
    log.close()


if __name__ == '__main__':
    main()

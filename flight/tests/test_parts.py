"""python3 -m unittest discover tests   (seconds; no firmware needed)"""
import json
import math
import os
import pty
import sys
import threading
import time
import tty
import types
import unittest
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))
from airmouse.app import Shape, read_params  # noqa: E402
from airmouse.camera import shrink  # noqa: E402
from airmouse.gcs import Gcs  # noqa: E402
from airmouse.lidar import Lidar  # noqa: E402
from airmouse.link import Series, rotation  # noqa: E402
from airmouse.nav import Height  # noqa: E402
from airmouse.people import People  # noqa: E402
from airmouse.slam import CELLS  # noqa: E402

ROOT = Path(__file__).parents[1]


class Laser(unittest.TestCase):
    def test_reads_scans_and_survives_lost_bytes(self):
        m, s = pty.openpty()
        tty.setraw(m), tty.setraw(s)
        scans, stop = [], []

        def device():
            buf, a, start = b'', 0.0, 1
            while not stop:
                try:
                    os.set_blocking(m, False)
                    buf += os.read(m, 64)
                except BlockingIOError:
                    pass
                if b'\xA5\x50' in buf:
                    os.write(m, b'\xA5\x5A\x14\x00\x00\x00\x04' + bytes([24]) + bytes(19))
                    buf = b''
                elif b'\xA5\x52' in buf:
                    os.write(m, b'\xA5\x5A\x03\x00\x00\x00\x06' + bytes(3))
                    buf = b''
                elif buf.endswith(b'\xA5\x20'):
                    os.write(m, b'\xA5\x5A\x05\x00\x00\x40\x81')
                    n = 0
                    while not stop:
                        out = bytearray()
                        for _ in range(20):
                            q, k = int(a * 64), int((1 + a / 360) * 4000)
                            out += bytes([15 << 2 | (1 - start) << 1 | start, (q & 0x7F) << 1 | 1, q >> 7, k & 255, k >> 8])
                            a, start = a + 1, 0
                            if a >= 360:
                                a, start = 0.0, 1
                        n += 1
                        if n % 37 == 0:
                            del out[11:13]  # USB glitch
                        os.write(m, bytes(out))
                        time.sleep(0.004)
                time.sleep(0.005)
        threading.Thread(target=device, daemon=True).start()
        lid = Lidar(os.ttyname(s), scans.append)
        lid.start()
        t = time.time()
        while len(scans) < 12 and time.time() - t < 8:
            time.sleep(0.05)
        lid.running = False
        stop.append(1)
        self.assertGreaterEqual(len(scans), 12)
        good = [abs(d - (1 + a / 360)) < 0.002 for q in scans for _, a, d in q]
        self.assertGreater(np.mean(good), 0.995)


class Flying(unittest.TestCase):
    def test_height_ignores_person_below(self):
        h, t, z = Height(-0.05), 0.0, []
        for k in range(100):
            t += 0.02
            h.update(t, 1.10, 1.0, 0.0)
        for k in range(600):
            t += 0.02
            under = 0.28 if 200 < k < 300 else 0.0  # someone lying on the floor
            h.update(t, 1.10 - under + 0.01 * math.sin(k), 1.0, 0.0)
            z.append(h.z)
        self.assertLess(max(abs(q - 1.15) for q in z), 0.04)

    def test_height_follows_real_climb(self):
        h, t = Height(-0.05), 0.0
        for k in range(200):
            t += 0.02
            h.update(t, 0.04 + 0.5 * t, 1.0, 0.45)  # speed estimate 10 % wrong
        self.assertLess(abs(h.z - (0.09 + 0.5 * t)), 0.08)

    def fly_height(self, scale, late, hz, seed):
        """Take-off, then cruising over people; the controller's climb speed is wrong by a scale and comes late."""
        r, h, worst, x, z, v, V = np.random.default_rng(seed), Height(-0.05), 0.0, 0.0, 0.09, 0.0, []
        dt = 1 / hz
        for k in range(int(40 * hz)):
            t = k * dt
            want = 0.6 if z < 1.0 and t > 1 else 1.5 * (1.15 - z) if t > 1 else 0.0
            v += (want - v) * min(1, dt / 0.25)
            z, x = z + v * dt, x + (0.6 * dt if t > 6 else 0.0)
            V.append(v)
            body = 0.5 * (abs((x % 3) - 1.5) < 0.25) if t > 6 else 0.0  # someone every 3 m
            h.update(t, max(0.03, z - 0.05 - body + r.normal() * 0.01), 1.0, scale * V[max(0, k - int(late * hz))], (x, 0.0))
            if t > 5:
                worst = max(worst, abs(h.z - z))
        return worst

    def test_height_is_never_fooled_at_take_off(self):
        """Once the climb itself was taken for an object below, and the drone flew half a metre too low."""
        for scale in (0.5, 0.8, 1.0, 1.3):
            for late in (0.0, 0.2, 0.4):
                for hz in (20, 50):
                    self.assertLess(self.fly_height(scale, late, hz, 7), 0.1, (scale, late, hz))

    def test_height_over_real_body_shapes(self):
        """Legs, body and head have different heights. The drone holds the estimated height, so an error moves the drone."""
        lying, sitting = [(0, .2, .2), (.23, .73, .22), (.73, 1.53, .15)], [(0, .11, .42), (.11, .37, .58), (.15, .33, .83), (.37, .9, .16)]
        shapes, dt, low, wrong = [lying, sitting, [(0, .4, .1)], [(0, .45, .3)]], 0.04, 0.0, []
        for seed in range(12):
            r, h = np.random.default_rng(seed), Height(-0.05)
            z, v, vz, w, x = 0.09, 0.0, 0.0, 0.0, 0.0
            people = [(3 + 2.6 * i, shapes[r.integers(4)], r.random() < 0.5) for i in range(12)]
            for k in range(1200):
                t = k * dt
                up = min(0.6, max(-0.5, 1.5 * (1.15 - (h.z or 0.09)))) if t > 1 else 0.0
                w += -w / 0.6 * dt + 0.25 * math.sqrt(2 * dt / 0.6) * r.normal()
                v = max(-0.6, min(0.7, v + (4 * (up - vz) + w) * dt * 0.9))
                z = max(0.09, z + v * dt)
                x += 0.6 * dt if t > 7 and t % 9 < 7.5 else 0.0
                vz += (v - vz) * min(1, dt / 0.15) + r.normal() * 0.01
                top = max([q for px, P, back in people for a, b, q in P if a <= (px + 1.6 - x if back else x - px) < b] or [0])
                h.update(t, max(0.03, z - 0.05 - top + r.normal() * 0.01), 1.0, vz, (x, 0.0))
                if t > 5:
                    low = max(low, h.z - z)
                    wrong.append(abs(h.z - z) > 0.12)
        self.assertLess(low, 0.13)  # never much too low over people
        self.assertLess(np.mean(wrong), 0.01)

    def test_height_recovers_from_a_wrong_object(self):
        h, t = Height(-0.05), 0.0
        h.z, h.t, h.m, h.up, h.h, h.where = 1.15, 0.0, 0.67, True, 0.48, (0.0, 0.0)
        for k in range(200):
            t += 0.04
            h.update(t, 0.62, 1.0, 0.0, (0.02 * k, 0.0))
        self.assertLess(abs(h.z - 0.67), 0.05)

    def test_target_motion_is_flyable(self):
        s, last = Shape(), [0.0, 0.0]
        for k in range(400):
            P, V, A = s.step((0.0, 0.0) if k < 50 else (0.6, -0.4), (0, 0), 0.02)
            self.assertLessEqual(math.hypot(*A), 2.5 + 1e-6)
            self.assertLessEqual(math.dist(A, last) / 0.02, 25.0 + 1e-6)
            last = list(A)
        self.assertLess(math.dist(P, (0.6, -0.4)), 0.01)

    def test_wall_shift_does_not_depend_on_the_drone(self):
        """The shift once followed the drone itself and swung it into walls."""
        from airmouse.nav import Nav
        n = Nav.__new__(Nav)
        n.push_max, n.ref, out = 0.2, [0.3, 0.5, 1.15], []
        y = np.linspace(-1, 2, 90)
        wall = np.concatenate((np.column_stack((np.zeros(90), y)), np.column_stack((np.full(90, 0.95), y))))
        for x in (0.2, 0.3, 0.45):
            n.avoid(np.column_stack((np.full((180, 2), (x, 0.5)), wall)), x, 0.5)
            out.append(n.push)
            self.assertAlmostEqual(n.gap, min(x, 0.95 - x), 1)
        self.assertTrue(np.allclose(out, out[0]) and 0.05 < out[0][0] < 0.2)

    def test_new_route_does_not_kink(self):
        from airmouse.planner import Planner
        from airmouse.slam import Slam, idx
        s = Slam()
        s.lo[:] = -1
        pl = Planner(s, 1.0, 0.8, 0.8)
        lead = [(1.0 + 0.05 * k, 1.0) for k in range(10)]
        pl.flood(1.5, 1.0)
        self.assertGreaterEqual(idx(1.5, 1.0), 0)
        p = pl.path(1.5, 1.0, 2.6, 2.3, lead)
        h = [math.atan2(*p.at(0.05 * k)[1][::-1]) for k in range(1, int(p.L / 0.05))]
        here = pl.path(1.5, 1.0, 1.51, 1.01)  # already at the spot: still a usable route
        self.assertTrue(here is not None and len(here.P) >= 2 and here.L < 0.05)
        self.assertAlmostEqual(h[0], 0.0, 1)  # goes on in the old direction first
        self.assertLess(np.degrees(np.abs(np.diff(h))).max(), 15)

    def test_route_never_doubles_back(self):
        """Folds of a few centimetres once made the commanded direction flip and pushed the drone past corners."""
        from airmouse.planner import smooth
        d, r = np.ones(CELLS, np.float32), np.random.default_rng(3)
        for _ in range(30):
            n = int(r.integers(12, 60))
            R = np.column_stack((1 + 0.05 * np.arange(n), 1 + 0.6 * np.sin(np.arange(n) / 9))) + r.normal(size=(n, 2)) * 0.03
            R[5] = R[3]  # a fold
            D = np.diff(smooth(R, d), axis=0)
            h = np.arctan2(D[:, 1], D[:, 0])
            self.assertLess(np.degrees(np.abs((np.diff(h) + np.pi) % (2 * np.pi) - np.pi)).max(), 45)
            self.assertLess(np.ptp(np.hypot(*D.T)), 0.02)

    def test_filter_stays_on_a_path_that_slows_down(self):
        s, x, v, worst = Shape(), 0.0, 0.0, 0.0
        for k in range(400):
            a = 1.0 if k < 50 else -1.6 if 120 < k and v > 0.3 else 0.0
            v += a * 0.02
            x += v * 0.02
            s.step((x, 0.0), (v, 0.0), 0.02, (a, 0.0))
            worst = max(worst, abs(s.P[0] - x))
        self.assertLess(worst, 0.04)

    def test_pose_lookup_between_samples(self):
        s = Series()
        s.add(1.0, (0.0, 0.0, 0.0, 3.1)), s.add(1.1, (1.0, 0.0, 0.0, -3.1))
        x = s.at(1.05)
        self.assertAlmostEqual(x[0], 0.5)
        self.assertGreater(abs(x[3]), 3.1)  # goes through 180 degrees, not through 0

    def test_rotation_is_right_handed(self):
        R = np.array(rotation(0.2, -0.1, 1.0))
        self.assertTrue(np.allclose(R @ R.T, np.eye(3)) and np.linalg.det(R) > 0.99)
        self.assertGreater(np.array(rotation(0, 0.3, 0))[2, 0], 0)  # nose up: forward axis points up


class Camera(unittest.TestCase):
    def test_depth_is_reduced_without_inventing_values(self):
        D = np.full((480, 640), 2000, np.uint16)
        D[:, :320] = 0
        S, crop = shrink(D, math.radians(90), math.radians(65), math.radians(86), math.radians(57))
        self.assertEqual(S.shape, (42, 64))
        self.assertTrue((S[:, :31] == 0).all() and np.allclose(S[:, 33:], 2.0))
        self.assertTrue(0 < crop[2] <= 1 and 0 < crop[3] <= 1)

    def test_person_torso_from_keypoints(self):
        k = np.zeros((1, 17, 3))
        k[0, [5, 6, 11, 12]] = [[300, 200, .9], [340, 200, .9], [305, 280, .9], [335, 280, .2]]
        arr = lambda a: types.SimpleNamespace(cpu=lambda: types.SimpleNamespace(numpy=lambda: np.array(a, float)))
        r = types.SimpleNamespace(boxes=types.SimpleNamespace(xyxy=arr([[280, 160, 360, 400]]), conf=arr([.8])), keypoints=types.SimpleNamespace(data=arr(k)))
        p = People.__new__(People)
        p.net, p.conf, p.turns = types.SimpleNamespace(predict=lambda *a, **q: [r]), 0.4, 1
        d = p.find(np.zeros((480, 640, 3), np.uint8))[0]
        self.assertAlmostEqual(d[4], 315 / 640, 3)
        self.assertAlmostEqual(d[5], (680 / 3) / 480, 3)


class Survivors(unittest.TestCase):
    def confirmed(self, places):
        from airmouse.brain import Brain
        b = Brain.__new__(Brain)
        b.tracks, b.gid, b.count, b.pl, b.say = [], 0, 0, types.SimpleNamespace(los=lambda *a: True), lambda *a: None
        for k, (x, y) in enumerate(places):
            b.detections(float(k), [(x, y, 1.0)], lambda *a: True)
        return len(b.tags())

    def test_person_is_confirmed_and_two_boxes_are_not(self):
        r = np.random.default_rng(1)
        self.assertEqual(self.confirmed([(3.5 + a, 4.5 + c) for a, c in r.normal(size=(14, 2)) * 0.08]), 1)
        self.assertEqual(self.confirmed([(3.1, 4.3), (3.9, 4.6)] * 7), 0)  # chance sightings of two boxes side by side


class Lighter(unittest.TestCase):
    def test_clearance_map_is_exact(self):
        from scipy.ndimage import distance_transform_edt
        from airmouse.planner import room
        from airmouse.slam import GH, GW, RES
        r = np.random.default_rng(2)
        for part in (0.0005, 0.01, 0.2):
            occ, out = r.random(CELLS) < part, np.zeros(CELLS, np.float32)
            room(occ, out)
            want = np.minimum(distance_transform_edt(~occ.reshape(GH, GW)) * RES, 1.0).ravel()
            self.assertLess(np.abs(out - want).max(), 1e-5)


class Turned(unittest.TestCase):
    def test_points_come_back_to_the_original_picture(self):
        from airmouse.people import upright
        I = np.zeros((48, 64))
        I[10, 50] = 1
        for k in range(4):
            y, x = np.argwhere(np.rot90(I, k) == 1)[0] + 0.5
            self.assertTrue(np.allclose(upright(k, x, y, 64, 48), (50.5, 10.5)), k)


class FastSimulator(unittest.TestCase):
    def test_a_mission_starts_and_finds_its_way(self):
        from sim.quick import run
        r = run('317', limit=25)
        self.assertGreater(r['cells'], 5)
        self.assertLess(r['err_max_cm'], 6)


class Ground(unittest.TestCase):
    def test_commands_need_the_key(self):
        app = types.SimpleNamespace(cmds=[])
        g = Gcs.__new__(Gcs)
        Gcs.__init__(g, app, {'port': 18099, 'key': 'word'})

        def post(h):
            try:
                return urllib.request.urlopen(urllib.request.Request('http://127.0.0.1:18099/?c=stop', method='POST', headers=h), timeout=2).status
            except urllib.error.HTTPError as e:
                return e.code
        try:
            self.assertEqual(post({'X-Key': 'word'}), 403)                      # sent by some other web page
            self.assertEqual(post({'X-Airmouse': '1', 'X-Key': 'bad'}), 403)
            self.assertEqual(app.cmds, [])
            self.assertEqual(post({'X-Airmouse': '1', 'X-Key': 'word'}), 200)
            self.assertEqual(app.cmds, ['stop'])
        finally:
            g.close()

    def test_settings_files_do_not_fight(self):
        c, t, l = (read_params(ROOT / f'params/{n}.parm') for n in ('common', 'tune', 'lucid'))
        self.assertFalse(set(c) & set(t) | set(t) & set(l) | set(c) & set(l))
        self.assertEqual(c['SYSID_MYGCS'], 245)
        self.assertEqual(c['FS_GCS_ENABLE'], 5)


if __name__ == '__main__':
    unittest.main()

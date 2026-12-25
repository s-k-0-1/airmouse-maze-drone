"""RPLIDAR A1 driver (standard scan, 115200 baud). The same code reads the real sensor and the simulated serial port."""
import struct
import sys
import threading
import traceback

import serial

from . import clock


class Lidar(threading.Thread):
    def __init__(self, port, on_scan, delay=0.002):
        super().__init__(daemon=True, name='lidar')
        self.port, self.on_scan, self.delay = port, on_scan, delay
        self.running, self.last, self.hz, self.errors, self.info = True, 0.0, 0.0, 0, None

    @property
    def ok(self):
        return clock.now() - self.last < 0.6

    def ask(self, s, cmd, size):
        s.reset_input_buffer()
        s.write(bytes([0xA5, cmd]))
        h = s.read(7)
        if len(h) != 7 or h[:2] != b'\xA5\x5A':
            raise IOError('laser gave no valid answer')
        d = s.read(size)
        if len(d) != size:
            raise IOError('laser answer cut short')
        return d

    def open(self):
        s = serial.Serial(self.port, 115200, timeout=1)
        try:
            s.dtr = False  # starts the motor on the A1 USB adapter
        except OSError:
            pass
        s.write(b'\xA5\x25')
        clock.sleep(0.05)
        self.info = self.ask(s, 0x50, 20)
        if self.ask(s, 0x52, 3)[0] == 2:
            s.write(b'\xA5\x40')
            raise IOError('laser reports a hardware fault')
        self.ask(s, 0x20, 0)
        return s

    def run(self):
        while self.running:
            try:
                s = self.open()
                self.read(s)
            except (OSError, IOError, serial.SerialException):
                self.errors += 1
                clock.sleep(0.3)

    def read(self, s):
        s.timeout = 0.02
        buf, scan, quiet = b'', [], clock.now()
        while self.running:
            d = s.read(max(5, min(s.in_waiting, 512)))
            now = clock.now()
            if not d:
                if now - quiet > 1.0:
                    raise IOError('laser went silent')
                continue
            quiet = now
            buf += d
            n, i, out = len(buf), 0, []
            while n - i >= 5:
                q, a, b, r = struct.unpack_from('<BBBH', buf, i)
                if ((q ^ (q >> 1)) & 1) == 0 or (a & 1) == 0:  # lost step: slide one byte
                    i += 1
                    continue
                out.append((q & 1, ((b << 7) | (a >> 1)) / 64.0, r / 4000.0))
                i += 5
            buf = buf[i:]
            k = len(out)
            for j, (start, ang, dist) in enumerate(out):
                t = now - self.delay - (k - 1 - j) / 2000.0
                if start and len(scan) > 100:
                    self.hz += ((1 / max(t - scan[0][0], 0.05)) - self.hz) * 0.2
                    self.last = now
                    try:
                        self.on_scan(scan)
                    except Exception:  # one bad scan must never stop the laser
                        self.errors += 1
                        self.fault = traceback.format_exc()
                        print(self.fault, file=sys.stderr, flush=True)
                if start:
                    scan = []
                if len(scan) < 2000:
                    scan.append((t, ang, dist))

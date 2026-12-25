"""Camera input: a small depth picture and people found in it. Each frame is (time, depth[42x64] metres, detections).

A detection is (x0, y0, x1, y1, torso_x, torso_y, confidence) as fractions of the picture; torso is -1 when not visible.
"""
import math
import socket
import struct
import threading
from pathlib import Path

import numpy as np

from . import clock

W, H = 64, 42


class SimCamera(threading.Thread):
    def __init__(self, port, on_frame):
        super().__init__(daemon=True, name='camera')
        self.on_frame, self.last, self.running = on_frame, 0.0, True
        Path(port).unlink(missing_ok=True)
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.s.bind(str(port))
        self.s.settimeout(0.5)

    @property
    def ok(self):
        return clock.now() - self.last < 1.0

    def run(self):
        while self.running:
            try:
                b = self.s.recv(65535)
            except socket.timeout:
                continue
            t, w, h, n = struct.unpack_from('<dBBB', b)
            D = np.frombuffer(b, '<u2', w * h, 11).reshape(h, w) / 1000.0
            dets = [struct.unpack_from('<7f', b, 11 + 2 * w * h + 28 * k) for k in range(n)]
            self.last = clock.now()
            self.on_frame(t, D, dets)


def shrink(depth_mm, hfov, vfov, hf, vf):
    """Median depth on the W x H grid the navigation uses. The picture is cut to the configured view if it is wider."""
    h, w = depth_mm.shape
    cw, ch = min(w, int(round(w * math.tan(hf / 2) / math.tan(hfov / 2)))), min(h, int(round(h * math.tan(vf / 2) / math.tan(vfov / 2))))
    x0, y0 = (w - cw) // 2, (h - ch) // 2
    xs, ys = x0 + ((np.arange(W) + 0.5) * cw / W).astype(int), y0 + ((np.arange(H) + 0.5) * ch / H).astype(int)
    S = np.stack([depth_mm[np.clip(ys + a, 0, h - 1)][:, np.clip(xs + b, 0, w - 1)] for a in (-2, 0, 2) for b in (-2, 0, 2)]).astype(float)
    S[S == 0] = np.nan
    good = np.isfinite(S).sum(0) >= 5
    out = np.zeros((H, W))
    out[good] = np.nanmedian(S[:, good], axis=0) / 1000
    return out, (x0 / w, y0 / h, cw / w, ch / h)


class D455(threading.Thread):
    """Real camera: RealSense D455 plus a YOLO pose network that marks shoulders and hips."""

    def __init__(self, cfg, on_frame, log=print, wanted=None):
        self.wanted = wanted  # asks whether a picture is worth searching for people; None: search all
        super().__init__(daemon=True, name='camera')
        self.cfg, self.on_frame, self.log, self.last, self.running = cfg, on_frame, log, 0.0, True

    @property
    def ok(self):
        return clock.now() - self.last < 1.0

    def run(self):
        import pyrealsense2 as rs
        from .people import People
        net = People(str(Path(__file__).parents[1] / self.cfg.get('model', 'models/yolo11n-pose.pt')), self.cfg.get('confidence', 0.45))
        net.find(np.zeros((480, 640, 3), np.uint8))  # the first run is slow: get it over with on the ground
        while self.running:
            pipe = rs.pipeline()
            try:
                c = rs.config()
                c.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
                c.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
                prof = pipe.start(c)
                dev = prof.get_device().first_depth_sensor()
                if dev.supports(rs.option.emitter_enabled):
                    dev.set_option(rs.option.emitter_enabled, 1)
                align = rs.align(rs.stream.color)  # both pictures from the colour camera's view
                i = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
                hf, vf = 2 * math.atan(i.width / 2 / i.fx), 2 * math.atan(i.height / 2 / i.fy)
                self.log(f'D455 running, view {math.degrees(hf):.0f} x {math.degrees(vf):.0f} degrees')
                self.cfg['view'] = (min(hf, math.radians(self.cfg['hfov_deg'])), min(vf, math.radians(self.cfg['vfov_deg'])))
                n = 0
                while self.running:
                    f = pipe.wait_for_frames(1000)
                    t, n = clock.now() - 0.035, n + 1  # exposure and USB transfer
                    if n % 3:
                        continue
                    f = align.process(f)
                    D, crop = shrink(np.asanyarray(f.get_depth_frame().get_data()), hf, vf, *self.cfg['view'])
                    dets = net.find(np.asanyarray(f.get_color_frame().get_data()), crop) if self.wanted is None or self.wanted(t, D) else None
                    self.last = clock.now()
                    self.on_frame(t, D, dets)
            except RuntimeError as e:
                self.log(f'D455 problem: {e}')
                clock.sleep(1)
            finally:
                try:
                    pipe.stop()
                except RuntimeError:
                    pass

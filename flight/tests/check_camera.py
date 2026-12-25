"""python3 -m tests.check_camera : runs the real D455 driver code and the real YOLO network with a stand-in camera library.
Finds programming mistakes without the camera. It says nothing about the real picture quality."""
import math
import sys
import time
import types
from pathlib import Path

import numpy as np


def fake_realsense(color, depth, fail_after=None):
    rs, n = types.ModuleType('pyrealsense2'), [0]
    rs.stream = types.SimpleNamespace(depth='depth', color='color')
    rs.format = types.SimpleNamespace(z16=0, bgr8=1)
    rs.option = types.SimpleNamespace(emitter_enabled=0)

    class Frames:
        get_depth_frame = lambda self: types.SimpleNamespace(get_data=lambda: depth)
        get_color_frame = lambda self: types.SimpleNamespace(get_data=lambda: color)

    class Pipe:
        def start(self, c):
            i = types.SimpleNamespace(width=640, height=480, fx=390.0, fy=390.0)
            prof = types.SimpleNamespace(as_video_stream_profile=lambda: types.SimpleNamespace(get_intrinsics=lambda: i))
            sensor = types.SimpleNamespace(supports=lambda o: True, set_option=lambda o, v: None)
            return types.SimpleNamespace(get_device=lambda: types.SimpleNamespace(first_depth_sensor=lambda: sensor), get_stream=lambda s: prof)

        def wait_for_frames(self, ms):
            time.sleep(1 / 30)
            n[0] += 1
            if fail_after and n[0] == fail_after:
                raise RuntimeError('Frame did not arrive in time')  # what a loose cable looks like
            return Frames()

        def stop(self):
            pass
    rs.pipeline, rs.config = Pipe, lambda: types.SimpleNamespace(enable_stream=lambda *a: None)
    rs.align = lambda s: types.SimpleNamespace(process=lambda f: f)
    return rs


if __name__ == '__main__':
    import cv2
    import ultralytics
    I = cv2.resize(cv2.imread(str(Path(ultralytics.__file__).parent / 'assets/bus.jpg')), (640, 480))
    sys.modules['pyrealsense2'] = fake_realsense(I, np.full((480, 640), 2000, np.uint16), fail_after=60)
    from airmouse.camera import D455
    out, asked, text = [], [], []

    def wanted(t, D):
        asked.append(D.shape)
        return len(asked) % 3 == 0
    cfg = {'hfov_deg': 86, 'vfov_deg': 57}
    for name, w in (('search every picture', None), ('search only wanted pictures', wanted)):
        out.clear()
        cam = D455(cfg, lambda t, D, d: out.append((time.monotonic(), D, d)), text.append, w)
        cam.start()
        t = time.monotonic()
        while len(out) < 25 and time.monotonic() - t < 40:
            time.sleep(0.05)
        cam.running = False
        cam.join(5)
        found = [d for _, _, d in out if d is not None]
        ok = len(out) >= 25 and out[0][1].shape == (42, 64) and all(len(d) >= 3 for d in found) and abs(np.median(out[0][1]) - 2) < 0.01
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {len(out)} pictures at {(len(out) - 1) / (out[-1][0] - out[0][0]):.1f}/s, searched {len(found)}, people per search {np.mean([len(d) for d in found]):.1f}, view {math.degrees(cfg['view'][0]):.0f} x {math.degrees(cfg['view'][1]):.0f} degrees")
    print('messages:', text)

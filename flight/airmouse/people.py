"""Person detector: YOLO pose network. Shoulders and hips give the torso point used to place the tag."""
import numpy as np


class People:
    def __init__(self, model, conf, turns=4):
        from ultralytics import YOLO
        self.net, self.conf, self.turns = YOLO(model, task='pose'), conf, turns

    def find(self, bgr, crop=(0, 0, 1, 1)):
        """The network was trained on upright people and misses somebody lying across the picture, so every picture
        is searched in four orientations and the results are merged."""
        rs = self.net.predict([np.ascontiguousarray(np.rot90(bgr, k)) for k in range(self.turns)], conf=self.conf, classes=[0], imgsz=640, verbose=False)
        h, w = bgr.shape[:2]
        found = []
        for k, r in enumerate(rs):
            K = r.keypoints.data.cpu().numpy() if r.keypoints is not None else [None] * len(r.boxes)
            for b, c, q in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy(), K):
                t = None
                if q is not None and len(q) >= 13:
                    q = q[[5, 6, 11, 12]]
                    q = q[q[:, 2] > 0.5]
                    if len(q) >= 2:
                        t = upright(k, *q[:, :2].mean(0), w, h)
                (x0, y0), (x1, y1) = upright(k, b[0], b[1], w, h), upright(k, b[2], b[3], w, h)
                found.append((float(c), (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)), t))
        found.sort(key=lambda q: -q[0] - (0.2 if q[2] else 0.0))
        kept, out = [], []
        for c, b, t in found:
            if not any(same(b, t, o, s) for o, s in kept):
                kept.append((b, t))
                f = lambda x, y: ((x / w - crop[0]) / crop[2], (y / h - crop[1]) / crop[3])
                m = f(*t) if t else (-1.0, -1.0)
                if not (0 <= m[0] < 1 and 0 <= m[1] < 1):
                    m = (-1.0, -1.0)
                a, z = np.clip(f(b[0], b[1]), 0, 1), np.clip(f(b[2], b[3]), 0, 1)
                if z[0] - a[0] > 0.02 and z[1] - a[1] > 0.02:
                    out.append((*map(float, a), *map(float, z), *map(float, m), c))
        return out


def upright(k, x, y, w, h):
    """A point in the picture turned k quarter turns (np.rot90), back in the original picture."""
    return ((x, y), (w - y, x), (w - x, h - y), (y, h - x))[k]


def same(a, p, b, q):
    """One person seen twice, or two people close together?"""
    if overlap(a, b) < 0.45:
        return False
    return p is None or q is None or np.hypot(p[0] - q[0], p[1] - q[1]) < 0.25 * min(np.hypot(a[2] - a[0], a[3] - a[1]), np.hypot(b[2] - b[0], b[3] - b[1]))


def overlap(a, b):
    """Shared part of two boxes, compared with the smaller one."""
    i = max(0.0, min(a[2], b[2]) - max(a[0], b[0])) * max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    return i / max(1e-6, min((a[2] - a[0]) * (a[3] - a[1]), (b[2] - b[0]) * (b[3] - b[1])))

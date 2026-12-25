"""Ground station: a web page served by the drone. Live map, telemetry and the four emergency controls."""
import hmac
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from . import clock

PAGE = Path(__file__).with_name('gcs.html')


class Gcs:
    def __init__(self, app, cfg):
        self.app, self.key, self.last = app, str(cfg.get('key') or ''), None
        gcs = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def reply(self, code, body=b'', kind='application/json'):
                self.send_response(code)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def allowed(self, given):
                return hmac.compare_digest(given.encode(), gcs.key.encode())

            def do_GET(self):
                u = urlparse(self.path)
                if u.path == '/':
                    return self.reply(200, PAGE.read_bytes(), 'text/html; charset=utf-8')
                if u.path == '/state' and self.allowed(self.headers.get('X-Key', '')):
                    gcs.last = clock.now()
                    return self.reply(200, json.dumps({**gcs.state(), **(gcs.more() if 'full' in u.query else {})}).encode())
                self.reply(403 if u.path == '/state' else 404)

            def do_POST(self):
                # the custom header also stops other web pages from sending commands
                c = parse_qs(urlparse(self.path).query).get('c', [''])[0]
                if self.headers.get('X-Airmouse') != '1' or not self.allowed(self.headers.get('X-Key', '')) or c not in ('start', 'home', 'land', 'stop'):
                    return self.reply(403)
                gcs.app.cmds.append(c)
                self.reply(200, b'{}')
        self.srv = ThreadingHTTPServer(('0.0.0.0' if self.key else '127.0.0.1', int(cfg.get('port', 8080))), Handler)
        self.srv.daemon_threads = True
        threading.Thread(target=self.srv.serve_forever, daemon=True, name='gcs').start()

    def linked(self, t):
        """Radio link counts as lost only if a page was connected before."""
        return self.last is None or t - self.last < 2.5

    def state(self):
        a, t = self.app, clock.now()
        b, n, L = a.brain, a.nav, a.link
        h, v = b.grid
        P, view = n.points, a.view
        w = b.state == 'WAIT'
        x, y, yaw = (n.pose0 if w else (b.pose[0], b.pose[1], b.pose[3]))
        return {'state': b.state, 'ready': a.ready, 'checks': a.checks if w else {}, 'time': round(b.flight_time(t), 1), 'x': round(x, 2), 'y': round(y, 2), 'yaw': round(yaw, 3), 'z': round(n.height.z or 0, 2),
                'speed': round((b.pose[4] ** 2 + b.pose[5] ** 2) ** 0.5, 2), 'battery': a.bat, 'volts': L.volts, 'amps': L.amps, 'gap': round(n.gap, 2), 'h': h.tolist(), 'v': v.tolist(), 'done': b.done.astype(int).tolist(), 'tags': b.tags(),
                'trail': a.trail[-3000::3], 'points': [] if P is None else P[::3].round(2).tolist(), 'path': [] if b.path is None else b.path.P[::4].round(2).tolist(), 'log': [(round(q, 1), m) for q, m in b.log[-30:]],
                'fc': [m for _, m in list(L.texts)[-6:]], 'lidar': round(a.lidar.hz, 1), 'fails': n.slam.fails, 'mode': L.mode, 'armed': L.armed, 'depth': None if view is None else (view[0][::2, ::2] * 10).astype(int).tolist(), 'dets': [] if view is None else [list(d[:4]) for d in view[1]]}

    def more(self):
        """Raw laser scan and the reasons for the present motion, for the live view."""
        b, n, P = self.app.brain, self.app.nav, self.app.shape.P if hasattr(self.app, 'shape') else None
        S = n.scan
        return {'scan': [] if S is None else [[round(a + self.app.cfg['lidar'].get('yaw_deg', 0), 1), round(d, 3)] for _, a, d in S.tolist() if d > 0], 'points': [] if n.points is None else n.points.round(3).tolist(),
                'path': [] if b.path is None else b.path.P[::2].round(3).tolist(), 'target': None if P is None else [round(q, 3) for q in P], 'push': [round(q, 3) for q in n.push], 'why': b.why, 'allowed': round(b.allowed, 2), 'plans': b.plans,
                'err_cm': round(n.jump * 100, 1), 'tracks': [[round(k.x, 2), round(k.y, 2), k.hits] for k in b.tracks if k.hits > 2 and not k.ok]}

    def close(self):
        self.srv.shutdown()

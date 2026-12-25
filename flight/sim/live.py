"""One live mission on one screen: real ArduPilot, the real Jetson program, simulated drone and sensors, real time.
python3 -m sim.live [maze] [--port 8090]     then open http://localhost:8090"""
import argparse
import json
import re
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import yaml

ROOT = Path(__file__).parents[1]
WEB = ROOT / 'sim/live'
KIND = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.css': 'text/css'}
FAULTS = {'laser_off': {'lidar': False}, 'laser_on': {'lidar': True}, 'camera_off': {'camera': False}, 'flow_off': {'flow': False}, 'battery': {'battery': 0.25}}


class Live:
    def __init__(self, maze, k):
        self.k, self.maze, self.p, self.app, self.note, self.lock = k, maze, None, None, '', threading.Lock()
        self.out, self.udp = Path(f'/tmp/airmouse{k}'), socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cfg = yaml.safe_load(open(ROOT / 'config/drone.yaml'))
        threading.Thread(target=self.poll, daemon=True).start()

    def start(self, maze):
        with self.lock:
            self.stop()
            self.maze, self.app, self.note = maze, None, 'Starting ArduPilot and the sensors. This takes about 30 seconds.'
            (self.out / 'truth.jsonl').unlink(missing_ok=True)
            self.p = subprocess.Popen([sys.executable, '-m', 'sim.fly', maze, str(self.k), '--gcs'], cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)  # Ctrl+C reaches only this program, which then stops the others in order
            threading.Thread(target=self.wait, args=(self.p,), daemon=True).start()

    def wait(self, p):
        o = p.communicate()[0]
        if p is self.p:
            m = re.search(r'score (\d+)/(\d+) survivors (\d+)/(\d+) wrong (\d+) map (\d+)/225 .*?contacts (\d+)', o)
            self.note = f'Mission over. Score {m[1]} of {m[2]}, survivors {m[3]} of {m[4]}, {m[6]} of 225 cells mapped, wall touches {m[7]}.' if m else 'The simulation ended before a mission was finished.'

    def stop(self):
        if self.p and self.p.poll() is None:
            self.p.send_signal(signal.SIGTERM)
            try:
                self.p.wait(20)
            except subprocess.TimeoutExpired:
                self.p.kill()

    @property
    def running(self):
        return self.p is not None and self.p.poll() is None

    def poll(self):
        """The Jetson program's own view, six times a second."""
        while True:
            time.sleep(0.16)
            if self.running:
                try:
                    self.app = json.load(urllib.request.urlopen(f'http://127.0.0.1:{8080 + self.k}/state?full=1', timeout=1))
                    if self.note.startswith('Starting') and self.app['ready']:
                        self.note = 'All checks passed. Press Start mission.'
                    elif self.app['armed']:
                        self.note = ''
                except (OSError, ValueError):
                    pass

    def truth(self):
        try:
            with open(self.out / 'truth.jsonl', 'rb') as f:
                f.seek(0, 2)
                f.seek(max(0, f.tell() - 1200))
                q = f.read().split(b'\n')
            return json.loads(q[-2]) if len(q) > 2 else None
        except (OSError, ValueError):
            return None

    def order(self, c):
        if c in ('start', 'home', 'land', 'stop'):
            urllib.request.urlopen(urllib.request.Request(f'http://127.0.0.1:{8080 + self.k}/?c={c}', method='POST', headers={'X-Airmouse': '1', 'X-Key': ''}), timeout=2)
        elif c == 'gust':  # a shove to the drone's side, 0.4 m/s
            q = self.truth()
            v = [0.4, 0.0, 0.0] if not q or abs(q['v'][1]) > abs(q['v'][0]) else [0.0, 0.4, 0.0]
            self.udp.sendto(json.dumps({'push': v}).encode(), ('127.0.0.1', 19004 + 10 * self.k))
        elif c in FAULTS:
            self.udp.sendto(json.dumps(FAULTS[c]).encode(), ('127.0.0.1', 19004 + 10 * self.k))
        else:
            return False
        return True


def main():
    a = argparse.ArgumentParser()
    a.add_argument('maze', nargs='?', default='312')
    a.add_argument('--port', type=int, default=8090)
    a.add_argument('--instance', type=int, default=0)
    a = a.parse_args()
    mazes = sorted((p.stem for p in (ROOT / 'sim/mazes').glob('*.json') if p.stem.isdigit()), key=int)
    L = Live(a.maze, a.instance)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *q):
            pass

        def reply(self, code, body=b'', kind='application/json'):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            p = urlparse(self.path).path
            if p == '/world':
                m = json.loads((ROOT / f'sim/mazes/{L.maze}.json').read_text())
                c = L.cfg
                return self.reply(200, json.dumps({'maze': L.maze, 'mazes': mazes, 'boxes': m['boxes'], 'survivors': m['survivors'], 'pad': m['pad'], 'camera': c['camera'], 'lidar': c['lidar'], 'frame': c['airframe'], 'speed': c['mission']['speed']}).encode())
            if p == '/live':
                return self.stream()
            f = (WEB / (p.lstrip('/') or 'index.html')).resolve()
            if WEB.resolve() in f.parents and f.is_file() and f.suffix in KIND:
                return self.reply(200, f.read_bytes(), KIND[f.suffix])
            self.reply(404)

        def stream(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            last, seen, note = None, None, None
            try:
                while True:
                    q, s, o = L.truth(), L.app, {}
                    if q and q['t'] != last:
                        o['d'], last = q, q['t']
                    if s is not seen:
                        o['a'], seen = s, s
                    if (L.maze, L.note, L.running) != note:
                        note = (L.maze, L.note, L.running)
                        o['n'] = {'maze': L.maze, 'note': L.note, 'running': L.running}
                    self.wfile.write(f'data: {json.dumps(o, separators=(",", ":"))}\n\n'.encode() if o else b': \n\n')
                    self.wfile.flush()
                    time.sleep(0.04)
            except OSError:
                pass

        def do_POST(self):
            u = urlparse(self.path)
            if self.headers.get('X-Airmouse') != '1':  # other web pages cannot send this
                return self.reply(403)
            try:
                if u.path == '/fly':
                    m = parse_qs(u.query).get('maze', [''])[0]
                    if m not in mazes:
                        return self.reply(400)
                    L.start(m)
                    return self.reply(200, b'{}')
                self.reply(200 if L.order(parse_qs(u.query).get('c', [''])[0]) else 400, b'{}')
            except OSError:
                self.reply(503)
    srv = ThreadingHTTPServer(('127.0.0.1', a.port), Handler)
    srv.daemon_threads = True
    for s in (signal.SIGTERM, signal.SIGHUP):  # also when the terminal window is closed
        signal.signal(s, lambda *_: sys.exit(0))
    print(f'Open http://localhost:{a.port}', flush=True)
    try:
        L.start(a.maze)
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        L.stop()


if __name__ == '__main__':
    main()

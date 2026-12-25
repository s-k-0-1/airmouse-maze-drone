"""Starts the real ArduPilot program and the simulated hardware."""
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).parents[1]
BIN = Path(os.environ.get('ARDUCOPTER', ROOT / 'bin/arducopter'))


class Rig:
    def __init__(self, maze, k=0, seed=None, out=None, config=None, params=(), speed=1):
        self.k, self.out = k, Path(out or f'/tmp/airmouse{k}')
        self.out.mkdir(parents=True, exist_ok=True)
        for f in ('eeprom.bin', 'truth.jsonl', 'flight.jsonl', 'result.json'):
            (self.out / f).unlink(missing_ok=True)
        cfg = ['--config', str(config)] if config else []
        env = dict(os.environ, OMP_NUM_THREADS='1', NUMBA_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
        self.world = subprocess.Popen([sys.executable, '-u', '-m', 'sim.server', '--maze', str(maze), '--instance', str(k), '--out', str(self.out)] + (['--seed', str(seed)] if seed is not None else []) + cfg,
                                      cwd=ROOT, env=env, stdout=open(self.out / 'world.log', 'w'), stderr=subprocess.STDOUT)
        t = time.time()
        while 'world ready' not in (self.out / 'world.log').read_text():
            if self.world.poll() is not None or time.time() - t > 90:
                raise RuntimeError('simulated hardware did not start: ' + (self.out / 'world.log').read_text()[-800:])
            time.sleep(0.1)
        files = [ROOT / 'params/common.parm', ROOT / 'params/tune.parm', ROOT / 'params/sim.parm', *params]
        self.fc = subprocess.Popen([str(BIN), '--model', 'JSON:127.0.0.1', '-I', str(k), '--speedup', str(speed), '--serial1', 'none:', '--serial2', 'none:', '--serial7', 'tcp:2', '--serial4', 'tcp:4', '--defaults', ','.join(str(f) for f in files if Path(f).exists())],
                                   cwd=self.out, stdout=open(self.out / 'fc.log', 'w'), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        self.ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # the program waits for a ground station on its first port
        self.gcs, self.url = None, f'tcp:127.0.0.1:{5762 + 10 * k}'
        t = time.time()
        while time.time() - t < 20:
            try:
                self.gcs = socket.create_connection(('127.0.0.1', 5760 + 10 * k), 1)
                self.gcs.setblocking(False)
                break
            except OSError:
                time.sleep(0.2)

    def fault(self, msg):
        self.ctl.sendto(msg.encode(), ('127.0.0.1', 19004 + 10 * self.k))

    def drain(self):
        try:
            while self.gcs.recv(65536):
                pass
        except OSError:
            pass

    def stop(self):
        for p in (self.fc, self.world):
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
                try:
                    p.wait(4)
                except subprocess.TimeoutExpired:
                    p.kill()
        if self.gcs:
            self.gcs.close()

"""python3 -m tests.check_hand <instance> [hand] : a pilot flies by hand on real ArduPilot in a room without the Jetson program.
Arms, climbs in ALT_HOLD, hovers, runs AutoTune on roll for a while, lands. "hand" loads params/hand.parm first."""
import json
import sys
import threading
import time

from pymavlink import mavutil

from sim.proc import ROOT, Rig

if __name__ == '__main__':
    k = int(sys.argv[1])
    rig = Rig('gym', k, speed=1, params=[ROOT / 'params/hand.parm'] if 'hand' in sys.argv else [])
    m = mavutil.mavlink_connection(rig.url, source_system=245)
    M, stick, text, stop = mavutil.mavlink, [1500, 1500, 1000, 1500, 1800, 1000, 1000, 1000], [], []
    T = lambda: json.loads((rig.out / 'truth.jsonl').read_bytes()[-1500:].split(b'\n')[-2])

    def hands():
        while not stop:
            m.mav.rc_channels_override_send(1, 1, *stick)
            rig.drain()
            time.sleep(0.05)
    threading.Thread(target=hands, daemon=True).start()
    armed, mode = [False], [-1]

    def listen(sec):
        t = time.time()
        while time.time() - t < sec:
            q = m.recv_match(blocking=True, timeout=0.2)
            if q and q.get_type() == 'STATUSTEXT' and (not text or text[-1] != q.text):
                text.append(q.text)
            if q and q.get_type() == 'HEARTBEAT' and q.autopilot == 3:
                armed[0], mode[0] = bool(q.base_mode & 128), q.custom_mode
    set_mode = lambda n: m.mav.command_long_send(1, 1, 176, 0, 1, n, 0, 0, 0, 0, 0)
    try:
        listen(12)
        set_mode(2)
        t = time.time()
        while not armed[0] and time.time() - t < 25:
            m.mav.command_long_send(1, 1, 401, 0, 0, 0, 0, 0, 0, 0, 0)
            m.mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
            listen(2)
        why = [q for q in text if 'Arm' in q or 'arm' in q]
        print(f"{'PASS' if armed[0] else 'FAIL'}  arms in altitude hold {'' if armed[0] else sorted(set(why))[-4:]}")
        if armed[0]:
            stick[2] = 1720
            t = time.time()
            while T()['p'][2] < 1.3 and time.time() - t < 12:
                listen(0.2)
            stick[2] = 1500
            listen(2)
            z, lean = [], []
            for _ in range(40):
                listen(0.15)
                q = T()
                z.append(q['p'][2])
            print(f"{'PASS' if max(z) - min(z) < 0.35 and min(z) > 0.8 else 'FAIL'}  hovers: height {min(z):.2f} to {max(z):.2f} m, sideways drift speed {max(abs(v) for v in q['v'][:2]):.2f} m/s, wall touches {q['contacts']}")
            text.clear()
            set_mode(15)
            listen(8)
            print(f"{'PASS' if mode[0] == 15 else 'FAIL'}  AutoTune starts: {[q for q in text if 'uto' in q or 'wist' in q][:4]}")
            set_mode(9)
            stick[2] = 1500
            t = time.time()
            while armed[0] and time.time() - t < 15:
                listen(0.5)
            print(f"{'PASS' if not armed[0] else 'FAIL'}  lands and switches the motors off")
    finally:
        stop.append(1)
        rig.stop()

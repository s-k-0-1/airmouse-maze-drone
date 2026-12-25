"""MAVLink connection to the ArduPilot flight controller.

Arena frame here: x right, y into the maze, z up, yaw counter-clockwise from x.
ArduPilot frame: north = arena y, east = arena x, down = -z. Heading 0 looks into the maze.
"""
import bisect
import math
import os
import threading
from collections import deque

os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil  # noqa: E402

from . import clock  # noqa: E402

M = mavutil.mavlink
SYSID = 245      # must equal SYSID_MYGCS, so the controller notices when this program stops
GUIDED, LAND = 4, 9


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rotation(roll, pitch, yaw):
    """Body (forward, left, up) to arena, from the controller's roll, pitch and our yaw."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(-pitch), math.sin(-pitch), math.cos(yaw), math.sin(yaw)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


class Series:
    """Recent values by time, for looking up where the drone was when a sensor measured something."""

    def __init__(self, n=200):
        self.t, self.v, self.n, self.lock = [], [], n, threading.Lock()

    def add(self, t, v):
        with self.lock:
            if self.t and t <= self.t[-1]:
                if self.t[-1] - t < 1:
                    return
                self.t.clear(), self.v.clear()  # controller restarted
            self.t.append(t), self.v.append(v)
            if len(self.t) > 2 * self.n:
                del self.t[:self.n], self.v[:self.n]

    def at(self, t):
        with self.lock:
            if not self.t:
                return None
            i = bisect.bisect_right(self.t, t)
            if i == 0:
                return self.v[0]
            if i == len(self.t):
                if i < 2 or t - self.t[-1] > 0.15:
                    return self.v[-1]
                i -= 1  # continue the last motion for a moment
            a, b = self.t[i - 1], self.t[i]
            f, u, v = (t - a) / (b - a), self.v[i - 1], self.v[i]
            return tuple(p + (wrap(q - p) if k == 3 else q - p) * f for k, (p, q) in enumerate(zip(u, v)))


class Link:
    def __init__(self, url, baud=921600, log=print):
        self.url, self.baud, self.log = url, baud, log
        self.m, self.running, self.tx = None, True, threading.Lock()
        self.pos, self.att = Series(), Series()  # (x, y, z, 0, vx, vy, vz) and (roll, pitch, 0, yaw)
        self.last, self.offs, self.offset = {}, deque(maxlen=150), None
        self.armed, self.mode, self.beat, self.ekf, self.rng = False, -1, 0.0, 0, None
        self.volts, self.amps, self.left, self.texts, self.on_range, self.params, self.acks = 0.0, 0.0, 1.0, deque(maxlen=200), None, {}, {}
        self.silent, self.on_flow, self.flow_hz = False, None, 2
        threading.Thread(target=self._rx, daemon=True, name='mavlink').start()
        threading.Thread(target=self._heartbeat, daemon=True, name='heartbeat').start()

    @property
    def ok(self):
        return clock.now() - self.beat < 2.5 and clock.now() - self.last.get('ATTITUDE', 0) < 0.5

    def now(self):
        """Newest known position, attitude."""
        t = clock.now()
        return self.pos.at(t), self.att.at(t)

    def _connect(self):
        while self.running:
            try:
                m = mavutil.mavlink_connection(self.url, baud=self.baud, source_system=SYSID, source_component=M.MAV_COMP_ID_ONBOARD_COMPUTER, autoreconnect=False)
                m.target_system, m.target_component = 1, 1
                self.m = m
                self.offs.clear()
                return
            except Exception:
                clock.sleep(0.5)

    def _heartbeat(self):
        n = 0
        while self.running:
            if self.m and not self.silent:
                self.send(lambda m: m.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE))
                t = clock.now()
                if n % 4 == 0 and t - self.last.get('ATTITUDE', 0) > 1:
                    self.streams()
                n += 1
            clock.sleep(0.5)

    def send(self, f):
        with self.tx:
            try:
                f(self.m.mav)
            except Exception as e:
                self.last['tx_error'] = str(e)

    def command(self, c, *p):
        p = list(p) + [0] * (7 - len(p))
        self.send(lambda m: m.command_long_send(1, 1, c, 0, *p))

    def streams(self):
        for i, hz in ((M.MAVLINK_MSG_ID_ATTITUDE, 50), (M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50), (M.MAVLINK_MSG_ID_DISTANCE_SENSOR, 25),
                      (M.MAVLINK_MSG_ID_SYS_STATUS, 2), (M.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 5), (M.MAVLINK_MSG_ID_OPTICAL_FLOW, self.flow_hz), (M.MAVLINK_MSG_ID_VIBRATION, 1)):
            self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, i, 1e6 / hz)

    def _rx(self):
        self._connect()
        while self.running:
            try:
                msg = self.m.recv_match(blocking=True, timeout=0.5)
            except Exception:
                msg = None
                self.m.close()
                clock.sleep(0.3)
                self._connect()
            # only the controller itself: it also passes on the MTF-01's raw messages, which must not be mixed with its own
            if msg is None or msg.get_srcSystem() != 1 or msg.get_srcComponent() != 1:
                continue
            self._handle(msg, clock.now())

    def _time(self, ms, now):
        """Controller clock to our clock: the smallest delay seen recently is the true offset."""
        self.offs.append(now - ms / 1000)
        self.offset = min(self.offs) - 0.002
        return ms / 1000 + self.offset

    def _handle(self, m, now):
        k = m.get_type()
        self.last[k] = now
        if k == 'ATTITUDE':
            self.att.add(self._time(m.time_boot_ms, now), (m.roll, m.pitch, 0.0, wrap(math.pi / 2 - m.yaw)))
        elif k == 'LOCAL_POSITION_NED':
            self.pos.add(self._time(m.time_boot_ms, now), (m.y, m.x, -m.z, 0.0, m.vy, m.vx, -m.vz))
        elif k == 'DISTANCE_SENSOR' and m.orientation == 25:
            self.rng = m.current_distance / 100
            if self.on_range:
                self.on_range(now, self.rng)
        elif k == 'OPTICAL_FLOW' and self.on_flow:
            self.on_flow(now, m.flow_comp_m_x, m.flow_comp_m_y, m.quality)
        elif k == 'HEARTBEAT' and m.autopilot == M.MAV_AUTOPILOT_ARDUPILOTMEGA:
            self.beat, self.mode, self.armed = now, m.custom_mode, bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
        elif k == 'SYS_STATUS':
            self.volts, self.amps, self.left = m.voltage_battery / 1000, max(0, m.current_battery) / 100, m.battery_remaining / 100
            self.sensors = m.onboard_control_sensors_health
        elif k == 'EKF_STATUS_REPORT':
            self.ekf = m.flags
            self.ekf_var = (m.velocity_variance, m.pos_horiz_variance, m.pos_vert_variance, m.compass_variance)
        elif k == 'VIBRATION':
            self.vibe = (m.vibration_x, m.vibration_y, m.vibration_z)
        elif k == 'COMMAND_ACK':
            self.acks[m.command] = (now, m.result)
        elif k == 'PARAM_VALUE':
            self.params[m.param_id] = m.param_value
        elif k == 'STATUSTEXT':
            self.texts.append((now, m.text))
            self.log(f'FC: {m.text}')

    # ---- outputs ----
    def vision(self, t, x, y, z, roll, pitch, yaw, err, z_ok=True):
        c = [float('nan')] * 21
        v = math.sqrt(err ** 3 / 3)
        c[0] = c[6] = c[11] = v
        c[15] = c[18] = c[20] = math.sqrt((0.05 if z_ok else 2.0) ** 3 / 3)
        self.send(lambda m: m.vision_position_estimate_send(int(t * 1e6), y, x, -z, roll, pitch, wrap(math.pi / 2 - yaw), c, 0))

    def setpoint(self, p, v, a, yaw, rate):
        self.send(lambda m: m.set_position_target_local_ned_send(int(clock.now() * 1000) & 0xFFFFFFFF, 1, 1, M.MAV_FRAME_LOCAL_NED, 0,
                                                                 p[1], p[0], -p[2], v[1], v[0], -v[2], a[1], a[0], 0, wrap(math.pi / 2 - yaw), -rate))

    def origin(self):
        # Any place except 0, 0 works: there is no GPS or compass, the controller only needs a zero point for its map.
        self.send(lambda m: m.set_gps_global_origin_send(1, 100000000, 100000000, 100000))

    def set_mode(self, mode):
        self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)

    def arm(self):
        self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def takeoff(self, h):
        self.command(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, h)

    def kill(self):
        for _ in range(3):
            self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)

    def get_param(self, name, timeout=1.0):
        for _ in range(3):
            self.params.pop(name, None)
            self.send(lambda m: m.param_request_read_send(1, 1, name.encode(), -1))
            t = clock.now()
            while clock.now() - t < timeout:
                if name in self.params:
                    return self.params[name]
                clock.sleep(0.01)
        return None

    def set_param(self, name, value):
        for _ in range(4):
            self.params.pop(name, None)
            self.send(lambda m: m.param_set_send(1, 1, name.encode(), float(value), M.MAV_PARAM_TYPE_REAL32))
            t = clock.now()
            while clock.now() - t < 0.7:
                if name in self.params:
                    return abs(self.params[name] - value) < 1e-3 * max(1, abs(value))
                clock.sleep(0.005)
        return False

    def close(self):
        self.running = False
        try:
            self.m.close()
        except Exception:
            pass

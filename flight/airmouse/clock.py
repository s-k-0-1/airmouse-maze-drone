"""Time for the whole program. On the drone this is the computer's own clock. In simulation it is the simulation's
clock, so that a busy PC slows everything down together instead of distorting the flight."""
import mmap
import os
import struct
import time

_f = os.environ.get('AIRMOUSE_CLOCK')
if _f:
    _m = mmap.mmap(os.open(_f, os.O_RDONLY), 8, prot=mmap.PROT_READ)

    def now():
        return struct.unpack('<d', _m[:8])[0]

    def sleep(s):
        end, limit = now() + s, time.monotonic() + 5 + 5 * s
        while now() < end and time.monotonic() < limit:
            time.sleep(0.0006)
else:
    now, sleep = time.monotonic, time.sleep

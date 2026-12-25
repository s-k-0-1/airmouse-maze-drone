"""python3 -m tests.check_slip [maze] [off] : the position is knocked away several times. The drone must notice, repair and finish.
"off" shows what happens without the repair."""
import json
import sys

from airmouse.nav import warm_up
from airmouse.slam import Slam
from sim import quick

if __name__ == '__main__':
    warm_up()
    if 'off' in sys.argv:
        Slam.repair = lambda *a: None
    r = quick.run(sys.argv[1] if len(sys.argv) > 1 else '317', slips=((60, 0.2, 0.0), (120, -0.05, 0.24), (180, -0.28, 0.1), (240, 0.17, -0.17), (300, 0.0, 0.3)))
    print(json.dumps({k: r[k] for k in ('maze', 'state', 'cells', 'missed', 'wrong', 'time', 'closest', 'err_cm', 'err_max_cm', 'late_err_cm', 'fails', 'repairs')}))
    sys.exit(0 if r['cells'] >= 223 and r['missed'] == 0 and r['late_err_cm'] < 6 else 1)

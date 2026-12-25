"""Load or check the flight controller settings.
  python3 tools/fc_params.py check  /dev/ttyACM0            compares, changes nothing
  python3 tools/fc_params.py write  /dev/ttyACM0            writes common, tune and lucid settings
  python3 tools/fc_params.py save   /dev/ttyACM0 file.parm  saves the settings of our files as they are on the controller
Never writes while the motors are armed."""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))
from airmouse.app import ROOT, read_params  # noqa: E402
from airmouse.link import Link  # noqa: E402

FILES = ['common.parm', 'tune.parm', 'lucid.parm']


def main():
    what, port = sys.argv[1], sys.argv[2]
    names = sys.argv[3:] if what != 'save' else []
    want = read_params(*[ROOT / 'params' / f for f in names or FILES])
    link = Link(port, 115200)
    t = time.monotonic()
    while not link.beat and time.monotonic() - t < 15:
        time.sleep(0.1)
    if not link.beat:
        sys.exit('No answer from the flight controller')
    if what == 'save':
        out = Path(sys.argv[3])
        out.write_text(''.join(f'{k},{link.get_param(k):g}\n' for k in want if k in link.params or link.get_param(k) is not None))
        print('Saved', out)
        return
    if what not in ('check', 'write'):
        sys.exit(__doc__)
    bad = missing = 0
    for go in range(2 if what == 'write' else 1):  # some settings appear only after others are switched on
        bad = missing = 0
        for k, v in want.items():
            g = link.get_param(k, 0.4)
            if g is None:
                missing += 1
                print(f'{k}: not known to this controller' + (' yet' if go == 0 and what == 'write' else ''))
            elif abs(g - v) > 1e-3 * max(1, abs(v)):
                if what == 'write':
                    if link.armed:
                        sys.exit('Motors are armed: stopping')
                    if link.set_param(k, v):
                        print(f'{k}: {g:g} -> {v:g}')
                        continue
                bad += 1
                print(f'{k}: is {g:g}, file says {v:g}')
    print(f'{len(want)} settings, {bad} different, {missing} unknown.' + (' Power-cycle the controller, then run "check".' if what == 'write' else ''))
    link.close()
    sys.exit(1 if bad or missing else 0)


if __name__ == "__main__":
    main()

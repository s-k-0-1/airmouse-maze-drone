"""python3 -m tests.check_stubborn [maze] : one cell can never be completed. The drone must give up soon and fly home."""
import sys

from airmouse.brain import Brain
from airmouse.nav import warm_up
from airmouse.slam import N
from sim import quick


def run(maze='302', cell=(7, 7)):
    plain, old = quick.run(maze), Brain.refresh

    def refresh(self):
        old(self)
        if cell[1] * N + cell[0] not in self.gave:
            self.done[cell[1], cell[0]] = False
    Brain.refresh = refresh
    try:
        hard = quick.run(maze)
    finally:
        Brain.refresh = old
    extra = hard['time'] - plain['time']
    print(f"maze {maze}: normal {plain['time']} s, with a stubborn cell {hard['time']} s ({extra:+d} s), state {hard['state']}, missed survivors {hard['missed']}")
    return hard['state'] == 'DONE' and extra < 150 and hard['missed'] == 0


if __name__ == '__main__':
    warm_up()
    sys.exit(0 if run(*sys.argv[1:2]) else 1)

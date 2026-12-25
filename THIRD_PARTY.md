# Included work of others

The MIT licence in `LICENSE` covers our own code only. These files keep their own licences:

| File | What | Licence | Source |
|---|---|---|---|
| `flight/bin/arducopter` | ArduPilot Copter 4.6.3 for PC simulation, unchanged source, debug symbols removed | GPL-3.0 (`flight/bin/COPYING.txt`) | [ArduPilot, tag Copter-4.6.3](https://github.com/ArduPilot/ardupilot/tree/Copter-4.6.3) |
| `flight/firmware/arducopter*` | The same source built for the TBS Lucid H7 | GPL-3.0 (`flight/firmware/COPYING.txt`) | the same |
| `flight/models/yolo11n-pose.pt` | YOLO11n-pose network | AGPL-3.0 | [Ultralytics](https://github.com/ultralytics/ultralytics) |
| `flight/sim/live/vendor/`, `hardware/vendor/` | three.js | MIT (`LICENSE` in the folder) | [three.js](https://github.com/mrdoob/three.js) |

`flight/airmouse/people.py` uses the `ultralytics` package, which is AGPL-3.0. If you publish or sell a product with it, read that licence first
or use another detector.

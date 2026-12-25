# AirMouse flight software

The program for the Jetson, the settings for the Lucid H7, and a simulator that runs the **real ArduPilot firmware**
against simulated sensors. The same Python program flies in the simulator and on the drone; only the port names change.

```
RPLIDAR A1 ---USB---> Jetson: airmouse/ ---UART7---> Lucid H7: ArduPilot Copter 4.6.3 ---> motors
D455 --------USB--->  map, route, people              position filter, PID, failsafes <---UART4--- MTF-01
```

| Folder | What it is |
|---|---|
| `airmouse/` | Runs on the Jetson: laser driver, map, route planning, survivor search, ground station page |
| `params/` | ArduPilot settings: `common` (both), `tune` (PID gains), `lucid` (real board), `sim` |
| `config/drone.yaml` | Weights, sizes, sensor positions, ports, speed |
| `sim/` | The simulated world. `fly.py` = real firmware, `quick.py` = seconds per maze, for finding bugs |
| `tools/` | `bench.py` hardware check, `fc_params.py` load settings, `tune.py` compare PID gains |
| `firmware/`, `bin/` | ArduPilot 4.6.3 for the Lucid H7, and for the PC |
| `deploy/`, `DEPLOY.md` | Jetson install and the stages from bench to maze |

## Watch it live on this PC

First run `bash setup.sh` once in the main folder. Then, also there:

```
./run_sim.sh 317
```

Open http://localhost:8090, wait about 30 seconds for the checks, press **Start mission**. One screen shows the drone in the maze, its camera,
depth picture, laser scan, the map it draws, and what it is reacting to. The buttons push the drone, cut the laser or camera, or empty the battery.

## Fly without the screen

From here on, work in this folder with the Python that `setup.sh` made:

```
source ../.venv/bin/activate
python3 -m sim.fly 317 --speed 2
```

Break something 30 seconds after take-off: `--fault '{"lidar":false}@30'`. Others: `{"camera":false}`, `{"flow":false}`, `{"battery":0.25}`,
`{"push":[0.4,0,0]}`, `jetson`, `home`, `land`, `stop`. Fly a drone that differs from the settings: `--drone mass_kg=2.3 gust=1.5`.
Replay a finished flight: `tools/replay.py`.

## What is real here and what is not

- **Real:** ArduPilot's code (filter, PID, failsafes, arming checks), the MAVLink messages, the RPLIDAR A1 serial protocol, the whole navigation program.
- **Simulated:** air, motors, vibration level, walls, and all sensor noise. Several weights and motor values are estimates, marked "assumed" in `config/drone.yaml`.
- **Stand-in:** person detection inside the simulator, with an assumed 85 % success rate. The real YOLO network was tested separately on
  ordinary photos only: it finds people upright, lying sideways and upside down. It has not seen your camera or your maze yet.

## Tests

`python3 -m unittest discover tests` takes seconds. `python3 -m tests.check_stubborn 302` checks that one cell that cannot be
finished does not cost the whole battery, `python3 -m tests.check_slip 317` that a wrong position is noticed and repaired,
`python3 -m tests.check_carry 8` the carry test, `python3 -m tests.check_hand 8 hand` hand flying and AutoTune, `python3 -m tests.check_camera` the D455 code with a stand-in camera. Only full `sim.fly` missions count as proof of safe flying.

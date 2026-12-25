# AirMouse: GPS-Denied Maze Search Drone
### Autonomous indoor flight, live mapping and survivor detection

**A small drone flies alone into a maze it has never seen, draws the map, finds the survivors, and flies back
out through the same door. No GPS, no compass, no pilot.**

Position comes from a laser scanner, an optical flow sensor and the walls themselves. The whole search runs on an
NVIDIA Jetson Orin Nano; ArduPilot on a TBS Lucid H7 keeps the drone in the air. The **same program** flies in the
simulator and on the real drone, and the simulator runs the **real ArduPilot firmware**.

<img src="docs/images/live-flight.gif" width="900">

*One simulated mission, recorded from the live view and played four times faster. Left: the drone, its laser and its planned route.
Right: what its camera and laser see. Bottom right: the map it is drawing.*

> **Status:** works in simulation, **not yet flown on real hardware**. Follow the [stages](flight/DEPLOY.md) from the bench to the maze.

<img src="docs/images/architecture.svg" width="900">

---

# 1 · The drone and the survey

<img src="docs/images/drone-rotate.gif" width="760">

*Our own layout, drawn from the same numbers the simulator flies: 42.4 cm wide, so it fits a 1 m corridor.*

## How a survey flight works

| Phase | What the drone does | What it relies on |
|---|---|---|
| **Checks** | Refuses to start until sensors, settings, battery and position all agree | Everything |
| **Line up** | Finds the maze entrance from the pad and locks its map to the walls | Laser |
| **Take off** | Climbs to 1.15 m | Optical flow + laser |
| **Enter** | Flies through the opening and starts the map | Laser + flow |
| **Search** | Goes to the most useful unseen square, turns the camera into every corner, draws walls as it goes | Laser + flow, camera looks |
| **Confirm** | Marks a survivor only after many clear looks from the same place | Camera + depth |
| **Return** | When every square is checked, or the battery says so, takes the shortest known way out | Its own map |
| **Land** | Leaves the maze and lands on the pad it started from | Laser + flow |

The idea that makes it safe: **the Lucid always runs optical flow underneath.** If the Jetson stops or the laser goes
silent, the flight controller can still hold the drone level and land it. The loss costs the mission, not the drone.

## Seen live

| It finds a survivor | The map grows as it flies |
|:---:|:---:|
| <img src="docs/images/live-survivor.jpg" width="430"> | <img src="docs/images/live-above.jpg" width="430"> |
| Person seen by the camera, confirmed on the map | From above: true maze behind, the drone's own map bottom right |

| It reacts to walls | Home again |
|:---:|:---:|
| <img src="docs/images/live-follow.jpg" width="430"> | <img src="docs/images/live-landed.jpg" width="430"> |
| Nearest wall and speed limit, updated all the time | Landed on the pad: 6 of 6 survivors, 224 of 225 squares, no wall touched |

→ [How it works](docs/HOW_IT_WORKS.md) · [The task and its scoring](docs/PROBLEM.md)

---

# 2 · System architecture

```
RPLIDAR A1 ──USB──►┌───────────────────────────┐          ┌───────────────────────────┐
 5.5 turns/s       │  Jetson Orin Nano         │  UART7   │  TBS Lucid H7             │
RealSense D455 ───►│  map · route · survivors  │◄────────►│  ArduPilot Copter 4.6.3   │──► ESC ──► motors
 colour + depth    │  ground station page      │ MAVLink  │  position filter · PID    │
                   └───────────────────────────┘          │  failsafes                │◄── radio (safety pilot)
                                                          └───────────────────────────┘
                                              MTF-01 flow + height ──UART4──►┘
```

| Part of the program | Job | File |
|---|---|---|
| Laser driver | Reads the RPLIDAR A1 without any vendor library | `airmouse/lidar.py` |
| Mapping | Matches each scan to the map, knows walls lie on a 1 m grid, repairs a slipped position | `airmouse/slam.py` |
| Position | Joins laser, flow and height, and sends it to ArduPilot | `airmouse/nav.py` |
| Route planner | Smooth routes with the most room to every wall | `airmouse/planner.py` |
| Mission | Decides where to look next, confirms survivors, comes home | `airmouse/brain.py` |
| Person detector | YOLO pose network, in four directions so lying people are found | `airmouse/people.py` |
| Main program | Safety checks, flight commands, failure handling | `airmouse/app.py` |

No ROS and no visual odometry. That keeps it light: about a quarter of one PC core, plus the detector on the Jetson's GPU.

---

# 3 · Hardware

<img src="docs/images/drone-parts.png" width="900">

| Part | Component |
|---|---|
| Frame | 7-inch, 320 mm motor to motor, full guards, **at most 43 cm wide** |
| Motors / props / ESC | 2807 about 1300 KV ×4 · 7-inch props · 4-in-1 45 A, 6S, bidirectional DShot |
| Flight controller | **TBS Lucid H7**, ArduPilot Copter 4.6.3 (ready-made firmware in [`flight/firmware/`](flight/firmware/)) |
| Companion computer | **NVIDIA Jetson Orin Nano**, JetPack 6.1 or newer, on its own regulator |
| Laser | **SLAMTEC RPLIDAR A1** on top |
| Camera | **Intel RealSense D455** in front, tilted down 24° |
| Optical flow + height | **MicoAir MTF-01** underneath |
| Battery | 6S 5000 mAh |
| Radio | Any CRSF / ELRS / SBUS receiver, for the safety pilot and the motor stop switch |

| Taken apart | From above |
|:---:|:---:|
| <img src="docs/images/drone-apart.gif" width="470"> | <img src="docs/images/drone-top.png" width="430"> |

Turn the model yourself: [open the STL on GitHub](hardware/airmouse-drone.stl), or run the [viewer](hardware/README.md).

Full parts list, mounting positions and **wiring table** → [Hardware](docs/HARDWARE.md)

---

# 4 · Quick start: fly it on your PC

You need **Ubuntu 22.04 or newer** on a 64-bit PC. No drone, no ROS and no graphics card needed. On **Windows**, open PowerShell once and run
`wsl --install -d Ubuntu-22.04`, then do everything below inside Ubuntu.

```bash
git clone https://github.com/s-k-0-1/airmouse-maze-drone.git
cd airmouse-maze-drone
bash setup.sh        # about 2 minutes, installs into this folder only and runs all tests
./run_sim.sh         # starts the live simulation
```

Open **http://localhost:8090**, wait about 30 seconds until the checks pass, and press **Start mission**.
Then try to break it: push the drone, cut the laser, empty the battery.

ArduPilot, the detector's model file, the Lucid firmware and 60 mazes are all included. Another maze: `./run_sim.sh 312`.

---

# 5 · Put it on the real drone

> ⚠️ **Propellers off** until stage 6. Simulation cannot show vibration, wiring faults or a badly placed sensor.

**Jetson** (Ubuntu 22.04, JetPack 6.1 or newer). It installs PyTorch, the camera and laser drivers, and sets a slow first speed of 0.4 m/s:

```bash
git clone https://github.com/s-k-0-1/airmouse-maze-drone.git
cd airmouse-maze-drone/flight
bash deploy/install_jetson.sh
python3 tools/bench.py        # checks every connected part: all lines must say PASS
```

**Lucid H7:** flash `flight/firmware/arducopter_with_bl.hex`, then load all settings with one command:

```bash
python3 tools/fc_params.py write /dev/ttyACM0
```

| Stage | What | Propellers |
|---|---|---|
| 1–2 | Build and wire the frame | off |
| 3–4 | Lucid firmware and settings, Jetson install | off |
| 5 | Bench check, then the **carry test**: walk the drone through the maze by hand | off |
| 6 | First hover and AutoTune in an open hall | on, tethered |
| 7 | Failure tests in a small room | on, tethered |
| 8 | The maze, at 0.4 m/s first | on |

→ **[The full guide, stage by stage](flight/DEPLOY.md)** · [Troubleshooting](docs/TROUBLESHOOTING.md)

---

# 6 · Results

22 simulated flights on real ArduPilot firmware with one unchanged version of the program. **No wall touched, no crash.**

| Test | Flights | Result |
|---|---|---|
| Full missions in random mazes | 10 | Every survivor found, 225 of 225 squares, no false markers, 8 to 10 minutes each |
| Slow first-flight setting, 0.4 m/s | 1 | Full marks in 13.5 minutes |
| Drone that differs from its settings in several ways at once | 1 | Full marks, but only 1 cm from a wall |
| Laser, flow sensor, camera, battery or Jetson fails in flight | 6 | Flew home, landed safely, or carried on when the laser came back |
| Pushed from the side; pilot presses home, land or motors off | 4 | All obeyed, no wall touched |

**What these numbers do not say**

- Closest gap between guard and wall in the ten missions: 5.7 to 8.8 cm. At the slow setting it was 4.5 cm. That is little room for a real drone.
- For moments the drone misjudged its height by up to 29 cm, and was once 17 cm too low. Keep real people out of the maze during early flights.
- Finding people is a stand-in inside the simulator (85 % success assumed). The real network was only tried on ordinary photos.
- Weights, vibration and air are estimates until the drone is built. The PID values must be tuned on it.

---

# 7 · Documentation

| Doc | What's inside |
|---|---|
| **[Hardware](docs/HARDWARE.md)** | Parts, mounting positions, wiring, 3D model |
| **[Bench to maze](flight/DEPLOY.md)** | Every stage on the real drone, with a test after each step |
| **[How it works](docs/HOW_IT_WORKS.md)** | Mapping, position, routes, survivor check and failure handling |
| **[Troubleshooting](docs/TROUBLESHOOTING.md)** | Symptom → fix |
| **[Simulator and tools](flight/README.md)** | Fly without the screen, break things on purpose, replay a flight |
| **[The task](docs/PROBLEM.md)** | The NIDAR AirMouse maze and its scoring |

---

# 8 · Repository structure

```
airmouse-maze-drone/
├── setup.sh                 ← prepares the simulation, one command
├── run_sim.sh               ← starts the live simulation
│
│ ── THE DRONE ──────────────────────────────────────────────────────────
├── flight/
│   ├── airmouse/            ← the program that flies: laser, map, routes, mission, detector
│   ├── config/drone.yaml    ← sizes, weights, sensor positions, speed   (edit this one)
│   ├── params/              ← ArduPilot settings: common, PID, Lucid, hand flying
│   ├── firmware/            ← ArduPilot 4.6.3 for the TBS Lucid H7
│   ├── models/              ← YOLO11n-pose person detector
│   ├── deploy/              ← Jetson install script and service file
│   ├── tools/               ← bench check, settings loader, PID and replay tools
│   └── DEPLOY.md            ← from the bench to the maze
│
│ ── THE SIMULATOR ──────────────────────────────────────────────────────
│   ├── sim/                 ← world, sensors, live view and 60 mazes
│   ├── bin/                 ← ArduPilot 4.6.3 for the PC
│   └── tests/               ← tests of every part
│
│ ── THE MODEL ──────────────────────────────────────────────────────────
├── hardware/                ← 3D model, viewer and STL
│
│ ── THE REST ───────────────────────────────────────────────────────────
├── docs/                    ← documentation and pictures
└── browser-sim/             ← the first, simpler simulator (JavaScript), kept for reference
```

---

# 9 · Key design decisions

- **Laser first, not visual odometry.** Plain walls give a camera little to hold on to. The laser measures them in any light; the camera only has to find people.
- **The maze helps.** Walls lie on a 1 m grid, so the map corrects its own drift instead of collecting it.
- **Real firmware in the loop.** The simulator talks to the actual ArduPilot code, so its filters, PID and failsafes are tested too.
- **One program, two worlds.** Only the port names differ between the simulator and the drone.
- **Every failure has an answer.** Laser, camera, flow, battery and Jetson are each cut in flight during testing.
- **One look is not enough.** A survivor is marked only after many clear looks that agree on the place.

---

## Safety and privacy

The ground station page only answers on the drone itself until you set a word of your own as `gcs.key` in `config/drone.yaml`.
There are no passwords in this repository. Always fly with a safety pilot, eye protection and a tested motor stop switch.

## Credits and licence

Built for the task set by the NIDAR AirMouse challenge; not an official NIDAR project.
Our code: MIT, see [LICENSE](LICENSE). ArduPilot is GPL-3.0 and the YOLO model AGPL-3.0: see [THIRD_PARTY.md](THIRD_PARTY.md).

# From simulation to the real drone

Do the stages in order. **Do not start a stage until the one before it passes.** No simulation can promise a
crash-free first flight: vibration, wiring, a loose guard or a badly placed laser only show up on real parts.
These stages are there so that such faults show up while the propellers are off or the drone is tied down.

## 1. Parts for the new frame

| Part | What to buy | Why |
|---|---|---|
| Frame | 7-inch, about 320 mm motor to motor | Fits a 1 m corridor. A 650 mm frame is about 90 cm across with propellers and does not |
| Guards | Full rings, outside width of the drone **at most 43 cm** | Rule 8.30. The software plans for 42.4 cm |
| Motors, propellers | 2807, about 1300 KV, 7-inch | Simulated hover uses about a fifth of full thrust |
| ESC | 4-in-1, 45 A or more, 6S, **bidirectional DShot** | The vibration filter needs motor speed |
| Battery | 6S 5000 mAh | About 14 minutes in simulation. Missions take 8 to 10 |
| Jetson regulator | Own 5 V 5 A or 9-19 V supply that suits your carrier board | The Lucid's 5 V output (3 A) must not power the Jetson |
| Radio | Any CRSF/ELRS/SBUS receiver | Safety pilot and motor stop switch. Always needed |
| Electronics | Lucid H7, Orin Nano, RPLIDAR A1, D455, MTF-01 | See [Hardware](../docs/HARDWARE.md) |

Weigh the finished drone. Put weight, motor distance, guard radius and sensor positions in `config/drone.yaml`,
then repeat the simulation. The simulated drone still flew cleanly at 2.3 kg,
with a quarter weaker motors, or with half as much more wind. With several of these at once it touched a wall. If yours weighs more than 2.1 kg or is
wider than 43 cm, do not fly it before the simulation passes with your numbers. `FLOW_POS` and `RNGFND1_POS` in `params/common.parm` need the measured MTF-01 position too.

## 2. Mounting and wiring

- **RPLIDAR A1**: on top, level, nothing blocking its view. USB to the Jetson.
- **D455**: front, tilted down **24 degrees**, USB 3 to the Jetson.
- **MTF-01**: underneath, lens down, 4 cm or more above the floor when landed, nothing in its view.
- **Lucid H7**: soft mounted at the centre of the frame.

| From | To |
|---|---|
| MTF-01 TX, 5V, GND | Lucid **R4**, 5V, GND |
| Jetson pin 8 (TX) | Lucid **R7** |
| Jetson pin 10 (RX) | Lucid **T7** |
| Jetson pin 6 (GND) | Lucid GND |
| Receiver TX, RX | Lucid **R6**, **T6** |

Set the MTF-01 to its ArduPilot MAVLink mode with MicoAir's own tool first.

## 3. Lucid H7 firmware

Read the exact name on your board. The files in `firmware/` are for **TBS LUCID H7** (board
number 5250) only, not the V3, Wing, AIO or Pro versions: those need their own build. They are official ArduPilot Copter 4.6.3
source, unchanged, the same version the simulation flies.

1. First time: hold the boot button, plug in USB, and load `arducopter_with_bl.hex` with STM32CubeProgrammer.
2. The arrow on the Lucid must point forward, components up. If you mount it differently, set `AHRS_ORIENTATION` first.
   In Mission Planner: calibrate the accelerometer, then "Calibrate level", then the radio.
3. With the drone on USB and the battery unplugged:

```
python3 tools/fc_params.py write /dev/ttyACM0
```

4. Power-cycle, then run the same line with `check`. It must report 0 different and 0 unknown.
5. **Propellers off**: Mission Planner, Motor Test. A = front right, then clockwise. If the order is wrong set
   `FRAME_TYPE` to 1 (ArduPilot order) or 12 (Betaflight order). In both, seen from above: **front right and rear left
   turn counter-clockwise, front left and rear right turn clockwise**. Fix a wrong direction in the ESC tool.

## 4. Jetson

On the Jetson (JetPack 6.1 or newer):

```
git clone https://github.com/s-k-0-1/airmouse-maze-drone.git
cd airmouse-maze-drone/flight
bash deploy/install_jetson.sh
```

This installs the Python packages, PyTorch for the Jetson's GPU, `ultralytics`, the camera library and the device names, and sets the first speed to 0.4 m/s.
The script has been checked, but **not yet run on a real Jetson**: read what it prints. No internet on the Jetson? `bash deploy/pack.sh` on the PC
makes one small file with the program and prints how to copy it; the packages still have to be installed.

The model file is already in `models/` (YOLO11n-pose from Ultralytics, AGPL-3.0 licence). To make it faster on the Jetson, convert it once:

```
yolo export model=models/yolo11n-pose.pt format=engine half=True batch=4 imgsz=640 device=0
```

then set `camera.model: models/yolo11n-pose.engine` in `config/drone.yaml`. Each picture is searched in four orientations, because the network
misses people lying sideways otherwise. `tools/bench.py` must show more than 4 pictures per second.

If the D455 is not found although it is plugged into USB 3, the ready-made `pyrealsense2` does not fit your JetPack kernel. Build librealsense with
`-DFORCE_RSUSB_BACKEND=ON -DBUILD_PYTHON_BINDINGS=ON` instead.

If another program (such as your `mavlink-routerd`) uses the serial port or the camera, stop it first.

## 5. Bench test, propellers OFF

Stand the drone on the pad, looking into the maze:

```
python3 tools/bench.py
```

Everything must say PASS. The optical flow quality may read 0 on the ground: that is normal. Then by hand:

- Hold a board in front of the drone. The printed direction must be about 0. If not, change `lidar.yaw_deg`.
- **Carry test.** This is the most important one. In the maze, propellers off:

```
python3 -m airmouse.app --carry
```

  Put the drone on the pad until the log says it is lined up, lift it level to 1.1 m and walk slowly through the maze, forwards and sideways,
  for at least a minute. Stay close behind the drone, within an arm's length: the program ignores what is
  right behind it, but not other people nearby. Stop with Ctrl+C. It must say **PASS Optical flow direction**.
  If it says FAIL, do not fly: with a turned MTF-01 the drone would run away. The map on the ground station page must match the maze.
- **Person detector**, during the carry test: lay a helper or the dummy you will use on the floor, sitting and lying, in good and poor light.
  A numbered marker must appear within 20 cm of the right place. Repeat with bags and boxes: no marker may appear. This has only been tested
  with ordinary photos, not with your camera.
- Lift it 1 m: the height must read about 1.0.
- Arm with the radio and flip channel 7: motors must stop at once.

## 6. First hover and PID, in an open hall, no maze

Safety: 5 m clear space, net or tether, eye protection, second person, finger on the motor stop.

In an open hall there is no maze for the laser, so the normal settings refuse to arm. Load the hand-flying settings first, then power-cycle:

```
python3 tools/fc_params.py write /dev/ttyACM0 hand.parm
```

1. Take off by hand in ALT_HOLD, hover 1 minute at 1.5 m, land. The drone holds its height but drifts sideways: that is normal, steer it.
   Shaking, a rising tone or a hot motor: land and stop.
2. Look at the log in Mission Planner: `VIBE` below 30, no clipping, hover throttle 0.15 to 0.30.
3. Vibration filter: set `INS_RAW_LOG_OPT` to 9 (raw gyro before and after the filter), hover 1 minute, land, set it back to 0. Open the log in
   ArduPilot's web "Filter Review" tool: the motor peaks must be gone after the filter.
4. **AutoTune**: the gains in `params/tune.parm` are calculated, not measured, so tune them on the real drone. Hover in ALT_HOLD,
   switch channel 8 on and keep the drone in place with the sticks until it says finished. **Land with the switch still on** to keep the result.
   Do it three times, with `AUTOTUNE_AXES` 1 (roll), 2 (pitch) and 4 (yaw). Then save the result **before** you write any other settings:

```
python3 tools/fc_params.py save /dev/ttyACM0 params/tuned-real.parm
```

   Copy the `ATC_` lines from `tuned-real.parm` into `params/tune.parm`, otherwise the next step overwrites them. If `ATC_RAT_RLL_P` changed by
   more than 3 times, stop and find out why. Then go back to the maze settings, power-cycle and check:

```
python3 tools/fc_params.py write /dev/ttyACM0
```

```
python3 tools/fc_params.py check /dev/ttyACM0
```

5. Build four walls of 1 m panels, about 5 x 4 m. Hover in LOITER with the program running: it must stay within 10 cm for a minute.

## 7. Failure tests in that small room, with a tether

| Do this at 1 m height | Must happen |
|---|---|
| Stop the program: `pkill -f airmouse.app` | Lands by itself within a few seconds |
| Unplug the laser | Holds 3 s, then lands straight down |
| Unplug the MTF-01 | Within about 2 s it moves to empty floor and lands |
| Unplug the camera | After 4 s it flies home |
| Press "Land here" | Moves to floor it has seen to be empty (never beside a survivor) and lands |
| Switch to LOITER on the radio | Pilot has control at once |
| Radio off | The mission continues; in ALT_HOLD or LOITER it lands |

## 8. Real maze

The installed program starts with `mission.speed: 0.4`. Go to 0.55 and then 0.7 only after three clean flights in a row at each speed.
In simulation the guard comes as close as 2 to 6 cm to a wall in strong turbulence. If the real drone comes closer than 10 cm at 0.4 m/s, stop and find out why.

```
python3 -m airmouse.app
```

Open `http://127.0.0.1:8080` on the Jetson. To use a laptop, set `gcs.key` to a word of your own in `config/drone.yaml` and
open `http://<jetson address>:8080/?key=<word>`. Press **Start mission** when every check has a tick.

Logs are in `~/airmouse_logs` on the Jetson and on the Lucid's SD card. Keep both from every flight.

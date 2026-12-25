# Hardware

<img src="images/drone-parts.png" width="900">

## Parts

| Part | What to buy | Why |
|---|---|---|
| Frame | 7-inch, about 320 mm motor to motor | Fits a 1 m corridor |
| Guards | Full rings, outside width of the drone **at most 43 cm** | Required by the rules. The software plans for 42.4 cm |
| Motors, propellers | 2807, about 1300 KV, 7-inch | Simulated hover uses about a fifth of full thrust |
| ESC | 4-in-1, 45 A or more, 6S, **bidirectional DShot** | The vibration filter needs motor speed |
| Battery | 6S 5000 mAh | About 14 minutes in simulation; missions take 8 to 10 |
| Flight controller | TBS **Lucid H7** (not V3, Wing, AIO or Pro) | The included firmware is for this board only |
| Computer | NVIDIA Jetson Orin Nano with JetPack 6.1 or newer | Navigation and person detector |
| Jetson regulator | Own supply that suits your carrier board (5 V 5 A, or 9–19 V) | The Lucid's 5 V output (3 A) must not power the Jetson |
| Laser | SLAMTEC RPLIDAR A1 with its USB adapter | Position and walls |
| Camera | Intel RealSense D455 | People and distance |
| Flow sensor | MicoAir MTF-01 | Movement over the floor, and height |
| Radio | Any CRSF, ELRS or SBUS receiver | Safety pilot and motor stop switch. Always needed |

## Where everything goes

| Part | Position from the centre of the drone |
|---|---|
| RPLIDAR A1 | On top, level, laser plane 7 cm up, nothing in its view |
| D455 | 12 cm forward, tilted **24° down** |
| MTF-01 | 5 cm back, 5 cm down, lens down, arrow forward, 4 cm or more above the floor when landed |
| Lucid H7 | In the centre, soft mounted, arrow forward |
| Jetson | Between the plates |
| Battery | Across, under the lower plate |

If yours sit elsewhere, measure and change `flight/config/drone.yaml`, and `FLOW_POS` and `RNGFND1_POS` in `flight/params/common.parm`.
Then fly the simulation again before the real drone.

## Wiring

| From | To |
|---|---|
| MTF-01 TX, 5V, GND | Lucid **R4**, 5V, GND |
| Jetson pin 8 (TX) | Lucid **R7** |
| Jetson pin 10 (RX) | Lucid **T7** |
| Jetson pin 6 (GND) | Lucid GND |
| Receiver TX, RX | Lucid **R6**, **T6** |
| RPLIDAR A1 | Jetson USB |
| D455 | Jetson USB 3 |
| ESC motor signals, telemetry, current sensor | Lucid ESC plug |
| Battery | ESC, and the Jetson regulator |

## 3D model

See [hardware/](../hardware/README.md) for the STL and the viewer that takes the drone apart.

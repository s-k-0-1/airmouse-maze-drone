# Troubleshooting

## Simulation on the PC

| Symptom | Fix |
|---|---|
| `setup.sh`: "Run this in Ubuntu" | You are in PowerShell or Git Bash. Open Ubuntu first: type `wsl` |
| `setup.sh` or `run_sim.sh`: "Permission denied" | Start them with `bash setup.sh` and `bash run_sim.sh` |
| `$'\r': command not found` | Windows changed the line endings. Clone again **inside** Ubuntu with `git clone` |
| http://localhost:8090 does not open | The first start needs about a minute. In WSL, `wsl --shutdown` in PowerShell and a new start repairs a stuck network |
| "Address already in use" | Another simulation is running. Stop it with Ctrl+C, or use `./run_sim.sh 317 --port 8091 --instance 1` |
| The picture jerks | Close other heavy programs. The flight itself runs on its own clock |
| "The simulation ended before a mission was finished" | Look in `/tmp/airmouse0/`: `app.out`, `world.log` and `fc.log` |

## Jetson

| Symptom | Fix |
|---|---|
| "PyTorch with GPU is still missing" | Check that JetPack is 6.1 or newer: `cat /etc/nv_tegra_release` must say R36, revision 4 or higher. Then run the script again |
| D455 not found on USB 3 | The ready-made `pyrealsense2` does not fit your kernel. Build librealsense with `-DFORCE_RSUSB_BACKEND=ON -DBUILD_PYTHON_BINDINGS=ON` |
| `/dev/rplidar` missing | Unplug and plug the laser. Log out and in once after the install |
| "Permission denied" on a port | Log out and in once: the script added you to the `dialout` group |
| No answer from the flight controller | TX and RX must cross. Did you load the settings into the Lucid? Is another program using `/dev/ttyTHS1`? |

## Bench check

| It says | Do this |
|---|---|
| FAIL Optical flow direction | **Do not fly.** The MTF-01 is turned. Its arrow must point forward |
| FAIL RPLIDAR A1 | Nothing may cover it. Check the USB cable and its power |
| Direction of the board in front is not about 0 | Set `lidar.yaw_deg` in `config/drone.yaml` |
| FAIL Camera and person detector, fewer than 4 pictures/s | Convert the model once, see stage 4 in [DEPLOY.md](../flight/DEPLOY.md) |
| Settings differ | `python3 tools/fc_params.py write /dev/ttyACM0`, then power-cycle |

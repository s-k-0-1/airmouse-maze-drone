#!/bin/bash
# Run on the Jetson (Ubuntu 22.04, JetPack 6) inside the flight folder:  bash deploy/install_jetson.sh
# Installs everything the drone program needs. It does not start the program and does not touch the flight controller.
set -e
cd "$(dirname "$0")/.."
[ "$(uname -m)" = aarch64 ] || { echo "This is not the Jetson. Nothing was changed."; exit 1; }
python3 -m pip --version >/dev/null 2>&1 || { echo "Installing pip (asks for your password)"; sudo apt-get update -qq; sudo apt-get install -y python3-pip; }
gpu() { python3 -c "import torch; assert torch.cuda.is_available()" 2>/dev/null; }

echo "1/5 Python packages for your user"
# PyTorch for JetPack 6 is safest with NumPy 1
python3 -m pip install --user "numpy>=1.24,<2" numba pymavlink pyserial pyyaml
python3 -c "import pyrealsense2" 2>/dev/null || python3 -m pip install --user pyrealsense2

echo "2/5 PyTorch with GPU, for the person detector"
if ! gpu; then
  # The addresses below are the ones in Ultralytics' Jetson guide for JetPack 6.1: https://docs.ultralytics.com/guides/nvidia-jetson/
  if grep -qE 'R36 .*REVISION: ([4-9]|[1-9][0-9])' /etc/nv_tegra_release 2>/dev/null; then
    if ! dpkg -l 2>/dev/null | grep -q 'libcudss'; then
      T=$(mktemp -d); D=cudss-local-tegra-repo-ubuntu2204-0.7.1
      wget -q --show-progress -P "$T" "https://developer.download.nvidia.com/compute/cudss/0.7.1/local_installers/${D}_0.7.1-1_arm64.deb"
      sudo dpkg -i "$T/${D}_0.7.1-1_arm64.deb"
      sudo cp /var/$D/cudss-*-keyring.gpg /usr/share/keyrings/
      sudo apt-get update -qq; sudo apt-get install -y cudss; rm -r "$T"
    fi
    W=https://github.com/ultralytics/assets/releases/download/v0.0.0
    python3 -m pip install --user $W/torch-2.10.0-cp310-cp310-linux_aarch64.whl $W/torchvision-0.25.0-cp310-cp310-linux_aarch64.whl "numpy>=1.24,<2"
  else
    echo "   These PyTorch files need JetPack 6.1 or newer. Yours: $(head -1 /etc/nv_tegra_release 2>/dev/null || echo unknown)"
  fi
fi
if gpu; then
  python3 -m pip install --user ultralytics "opencv-python<4.12" "numpy>=1.24,<2"
  gpu || { echo "   STOP: installing ultralytics replaced the GPU version of PyTorch. Run this script again."; exit 1; }
  python3 -c "import torch, numpy; torch.zeros(2).cuda().cpu().numpy(); print('   PyTorch, GPU and NumPy work together')"
else
  echo "   NOTE: PyTorch with GPU is still missing, so no person can be found. Install it for your JetPack version, then run this script again."
fi

echo "3/5 Device names (asks for your password)"
sudo cp deploy/99-airmouse.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout "$USER"

echo "4/5 Free the serial port on pins 8 and 10"
sudo systemctl disable --now nvgetty 2>/dev/null || true

echo "5/5 Service file (installed, not switched on) and a safe first speed"
sed "s#__USER__#$USER#; s#__DIR__#$PWD#" deploy/airmouse.service | sudo tee /etc/systemd/system/airmouse.service >/dev/null
sudo systemctl daemon-reload
# only the first time, so that running this again does not undo a speed you raised later
if [ ! -e .installed ]; then
  sed -i 's/^  speed: [0-9.]* .*/  speed: 0.4               # first real flights. See stage 8 in DEPLOY.md before raising it/' config/drone.yaml
  grep -q '^  speed: 0.4 ' config/drone.yaml; touch .installed
fi
grep '^  speed:' config/drone.yaml
echo "Done. Log out and in again, propellers OFF, then:  python3 tools/bench.py"

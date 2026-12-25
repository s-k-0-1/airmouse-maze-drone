#!/bin/bash
# One command that prepares the full simulation on Ubuntu 22.04 or newer (also inside WSL on Windows):   bash setup.sh
# It installs only into this folder. Python packages go to .venv, nothing else on the computer is changed.
set -e
cd "$(dirname "$0")"
say() { printf '\n\033[1m%s\033[0m\n' "$*"; }
[ "$(uname -s)" = Linux ] || { echo "Run this in Ubuntu. On Windows: open PowerShell, run  wsl --install -d Ubuntu-22.04  and start this again inside Ubuntu."; exit 1; }
if [ "$(uname -m)" = aarch64 ] && [ -f /etc/nv_tegra_release ]; then echo "This is a Jetson. Run  bash flight/deploy/install_jetson.sh  instead."; exit 1; fi

say "1/4 Python"
python3 -c 'import sys; sys.exit(sys.version_info < (3, 10))' || { echo "Python 3.10 or newer is needed. Ubuntu 22.04 has it."; exit 1; }
if ! python3 -c 'import ensurepip, venv' 2>/dev/null; then
  echo "Installing python3-venv. Ubuntu may ask for your password."
  sudo apt-get update -qq && sudo apt-get install -y -qq python3-venv
fi
[ -x .venv/bin/python ] || python3 -m venv .venv
.venv/bin/python -m pip install -q --disable-pip-version-check -r flight/requirements.txt
.venv/bin/python -c 'import numba, numpy, pymavlink; print("numpy", numpy.__version__, " numba", numba.__version__)'

say "2/4 ArduPilot 4.6.3 for this computer"
chmod +x flight/bin/arducopter run_sim.sh 2>/dev/null || true
if flight/bin/arducopter --help 2>&1 | grep -q -- --model; then echo "The ready-made program works here."
else echo "The ready-made program does not run on this computer. Building it from source, about 10 minutes."; bash flight/sim/build_ardupilot.sh; fi

say "3/4 Tests of every part"
cd flight && ../.venv/bin/python -W ignore -m unittest discover tests && cd ..

say "4/4 Ready"
echo "Start the live simulation:   ./run_sim.sh"
echo "Then open http://localhost:8090 in your browser, wait for the checks and press Start mission."

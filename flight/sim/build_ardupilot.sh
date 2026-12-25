#!/bin/bash
# Builds the ArduPilot simulator program from the official source into flight/bin. Only needed when the ready-made one does not run.
set -e
cd "$(dirname "$0")/.."
sudo apt-get install -y -qq git build-essential python3-dev python3-venv pkg-config
W=build-ardupilot; mkdir -p $W bin
[ -d $W/ardupilot ] || git clone --depth 1 --branch Copter-4.6.3 --recurse-submodules --shallow-submodules https://github.com/ArduPilot/ardupilot.git $W/ardupilot
[ -x $W/venv/bin/python ] || python3 -m venv $W/venv
$W/venv/bin/python -m pip install -q "setuptools<81" empy==3.3.4 pexpect future lxml pymavlink packaging
export PATH="$PWD/$W/venv/bin:$PATH"
cd $W/ardupilot && ./waf configure --board sitl && ./waf copter && cd ../..
cp $W/ardupilot/build/sitl/bin/arducopter bin/arducopter
echo "Built bin/arducopter"

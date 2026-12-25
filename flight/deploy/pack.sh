#!/bin/bash
# Makes airmouse-jetson.tar.gz: only what the Jetson needs. Run in Ubuntu inside the flight folder:  bash deploy/pack.sh
set -e
cd "$(dirname "$0")/.."
PY=python3; [ -x ../.venv/bin/python ] && PY=../.venv/bin/python
$PY -W ignore -m unittest discover tests
T=$(mktemp -d)
mkdir -p "$T/airmouse-flight/tools"
cp -r airmouse config params deploy models DEPLOY.md "$T/airmouse-flight/"
cp tools/bench.py tools/fc_params.py "$T/airmouse-flight/tools/"
find "$T" -name __pycache__ -type d -prune -exec rm -r {} +
sed -i 's/^  speed: [0-9.]* .*/  speed: 0.4               # first real flights. See stage 8 in DEPLOY.md before raising it/' "$T/airmouse-flight/config/drone.yaml"
grep -q '^  speed: 0.4 ' "$T/airmouse-flight/config/drone.yaml"   # stop here if the safe speed was not set
if grep -rlI $'\r' "$T"; then echo 'These files have Windows line endings. Not packed.'; exit 1; fi
tar -czf airmouse-jetson.tar.gz -C "$T" airmouse-flight
rm -r "$T"
tar -tzf airmouse-jetson.tar.gz | grep -v '/$' | wc -l | sed 's/$/ files packed/'
echo "Copy it:   scp airmouse-jetson.tar.gz <user>@<jetson address>:"
echo "On the Jetson:   tar xzf airmouse-jetson.tar.gz && cd airmouse-flight && bash deploy/install_jetson.sh"

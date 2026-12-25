#!/bin/bash
# Live simulation:  ./run_sim.sh [maze]      then open http://localhost:8090     Stop it with Ctrl+C.
cd "$(dirname "$0")/flight" || exit 1
[ -x ../.venv/bin/python ] || { echo "Run  bash setup.sh  first."; exit 1; }
maze=${1:-317}; [ $# -gt 0 ] && shift
exec ../.venv/bin/python -m sim.live "$maze" "$@"

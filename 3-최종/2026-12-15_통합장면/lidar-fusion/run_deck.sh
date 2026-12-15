#!/bin/bash
set -eu
cd "$(dirname "$0")"
export PYTHONPATH="$PWD/scripts:$PWD/truck-team/scripts:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1
export DEMO_PYTHON="${DEMO_PYTHON:-$PWD/.venv-carla/bin/python}"
if [[ "${1:-}" == trial ]]; then
    exec "$DEMO_PYTHON" -B scripts/collect_timing_trials.py "deck-auto-$(date +%s)" --random-full 2 --seed 1213 --only-random 2
fi
exec bash run_demo.sh "$@"

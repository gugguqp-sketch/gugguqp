#!/bin/bash
set -eu
cd "$(dirname "$0")"
export PYTHONPATH="$PWD/scripts:$PWD/truck-team/scripts:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1
export DEMO_PYTHON="${DEMO_PYTHON:-$PWD/.venv-carla/bin/python}"
exec "$DEMO_PYTHON" -Bu scripts/test_drive_deck.py "$@"

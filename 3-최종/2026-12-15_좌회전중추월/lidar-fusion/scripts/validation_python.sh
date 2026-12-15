#!/usr/bin/env bash
set -eu
if [[ "${3:-}" == scripts/yongam_busy_intersection.py ]]; then
    exec "$VALIDATION_PYTHON" -B -u scripts/validation_input.py "${@:3}"
fi
exec "$VALIDATION_PYTHON" "$@"

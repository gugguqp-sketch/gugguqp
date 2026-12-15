#!/usr/bin/env bash
# 시험 전용: validation_python.sh 와 같음(추적 기록 없음 · 시간 측정용)
set -eu
if [[ "${3:-}" == scripts/yongam_busy_intersection.py ]]; then
    exec "$VALIDATION_PYTHON" -B -u scripts/validation_input.py "${@:3}"
fi
exec "$VALIDATION_PYTHON" "$@"

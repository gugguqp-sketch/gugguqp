#!/usr/bin/env bash
# 시험 전용: validation_python.sh 와 같되 추적기 입력 점 기록(--record-tracking)을 덧붙인다.
set -eu
if [[ "${3:-}" == scripts/yongam_busy_intersection.py ]]; then
    exec "$VALIDATION_PYTHON" -B -u scripts/validation_input.py "${@:3}" --record-tracking
fi
exec "$VALIDATION_PYTHON" "$@"

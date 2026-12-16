#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export MARKET_CROSS_TRACK=1 MARKET_NO_LEAD=1 DECK_LAYOUT=narrow
export MARKET_TRAFFIC_SEED="${MARKET_TRAFFIC_SEED:-2}"
export EGO_SPEED="${EGO_SPEED:-4.17}" DEMO_SIM_HZ=20 REAR_BIKE=0
unset AUTO_SPACE_S MARKET_STOP_AFTER_GATE MARKET_TRAFFIC_CROSSING
if [[ "${MARKET_TRAFFIC_SEED}" == 2 ]]; then
    # 기본 시드 2의 13대 계획에는 위반 차량이 없다. 이 옵션을 주면 난수 순서가 바뀐다.
    unset MARKET_TRAFFIC_RUNNER
else
    export MARKET_TRAFFIC_RUNNER=0
fi
case "${1:-manual}" in
    manual) ;;
    fixed-input)
        export VALIDATION_PYTHON="${DEMO_PYTHON:-$PWD/.venv-carla/bin/python}"
        export VALIDATION_CASE='{"case_id":"T01","space_frame":34,"run":false,"walker_x_trigger":-21.0}'
        export DEMO_PYTHON="$PWD/scripts/validation_python.sh"
        ;;
    *) printf '%s\n' '사용법: bash run_integrated.sh [manual|fixed-input]' >&2; exit 2 ;;
esac
exec bash run_deck.sh demo-cross-truck-parking hybrid 72 7

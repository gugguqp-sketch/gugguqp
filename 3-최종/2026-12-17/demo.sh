#!/bin/bash
set -eu
here=$(cd "$(dirname "$0")" && pwd)
bundle="$here/../2026-12-16/신호연동_통합시연"
cd "${DEMO_ROOT:?DEMO_ROOT에 준비한 통합 시연 경로를 지정하세요}"
export PYTHONPATH="$PWD/scripts:$PWD/truck-team/scripts:${PYTHONPATH:-}"
export DEMO_PYTHON="${DEMO_PYTHON:-$PWD/.venv-carla/bin/python}"
export OPENBLAS_NUM_THREADS=1
case "${1:-}" in
  check) mkdir -p results; "$DEMO_PYTHON" -B "$here/check.py"
    "$DEMO_PYTHON" -B -m unittest -v test_yongam_market_control test_yongam_monitor_analysis
    exec "$DEMO_PYTHON" -B scripts/test_yongam_monitor_extras.py ;;
  lane) exec bash run_deck.sh demo-paint-lanes "${2:-0.6}" "${3:-follow}" ;;
  snow) exec bash run_deck.sh snow-lidar 8 "${2:-72}" ;;
  drive) exec bash run_deck.sh demo-busy-snow "${2:-hybrid}" "${3:-72}" ;;
  wads)
    output=$(mktemp -d "$PWD/results/wads.XXXXXX")
    echo "$output"
    for n in 13 36; do for method in surface compact_surface; do
      "$DEMO_PYTHON" -B "$here/evaluate_wads.py" "${2:?ZIP 폴더}/seq$n-holdout.zip" --method "$method" --intensity-divisor 255 --output "$output/$n-$method"
    done; done ;;
  replay)
    name=demo-cross-truck-parking-20261216-192456-46024
    for part in telemetry.jsonl monitor-history.json; do
      mkdir -p "results/$name"
      if [[ ! -e "results/$name/$part" ]]; then
        gzip -dc "$bundle/검증/$name/$part.gz" >"results/$name/$part.tmp"
        mv "results/$name/$part.tmp" "results/$name/$part"
      fi
    done
    echo "http://127.0.0.1:18876/demo?run=$name&at=15.15"
    exec bash run_deck.sh monitor --port 18876 ;;
  *) echo 'check | lane 0.6 follow | snow 72 | drive hybrid 72 | wads ZIP폴더 | replay'; exit 2 ;;
esac

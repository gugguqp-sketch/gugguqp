#!/usr/bin/env bash
# 2026-11-04 이메일 묶음: 이전 run_demo 기본값과 최신 맵 혼용 방지.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
DEMO_PYTHON="${DEMO_PYTHON:-$PWD/.venv-carla/bin/python}"
ACTION="${1:-help}"
case "$ACTION" in
    server|check|check-server) exec bash run_demo.sh "$ACTION" ;;
    prepare)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        "$DEMO_PYTHON" -B scripts/yongam_urban_scene.py --config maps/yongam-parking-v3/korean-shops-signal-v13.json --output "results/email-scene-$(date +%Y%m%d-%H%M%S)-$$"
        exec "$DEMO_PYTHON" -B scripts/yongam_corner_finish.py --output "results/email-corner-$(date +%Y%m%d-%H%M%S)-$$" ;;
    drive|drive-monitor)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        DEMO_CONFIG=configs/yongam/complete-signal-v18.json
        if [[ "$ACTION" == drive-monitor ]]; then DEMO_CONFIG=configs/yongam/complete-signal-v19.json; fi
        exec "$DEMO_PYTHON" -B scripts/yongam_complete_trial.py --config "$DEMO_CONFIG" --output "results/email-$ACTION-$(date +%Y%m%d-%H%M%S)-$$" ;;
    monitor) exec "$DEMO_PYTHON" -B scripts/serve_yongam_monitor.py ;;
    verify)
        : "${2:?결과 폴더를 지정하세요.}"
        exec "$DEMO_PYTHON" -B scripts/verify_yongam_stopline.py "$2" ;;
    *) echo '이메일 최신본: bash run_email_demo.sh check|server|check-server|prepare|drive|monitor|drive-monitor|verify 결과폴더' ;;
esac

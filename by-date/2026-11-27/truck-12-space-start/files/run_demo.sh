#!/usr/bin/env bash
# 새 설치는 하지 않는다. 팀원 PC의 기존 CARLA/전용 Python 환경만 사용한다.
set -euo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_ROOT"
DEMO_PYTHON="${DEMO_PYTHON:-$PROJECT_ROOT/.venv-carla/bin/python}"
ACTION="${1:-help}"
if [[ "$ACTION" == "server" ]]; then
    : "${CARLA_ROOT:?먼저 CARLA_ROOT를 CARLA 0.9.15 압축 해제 폴더로 지정하세요.}"
    if pgrep -f '[/]CarlaUE4-Linux-Shipping' >/dev/null; then
        echo 'CARLA가 이미 실행 중입니다. 중복 실행하지 않습니다.'; exit 1
    fi
    cd "$CARLA_ROOT"
    exec ./CarlaUE4.sh -ResX=800 -ResY=600 -quality-level=Low -windowed -nosound
fi
if [[ "$ACTION" == "help" ]]; then
    echo '사용법: bash run_demo.sh check|check-server|server|prepare|demo|empty|intro|verify 결과폴더'
    echo 'T910 신호 시연: prepare-signal → signal → verify-stopline 결과폴더'
    echo '공통 경로 검사 선택 시험: prepare-signal → signal-common (직선 구간 실험, 기본 signal은v29 유지)'
    echo '빠른 좌회전·주차 고정flow: prepare-signal → signal-fast (기존 signal은 v29 유지)'
    echo '어린이 무단횡단(차 앞 멈칫 후 반대편 보도까지) 선택: prepare-signal → signal-fast-cross'
    echo '어린이 무단횡단(멈추지 않고 반대편 보도까지) 선택: prepare-signal → signal-fast-cross-nofreeze'
    echo '무단횡단(멈추지 않음) + 카메라 차선 유지 선택: prepare-signal → signal-fast-cross-camera'
    echo '센서 화면: 별도 터미널에서 monitor → 브라우저 http://127.0.0.1:8765'
    echo '교차로 혼합 교통 한 번: prepare-signal → truck-trial [시드] [current|occlusion|occlusion-strict] [LiDAR거리] [random|cutin|yield] [follow|fixed]'
    echo '교차로 혼합 교통 자동 반복: prepare-signal → truck-sweep [run_truck_sweep.py 옵션...] (끝나면 truck-report 결과폴더)'
    echo '오토바이 스페이스 출발: prepare-signal → truck-manual [cutin|yield] [current|occlusion] [LiDAR거리] [시드] [auto|pygame|terminal] (스페이스 = 출발, ESC 끝) · 모아 보기: truck-manual-report'
    echo '오토바이 직접 조작(방향키): truck-drive [같은 인자] (↑ 가속 ↓ 감속 ←→ 방향, ESC 끝)'
    exit 0
fi
if [[ ! -x "$DEMO_PYTHON" ]]; then
    echo '전용 Python 환경이 없습니다. docs/TEAM_UBUNTU_SETUP.md를 먼저 읽으세요.'; exit 1
fi
RUN_TAG="$(date +%Y%m%d-%H%M%S)-$$"
case "$ACTION" in
    monitor) exec "$DEMO_PYTHON" -B scripts/serve_yongam_monitor.py ;;
    check) exec "$DEMO_PYTHON" -B scripts/team_check.py ;;
    check-server) exec "$DEMO_PYTHON" -B scripts/team_check.py --server ;;
    prepare|prepare-signal)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        mkdir -p results
        SCENE_CONFIG=maps/yongam-parking-v3/korean-shops-v13.json
        if [[ "$ACTION" == "prepare-signal" ]]; then SCENE_CONFIG=maps/yongam-parking-v3/korean-shops-signal-v14.json; fi
        "$DEMO_PYTHON" -B scripts/yongam_urban_scene.py --config "$SCENE_CONFIG" --output "results/team-scene-$RUN_TAG"
        exec "$DEMO_PYTHON" -B scripts/yongam_corner_finish.py --output "results/team-corner-$RUN_TAG" ;;
    demo|empty|intro|signal|signal-common|signal-fast|signal-fast-cross|signal-fast-cross-nofreeze|signal-fast-cross-camera)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        mkdir -p results
        DEMO_CONFIG=configs/yongam/complete-v14.json
        if [[ "$ACTION" == "empty" ]]; then DEMO_CONFIG=configs/yongam/complete-none-v14.json; fi
        if [[ "$ACTION" == "signal" ]]; then DEMO_CONFIG=configs/yongam/complete-signal-v29.json; fi
        if [[ "$ACTION" == "signal-common" ]]; then DEMO_CONFIG=configs/yongam/complete-signal-v30.json; fi
        if [[ "$ACTION" == "signal-fast" ]]; then DEMO_CONFIG=configs/yongam/complete-signal-flow-fast-v10-rear.json; fi
        if [[ "$ACTION" == "signal-fast-cross" ]]; then DEMO_CONFIG=configs/yongam/complete-signal-flow-fast-v11-cross.json; fi
        if [[ "$ACTION" == "signal-fast-cross-nofreeze" ]]; then DEMO_CONFIG=configs/yongam/complete-signal-flow-fast-v11-cross-nofreeze.json; fi
        if [[ "$ACTION" == "signal-fast-cross-camera" ]]; then DEMO_CONFIG=configs/yongam/complete-signal-flow-fast-v12-cross-camera.json; fi
        ARGS=()
        if [[ "$ACTION" == "intro" ]]; then ARGS+=(--intro-only); fi
        exec "$DEMO_PYTHON" -B scripts/yongam_complete_trial.py --config "$DEMO_CONFIG" --output "results/team-$ACTION-$RUN_TAG" "${ARGS[@]}" ;;
    truck-trial)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        mkdir -p results
        exec "$DEMO_PYTHON" -B scripts/yongam_truck_trial.py --config configs/yongam/truck-occlusion-v1.json \
            --output "results/team-truck-$RUN_TAG" --seed "${2:-0}" --algorithm "${3:-current}" --lidar-range "${4:-45}" \
            --moto-type "${5:-random}" --camera "${6:-follow}" ;;
    truck-manual|truck-drive)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        mkdir -p results
        CONTROL=trigger; if [[ "$ACTION" == "truck-drive" ]]; then CONTROL=manual; fi
        exec "$DEMO_PYTHON" -B scripts/yongam_truck_trial.py --config configs/yongam/truck-occlusion-v1.json \
            --output "results/team-manual-$RUN_TAG" --moto-type "${2:-cutin}" --algorithm "${3:-current}" --lidar-range "${4:-100}" \
            --seed "${5:-$RANDOM}" --control "$CONTROL" --keys "${6:-auto}" ;;
    truck-manual-report)
        exec "$DEMO_PYTHON" -B scripts/collect_manual_runs.py "${2:-results}" ;;
    truck-sweep)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        mkdir -p results
        exec "$DEMO_PYTHON" -B scripts/run_truck_sweep.py "${@:2}" ;;
    truck-report)
        if [[ -z "${2:-}" ]]; then echo '결과 폴더(results/sweep-...)를 지정하세요.'; exit 1; fi
        exec "$DEMO_PYTHON" -B scripts/plot_truck_sweep.py "$2" ;;
    verify|verify-signal|verify-arrival|verify-flow|verify-stopline)
        if [[ -z "${2:-}" ]]; then echo '검증할 결과 폴더를 지정하세요.'; exit 1; fi
        VERIFY_SCRIPT=scripts/verify_yongam_parallel.py
        if [[ "$ACTION" == "verify-signal" ]]; then VERIFY_SCRIPT=scripts/verify_yongam_t_signal.py; fi
        if [[ "$ACTION" == "verify-arrival" ]]; then VERIFY_SCRIPT=scripts/verify_yongam_entry_arrival.py; fi
        if [[ "$ACTION" == "verify-flow" ]]; then VERIFY_SCRIPT=scripts/verify_yongam_flow.py; fi
        if [[ "$ACTION" == "verify-stopline" ]]; then VERIFY_SCRIPT=scripts/verify_yongam_stopline.py; fi
        exec "$DEMO_PYTHON" -B "$VERIFY_SCRIPT" "$2" ;;
    *) echo '알 수 없는 명령입니다. bash run_demo.sh help'; exit 1 ;;
esac

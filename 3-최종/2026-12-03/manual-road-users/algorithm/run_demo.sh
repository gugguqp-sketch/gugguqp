#!/usr/bin/env bash
# 새 설치는 하지 않는다. 팀원 PC의 기존 CARLA/전용 Python 환경만 사용한다.
set -euo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_ROOT"
DEMO_PYTHON="${DEMO_PYTHON:-$PROJECT_ROOT/.venv-carla/bin/python}"
ACTION="${1:-help}"
MONITOR_PORT="${YONGAM_MONITOR_PORT:-8769}"
LANE_RESULTS="${YONGAM_LANE_RESULTS:-$PROJECT_ROOT/../team-lidar-lanes-20261202/results}"

open_integrated_monitor() {
    local url="http://127.0.0.1:$MONITOR_PORT" state
    local -a args=(--port "$MONITOR_PORT")
    if [[ -d "$LANE_RESULTS" ]]; then args+=(--extra-results "$LANE_RESULTS"); fi
    monitor_status() {
        "$DEMO_PYTHON" -B - "$url" "$PROJECT_ROOT/results" "$LANE_RESULTS" <<'PY'
import json
from pathlib import Path
import sys
from urllib.error import HTTPError, URLError
from urllib.request import urlopen

address, default, lanes = sys.argv[1:]
wanted = [str(Path(default).resolve())]
if Path(lanes).is_dir():
    wanted.append(str(Path(lanes).resolve()))
try:
    with urlopen(address + '/api/monitor', timeout=.4) as response:
        server = json.load(response)
except HTTPError:
    sys.exit(2)
except URLError:
    sys.exit(1)
except (ValueError, TimeoutError):
    sys.exit(2)
sys.exit(0 if server == {'kind': 'yongam-lidar', 'results': wanted} else 2)
PY
    }
    state=0
    monitor_status || state=$?
    if (( state == 1 )); then
        mkdir -p "$PROJECT_ROOT/results"
        setsid -f "$DEMO_PYTHON" -B "$PROJECT_ROOT/scripts/serve_yongam_monitor.py" "${args[@]}" \
            </dev/null >> "$PROJECT_ROOT/results/integrated-monitor.log" 2>&1
        for (( attempt=0; attempt<20; attempt++ )); do
            state=0
            monitor_status || state=$?
            if (( state != 1 )); then break; fi
            sleep .15
        done
    fi
    if (( state == 0 )); then
        echo "통합 LiDAR 모니터 $url/demo"
        if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
            setsid -f xdg-open "$url/demo" </dev/null >/dev/null 2>&1
        fi
    else
        echo "통합 LiDAR 모니터를 열지 못했습니다. 포트 $MONITOR_PORT 또는 results/integrated-monitor.log를 확인하세요." >&2
    fi
}

if [[ "$ACTION" == "server" ]]; then
    : "${CARLA_ROOT:?먼저 CARLA_ROOT를 CARLA 0.9.15 압축 해제 폴더로 지정하세요.}"
    if [[ ! -x "$CARLA_ROOT/CarlaUE4.sh" ]]; then
        echo 'CARLA_ROOT에서 CarlaUE4.sh를 실행할 수 없습니다.' >&2
        exit 1
    fi
    if [[ -x "$DEMO_PYTHON" ]]; then open_integrated_monitor; fi
    if pgrep -f '[/]CarlaUE4-Linux-Shipping' >/dev/null; then
        echo 'CARLA가 이미 실행 중입니다.'
        exit 0
    fi
    cd "$CARLA_ROOT"
    exec ./CarlaUE4.sh -ResX=800 -ResY=600 -quality-level=Low -windowed -nosound
fi
if [[ "$ACTION" == "help" ]]; then
    echo '사용법: bash run_demo.sh check|check-server|server|prepare|demo|empty|intro|verify 결과폴더'
    echo 'T910 신호 시연: prepare-signal → signal → verify-stopline 결과폴더'
    echo '공통 경로 검사 선택 시험: prepare-signal → signal-common (직선 구간 실험, 기본 signal은v29 유지)'
    echo '빠른 좌회전·주차 고정flow: prepare-signal → signal-fast (기존 signal은 v29 유지)'
    echo '어린이 무단횡단(반대편 보도까지) 선택: prepare-signal → signal-fast-cross'
    echo '무단횡단(멈추지 않음) + 카메라 차선 유지 선택: prepare-signal → signal-fast-cross-camera'
    echo '부분 시연: demo-walk-cross | demo-walk-parked | demo-parked-control | demo-motorcycle | demo-motorcycle-baseline | demo-busy-intersection | demo-busy-west | demo-busy-bike | demo-busy-flow | demo-busy-enter'
    echo '팀원 오토바이: prepare-signal → truck-manual [cutin|yield] [current|occlusion] [LiDAR 거리] [시드] [auto|pygame|terminal]'
    echo '오토바이 직접 조작: truck-drive [같은 인자] · 한 번 자동 실행: truck-trial · 반복: truck-sweep · 기록: truck-manual-report'
    echo '혼잡 교차로에서 합성 눈 시험: demo-busy-snow [hybrid|raw] [시드]'
    echo '수동 보행자 합성 눈 시험: demo-walk-cross-snow 또는 demo-walk-parked-snow [hybrid|raw] [시드]'
    echo '같은 교차로에서 수동 횡단과 오토바이 출발: demo-cross-bike [hybrid|raw] [눈 시드]'
    echo '눈 점군 비교: prepare-signal → snow-lidar [프레임 수] [시드]'
    echo '광학 감쇠 실험: snow-optics [프레임 수] [시드] · 시연 예시: YONGAM_SNOW_OPTICS=moderate bash run_demo.sh demo-cross-bike'
    echo '발표 모니터: monitor → http://127.0.0.1:8765/demo'
    echo 'CARLA 창 모드: server → 통합 LiDAR 모니터 자동 열기(http://127.0.0.1:8769/demo)'
    echo '센서 화면: 별도 터미널에서 monitor → 브라우저 http://127.0.0.1:8765'
    exit 0
fi
if [[ ! -x "$DEMO_PYTHON" ]]; then
    echo '전용 Python 환경이 없습니다. docs/TEAM_UBUNTU_SETUP.md를 먼저 읽으세요.'; exit 1
fi
RUN_TAG="$(date +%Y%m%d-%H%M%S)-$$"
case "$ACTION" in
    monitor) exec "$DEMO_PYTHON" -B scripts/serve_yongam_monitor.py "${@:2}" ;;
    check) exec "$DEMO_PYTHON" -B scripts/team_check.py ;;
    check-server) exec "$DEMO_PYTHON" -B scripts/team_check.py --server ;;
    snow-optics)
        exec "$DEMO_PYTHON" -B scripts/evaluate_snow_optics.py --output "results/snow-optics-$RUN_TAG" --frames "${2:-8}" --seed "${3:-72}" ;;
    snow-lidar)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        exec "$DEMO_PYTHON" -B -u scripts/yongam_snow_lidar_trial.py --output "results/snow-lidar-$RUN_TAG" \
            --frames "${2:-8}" --seed "${3:-72}" ;;
    prepare|prepare-signal)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        mkdir -p results
        SCENE_CONFIG=maps/yongam-parking-v3/korean-shops-v13.json
        if [[ "$ACTION" == "prepare-signal" ]]; then SCENE_CONFIG=maps/yongam-parking-v3/korean-shops-signal-v14.json; fi
        "$DEMO_PYTHON" -B scripts/yongam_urban_scene.py --config "$SCENE_CONFIG" --output "results/team-scene-$RUN_TAG"
        exec "$DEMO_PYTHON" -B scripts/yongam_corner_finish.py --output "results/team-corner-$RUN_TAG" ;;
    demo-busy-intersection|demo-busy-west|demo-busy-bike|demo-busy-flow|demo-busy-enter|demo-busy-snow|demo-cross-bike)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        ARGS=()
        if [[ "$ACTION" != "demo-busy-intersection" && "$ACTION" != "demo-cross-bike" ]]; then ARGS+=(--west-traffic); fi
        if [[ "$ACTION" == "demo-busy-bike" || "$ACTION" == "demo-busy-flow" ]]; then ARGS+=(--motorcycle); fi
        if [[ "$ACTION" == "demo-busy-flow" || "$ACTION" == "demo-busy-enter" ]]; then ARGS+=(--rolling); fi
        if [[ "$ACTION" == "demo-busy-enter" || "$ACTION" == "demo-busy-snow" || "$ACTION" == "demo-cross-bike" ]]; then
            export PYTHONPATH="$PROJECT_ROOT/truck-team/scripts${PYTHONPATH:+:$PYTHONPATH}"
            ARGS+=(--enter-overtake)
            if [[ "$ACTION" == "demo-busy-snow" ]]; then
                ARGS+=(--rolling --snow-mode "${2:-hybrid}" --snow-seed "${3:-72}" --overtake-seed 7)
            elif [[ "$ACTION" == "demo-cross-bike" ]]; then
                ARGS+=(--manual-crosswalk --rolling --overtake-seed 7 --snow-mode "${2:-hybrid}" --snow-seed "${3:-72}")
            elif [[ -n "${2:-}" ]]; then
                ARGS+=(--overtake-seed "$2")
            fi
        fi
        exec "$DEMO_PYTHON" -B -u scripts/yongam_busy_intersection.py --output "results/$ACTION-$RUN_TAG" "${ARGS[@]}" ;;
    demo-walk-cross|demo-walk-parked|demo-walk-cross-snow|demo-walk-parked-snow|demo-parked-control|demo-motorcycle|demo-motorcycle-baseline)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        if [[ "$ACTION" == "demo-motorcycle"* ]]; then
            MODE=occlusion
            if [[ "$ACTION" == "demo-motorcycle-baseline" ]]; then MODE=reactive; fi
            exec "$DEMO_PYTHON" -B -u scripts/yongam_north_occlusion_trial.py --demo "$MODE" --speed 110 --output "results/$ACTION-$RUN_TAG"
        fi
        if [[ "$ACTION" == "demo-parked-control" ]]; then
            exec "$DEMO_PYTHON" -B -u scripts/random_pedestrian_trial.py --parked-control --output "results/$ACTION-$RUN_TAG"
        fi
        SECTION=crosswalk
        if [[ "$ACTION" == demo-walk-parked* ]]; then SECTION=west; fi
        ARGS=()
        if [[ "$ACTION" == *-snow ]]; then ARGS+=(--snow-mode "${2:-hybrid}" --snow-seed "${3:-72}"); fi
        if [[ "$ACTION" == demo-walk-parked-snow && -n "${4:-}" ]]; then ARGS+=(--parked-speed-m-s "$4"); fi
        exec "$DEMO_PYTHON" -B -u scripts/random_pedestrian_trial.py --manual "$SECTION" --native-ui --output "results/$ACTION-$RUN_TAG" "${ARGS[@]}" ;;
    demo|empty|intro|signal|signal-common|signal-fast|signal-fast-cross|signal-fast-cross-camera)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        mkdir -p results
        DEMO_CONFIG=configs/yongam/complete-v14.json
        if [[ "$ACTION" == "empty" ]]; then DEMO_CONFIG=configs/yongam/complete-none-v14.json; fi
        if [[ "$ACTION" == "signal" ]]; then DEMO_CONFIG=configs/yongam/complete-signal-v29.json; fi
        if [[ "$ACTION" == "signal-common" ]]; then DEMO_CONFIG=configs/yongam/complete-signal-v30.json; fi
        if [[ "$ACTION" == "signal-fast" ]]; then DEMO_CONFIG=configs/yongam/complete-signal-flow-fast-v10-rear.json; fi
        if [[ "$ACTION" == "signal-fast-cross" ]]; then DEMO_CONFIG=configs/yongam/complete-signal-flow-fast-v11-cross.json; fi
        if [[ "$ACTION" == "signal-fast-cross-camera" ]]; then DEMO_CONFIG=configs/yongam/complete-signal-flow-fast-v12-cross-camera.json; fi
        ARGS=()
        if [[ "$ACTION" == "intro" ]]; then ARGS+=(--intro-only); fi
        exec "$DEMO_PYTHON" -B scripts/yongam_complete_trial.py --config "$DEMO_CONFIG" --output "results/team-$ACTION-$RUN_TAG" "${ARGS[@]}" ;;
    truck-trial|truck-manual|truck-drive|truck-sweep|truck-report|truck-manual-report)
        TEAM_SCRIPTS="$PROJECT_ROOT/truck-team/scripts"
        export PYTHONPATH="$PROJECT_ROOT/scripts${PYTHONPATH:+:$PYTHONPATH}"
        case "$ACTION" in
            truck-manual-report) exec "$DEMO_PYTHON" -B "$TEAM_SCRIPTS/collect_manual_runs.py" "${2:-results}" ;;
            truck-report)
                if [[ -z "${2:-}" ]]; then echo '반복 시험 결과 폴더를 지정하세요.'; exit 1; fi
                exec "$DEMO_PYTHON" -B "$TEAM_SCRIPTS/plot_truck_sweep.py" "$2" ;;
        esac
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        if [[ "$ACTION" == truck-sweep ]]; then
            exec "$DEMO_PYTHON" -B "$TEAM_SCRIPTS/run_truck_sweep.py" "${@:2}"
        fi
        TRUCK_CONFIG=configs/yongam/truck-occlusion-v1.json
        if [[ "$ACTION" == truck-trial ]]; then
            exec "$DEMO_PYTHON" -B -u "$TEAM_SCRIPTS/yongam_truck_trial.py" --config "$TRUCK_CONFIG" \
                --output "results/team-truck-$RUN_TAG" --seed "${2:-0}" --algorithm "${3:-current}" \
                --lidar-range "${4:-45}" --moto-type "${5:-random}" --camera "${6:-follow}" --monitor
        fi
        CONTROL=trigger
        if [[ "$ACTION" == truck-drive ]]; then CONTROL=manual; fi
        exec "$DEMO_PYTHON" -B -u "$TEAM_SCRIPTS/yongam_truck_trial.py" --config "$TRUCK_CONFIG" \
            --output "results/team-manual-$RUN_TAG" --moto-type "${2:-cutin}" --algorithm "${3:-current}" \
            --lidar-range "${4:-100}" --seed "${5:-$RANDOM}" --control "$CONTROL" --keys "${6:-auto}" --monitor ;;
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

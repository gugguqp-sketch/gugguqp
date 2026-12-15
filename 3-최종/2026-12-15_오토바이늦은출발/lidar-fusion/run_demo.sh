#!/usr/bin/env bash
# 새 설치는 하지 않는다. 팀원 PC의 기존 CARLA/전용 Python 환경만 사용한다.
set -euo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_ROOT"
if [[ -z "${DEMO_PYTHON:-}" ]]; then
    DEMO_PYTHON="$PROJECT_ROOT/.venv-carla/bin/python"
    if [[ ! -x "$DEMO_PYTHON" && -x "$PROJECT_ROOT/../yongam-integrated-20261127/.venv-carla/bin/python" ]]; then
        DEMO_PYTHON="$PROJECT_ROOT/../yongam-integrated-20261127/.venv-carla/bin/python"
    fi
fi
ACTION="${1:-help}"
# 12/17 발표용(기본 끔): AUTO_SPACE_S=5.5 이면 트럭 장면에서 출발 후 5.5초에 Space를 자동으로 누른다.
# 보행자 창 입력 대신 반복 시험용 입력(scripts/validation_input.py)을 쓰므로 자율차는 Enter 없이 바로 출발하고,
# 밴 앞 보행자는 방향키로 움직일 수 없다(제자리에 서 있음).
if [[ -n "${AUTO_SPACE_S:-}" && "$ACTION" == demo-cross-truck* ]]; then
    AUTO_SPACE_FRAME=$(awk -v s="$AUTO_SPACE_S" 'BEGIN { printf "%d", s * 20 + 1.5 }')   # 20 Hz 틱(111 → 5.50초)
    export VALIDATION_PYTHON="$DEMO_PYTHON"
    export VALIDATION_CASE="{\"space_frame\": $AUTO_SPACE_FRAME, \"run\": false, \"walker_x_trigger\": null}"
    export DEMO_SIM_HZ="${DEMO_SIM_HZ:-20}"
    DEMO_PYTHON="$PROJECT_ROOT/scripts/validation_python.sh"
    echo "자동 Space: ${AUTO_SPACE_S}초(${AUTO_SPACE_FRAME}번째 틱) · 시뮬레이션 ${DEMO_SIM_HZ} Hz"
fi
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
    echo '어린이 무단횡단(반대편 보도까지) 선택: prepare-signal → signal-fast-cross'
    echo '무단횡단(멈추지 않음) + 카메라 차선 유지 선택: prepare-signal → signal-fast-cross-camera'
    echo '부분 시연: demo-walk-parked | demo-parked-control | demo-motorcycle | demo-motorcycle-baseline | demo-busy-intersection | demo-busy-west | demo-busy-bike | demo-busy-flow | demo-busy-enter'
    echo '팀원 오토바이: prepare-signal → truck-manual [cutin|yield] [current|occlusion] [LiDAR 거리] [시드] [auto|pygame|terminal]'
    echo '오토바이 직접 조작: truck-drive [같은 인자] · 한 번 자동 실행: truck-trial · 반복: truck-sweep · 기록: truck-manual-report'
    echo '혼잡 교차로에서 합성 눈 시험: demo-busy-snow [hybrid|raw] [시드]'
    echo '정차 차량 뒤 수동 보행자 합성 눈 시험: demo-walk-parked-snow [hybrid|raw] [시드]'
    echo '서쪽 도로 밴 앞 보행자(보행자 창 방향키로 직접 조종) + Space를 누른 순간 출발하는 오토바이, 합성 눈 필터(hybrid):'
    echo '    demo-rear-bike [hybrid|raw] [눈 시드]                    · 우리 뒤에서 추월하는 오토바이, 최고 72 km/h(BIKE_KMH=60 처럼 바꿈)'
    echo '    demo-cross-truck [hybrid|raw] [눈 시드] [오토바이 시드]   · 맞은편 트럭 뒤 오토바이(50~80 km/h), LiDAR 64채널, 트럭은 뒤에 서쪽 도로로 우회전'
    echo '    공통: 보행자 창 Enter = 자율차 출발, 자율차 기본 목표 속도 후방 3.5 m/s, 트럭 교차로 2.45 m/s(EGO_SPEED=4.2 bash run_demo.sh demo-rear-bike 처럼 바꿈)'
    echo '횡단보도 보행자 장면(demo-walk-cross, demo-walk-cross-snow)은 12월 3일 시연본부터 뺐고, demo-cross-bike 는 demo-rear-bike 로 바뀌었습니다.'
    echo 'LiDAR 흐름 차선(차 흔적으로 차로 추론, 제어 미사용): demo-lanes [clear|hybrid|raw] [눈 시드]'
    echo '도색 반사 차선 인식(+주행 연결): demo-paint-lanes [지도 오차 m, 왼쪽 +] [follow|map]  예) demo-paint-lanes 0.6 follow'
    echo '흐름 차선으로 차로 유지 주행: demo-lanes-drive [지도 오차 m, 왼쪽 +] [follow|map] [memory|fresh]  예) demo-lanes-drive 0.6 map'
    echo '눈 점군 비교: prepare-signal → snow-lidar [프레임 수] [시드]'
    echo '발표 모니터: monitor → http://127.0.0.1:8765/demo'
    echo '자동 차단봉 시연: demo-parking-entry [--hold-final 초] → 모니터 /clearance'
    echo '교차로부터 지하 주차층까지: demo-cross-truck-parking [hybrid|raw] [눈 시드] [오토바이 시드]'
    echo '주차장 게이트: demo-clearance-garage [both|high|low|unknown] → 모니터 /clearance'
    echo '공간 지도 재생: occupancy-replay 결과폴더 또는 space-replay.jsonl.gz'
    echo 'CARLA 도로 위 공간 관측: ROAD_OCCUPANCY=1 bash run_demo.sh demo-cross-truck'
    echo '트럭 장면 조작 응답 시험: DEMO_SIM_HZ=20 bash run_demo.sh demo-cross-truck'
    echo '센서 화면: 별도 터미널에서 monitor → 브라우저 http://127.0.0.1:8765'
    exit 0
fi
case "$ACTION" in
    demo-walk-cross|demo-walk-cross-snow)
        echo "$ACTION: 횡단보도 보행자 장면은 12월 3일 시연본부터 뺐습니다."
        echo '보행자는 이제 서쪽 도로 밴 앞에 있습니다: demo-rear-bike(우리 뒤 오토바이) 또는 demo-cross-truck(트럭 뒤 오토바이).'
        echo '이전 장면이 필요하면 3-최종/2026-12-01/lidar-final-demo 에서 실행합니다.'
        exit 2 ;;
    demo-cross-bike)
        echo 'demo-cross-bike 는 12월 4일부터 demo-rear-bike 로 바뀌었습니다(보행자는 서쪽 도로 밴 앞, 오토바이는 Space 순간 출발).'
        echo '실행: bash run_demo.sh demo-rear-bike'
        exit 2 ;;
esac
if [[ ! -x "$DEMO_PYTHON" ]]; then
    echo '전용 Python 환경이 없습니다. docs/TEAM_UBUNTU_SETUP.md를 먼저 읽으세요.'; exit 1
fi
RUN_TAG="$(date +%Y%m%d-%H%M%S)-$$"
RUN_ACTION="$ACTION"
if [[ "$ACTION" == demo-cross-truck-parking ]]; then ACTION=demo-cross-truck; fi
case "$ACTION" in
    monitor) exec "$DEMO_PYTHON" -B scripts/serve_yongam_monitor.py "${@:2}" ;;
    demo-parking-entry)
        exec "$DEMO_PYTHON" -B -u scripts/yongam_height_clearance_trial.py             --output "results/$ACTION-$RUN_TAG" --mode auto "${@:2}" ;;
    demo-clearance|demo-clearance-garage)
        CLEARANCE_MAP=()
        if [[ "$ACTION" == demo-clearance-garage ]]; then CLEARANCE_MAP+=(--garage); fi
        exec "$DEMO_PYTHON" -B -u scripts/yongam_height_clearance_trial.py \
            --output "results/$ACTION-$RUN_TAG" --mode "${2:-both}" "${CLEARANCE_MAP[@]}" "${@:3}" ;;
    occupancy-replay)
        RECORD="${2:?공간 기록 또는 해당 주행 폴더를 입력하세요}"
        if [[ -d "$RECORD" ]]; then RECORD="$RECORD/space-replay.jsonl.gz"; fi
        exec "$DEMO_PYTHON" -B scripts/replay_lidar_occupancy.py "$RECORD" \
            --output "results/occupancy-$RUN_TAG-$RANDOM" ;;
    check) exec "$DEMO_PYTHON" -B scripts/team_check.py ;;
    check-server) exec "$DEMO_PYTHON" -B scripts/team_check.py --server ;;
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
    demo-busy-intersection|demo-busy-west|demo-busy-bike|demo-busy-flow|demo-busy-enter|demo-busy-snow|demo-rear-bike|demo-cross-truck)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        ARGS=()
        sim_hz_default=30
        if [[ "$RUN_ACTION" == demo-cross-truck-parking ]]; then
            ARGS+=(--continue-to-parking)
            sim_hz_default=20
        fi
        if [[ "$ACTION" != "demo-busy-intersection" && "$ACTION" != "demo-rear-bike" && "$ACTION" != "demo-cross-truck" ]]; then ARGS+=(--west-traffic); fi
        if [[ "$ACTION" == "demo-busy-bike" || "$ACTION" == "demo-busy-flow" ]]; then ARGS+=(--motorcycle); fi
        # 12/14 비교 옵션: REAR_FOLLOW_FILTER=1 이면 우리 뒤에서 같은 방향으로 따라오는 후보를 정지 대상에서 뺌(기본 끔)
        if [[ "${REAR_FOLLOW_FILTER:-0}" == 1 ]]; then ARGS+=(--rear-follow-filter); fi
        if [[ "$ACTION" == "demo-busy-flow" || "$ACTION" == "demo-busy-enter" ]]; then ARGS+=(--rolling); fi
        if [[ "$ACTION" == "demo-busy-enter" || "$ACTION" == "demo-busy-snow" || "$ACTION" == "demo-rear-bike" || "$ACTION" == "demo-cross-truck" ]]; then
            export PYTHONPATH="$PROJECT_ROOT/truck-team/scripts${PYTHONPATH:+:$PYTHONPATH}"
            ARGS+=(--enter-overtake)
            if [[ "$ACTION" == "demo-busy-snow" ]]; then
                ARGS+=(--rolling --snow-mode "${2:-hybrid}" --snow-seed "${3:-72}" --overtake-seed 7)
            elif [[ "$ACTION" == "demo-rear-bike" ]]; then
                # 12월 4일: 12-02 demo-cross-bike 의 우리 뒤 추월 오토바이(Space 순간 출발, 52 km/h에서 최고 72 km/h까지 가속).
                # 보행자는 횡단보도 대신 서쪽 도로 갓길 정차 밴 앞 LiDAR 사각지대(보행자 창 방향키로 직접 조종).
                # 오토바이 최고 속도는 BIKE_KMH=60 처럼, 자율차 속도는 EGO_SPEED=4.2 처럼 바꿈
                ARGS+=(--manual-crosswalk --west-walker --rolling --overtake-seed 7 --overtake-kmh "${BIKE_KMH:-72}"
                       --snow-mode "${2:-hybrid}" --snow-seed "${3:-72}" --ego-speed "${EGO_SPEED:-3.5}")
            elif [[ "$ACTION" == "demo-cross-truck" ]]; then
                # 오토바이 시드(속도 50~80 km/h·트럭 옆 간격 등)를 안 주면 매번 무작위. 같은 판은 summary.json 의 시드로 다시 실행
                # 기본 시연은 30 Hz 물리·15 Hz LiDAR, 조작 모드는 20 Hz 물리·10 Hz LiDAR를 쓴다.
                simulation_hz="${DEMO_SIM_HZ:-$sim_hz_default}"
                truck_ego_default=3.5
                TRUCK_PPS=256000
                if [[ "${PRESENTATION_TUNING:-1}" == 1 ]]; then
                    ARGS+=(--presentation-tuning)
                    truck_ego_default=2.45
                    TRUCK_PPS=320000
                    if [[ "$simulation_hz" == 20 ]]; then TRUCK_PPS=220000; fi
                fi
                if [[ "${BIKE_CLOSE_START:-1}" == 1 ]]; then ARGS+=(--bike-close-start); fi
                # 바꾸려면 예: LIDAR_PPS=384000 bash run_demo.sh demo-cross-truck / 기존 값 비교: LIDAR_CHANNELS=32 LIDAR_PPS=96000
                # 12월 4일: 보행자는 서쪽 도로 밴 앞 사각지대(보행자 창으로 직접 조종, --west-walker), 오토바이는 Space 를 누른
                # 순간 바로 출발(--bike-now, 자동 시각 맞춤 없음), 위에서 본 창 없음. 트럭은 오토바이를 보내고 우리 차가 지나간 뒤
                # 서쪽 도로 바깥 차로로 우회전해 밴 3 m 뒤에 섬(--truck-turn). 교차로 목표 속도 2.45 m/s(8.82 km/h).
                # 속도를 바꾸려면 예: EGO_SPEED=4.2 bash run_demo.sh demo-cross-truck (빠를수록 오토바이에 반응할 시간이 줄어듦)
                ARGS+=(--manual-crosswalk --truck-occlusion --west-walker --bike-now --truck-turn --rolling
                       --simulation-hz "$simulation_hz"
                       --overtake-seed "${4:-$RANDOM}" --snow-mode "${2:-hybrid}" --snow-seed "${3:-72}" --ego-speed "${EGO_SPEED:-$truck_ego_default}"
                       --lidar-channels "${LIDAR_CHANNELS:-64}" --lidar-pps "${LIDAR_PPS:-$TRUCK_PPS}")
                # 12/14: 보행자 창 카메라를 10 Hz로 그려 CARLA 서버 대기를 없앰(판단은 LiDAR 20 Hz 그대로, 측정 틱 57.6→50.1 ms).
                # 예전처럼 매 틱(20 Hz) 그리려면 WALKER_CAMERA_TICK=0
                export WALKER_CAMERA_TICK="${WALKER_CAMERA_TICK:-0.1}"
                # 12/14 F4 비교 옵션(설정하지 않으면 12/13과 같음): LIDAR_HZ=20 TRACKER_UPDATE_S=.049 TRACKER_WINDOW_S=.051
                # 12/15 통합장면: REAR_BIKE=1 이면 트럭 뒤 오토바이 대신 우리 뒤 추월 오토바이(Space에 출발, 최고 BIKE_KMH 기본 72 km/h)
                # 12/15 늦은 출발: 기본은 충돌(센서·차체 겹침)일 때만 멈춤, 0.5 m 근접은 기록만. 예전처럼 근접에서 멈추려면 CONTACT_STOP_ONLY=0
                if [[ "${CONTACT_STOP_ONLY:-1}" == 1 ]]; then ARGS+=(--contact-stop-only); fi
                # 12/15 늦은 출발 묶음(기본 켬, 끄려면 LATE_BIKE=0): 전방 장거리 LiDAR(가로 90도, 오른쪽 20도, 초당 30만 점, 70 m)
                # + 빠른 물체 도로 방향 연결(20 m/s, 얇은 면·오래된 추적 제외) + 빠른 후보 점유 시간 검사
                # + 서행 양보(계속 / 지나간 뒤 닿도록 서행 / 맞은편 차로 앞 정지 / 띠 안이면 빠져나가기, YIELD_PLANNER=1)
                # 예전 '설지/빠져나갈지' 두 가지 선택으로 돌리려면 YIELD_PLANNER=0 CLEAR_THROUGH=1
                # 전방 LiDAR 눈 처리는 배열 연산·노면 점 제외(프레임 드랍 대응). 예전 처리: FRONT_LIDAR_SLOW=1
                if [[ "${LATE_BIKE:-1}" == 1 ]]; then
                    : "${FRONT_LIDAR:=1}" "${FRONT_LIDAR_FOV:=90}" "${FRONT_LIDAR_YAW:=20}" "${FRONT_LIDAR_PPS:=300000}"
                    : "${TRACKER_ALONG_GATE_SPEED:=20}" "${TRACKER_ALONG_GUARD:=1}" "${FAST_HORIZON:=1}" "${YIELD_PLANNER:=1}"
                fi
                if [[ "${REAR_BIKE:-0}" == 1 ]]; then ARGS+=(--rear-bike --overtake-kmh "${BIKE_KMH:-72}"); fi
                if [[ -n "${LIDAR_HZ:-}" ]]; then ARGS+=(--lidar-hz "$LIDAR_HZ"); fi
                if [[ -n "${TRACKER_UPDATE_S:-}" ]]; then ARGS+=(--tracker-update-s "$TRACKER_UPDATE_S"); fi
                if [[ -n "${TRACKER_WINDOW_S:-}" ]]; then ARGS+=(--tracker-window-s "$TRACKER_WINDOW_S"); fi
                if [[ -n "${TRACKER_ALONG_GATE_SPEED:-}" ]]; then ARGS+=(--tracker-along-gate-speed "$TRACKER_ALONG_GATE_SPEED"); fi
                if [[ "${TRACKER_ALONG_GUARD:-0}" == 1 ]]; then ARGS+=(--tracker-along-guard); fi
                # 12/15 늦은 출발: FRONT_LIDAR=1 이면 전방 장거리 LiDAR 추가(FRONT_LIDAR_PPS 기본 220000, FRONT_LIDAR_FOV 60도, FRONT_LIDAR_RANGE 70 m)
                if [[ "${FAST_HORIZON:-0}" == 1 ]]; then ARGS+=(--fast-horizon); fi
                if [[ "${CLEAR_THROUGH:-0}" == 1 ]]; then ARGS+=(--clear-through); fi
                if [[ "${YIELD_PLANNER:-0}" == 1 ]]; then ARGS+=(--yield-planner); fi
                if [[ "${FRONT_LIDAR_SLOW:-0}" == 1 ]]; then ARGS+=(--front-lidar-slow); fi
                if [[ "${FRONT_LIDAR:-0}" == 1 ]]; then ARGS+=(--front-lidar --front-lidar-pps "${FRONT_LIDAR_PPS:-220000}" --front-lidar-fov "${FRONT_LIDAR_FOV:-60}" --front-lidar-range "${FRONT_LIDAR_RANGE:-70}" --front-lidar-yaw "${FRONT_LIDAR_YAW:-0}"); fi
            elif [[ -n "${2:-}" ]]; then
                ARGS+=(--overtake-seed "$2")
            fi
        fi
        if [[ "$ACTION" == "demo-rear-bike" || "$ACTION" == "demo-cross-truck" ]]; then
            ARGS+=(--flow-lanes --paint-lanes)
            SPACE_DEFAULT=1
            if [[ "$ACTION" == demo-cross-truck && "${PRESENTATION_TUNING:-1}" == 1 ]]; then SPACE_DEFAULT=0; fi
            if [[ "${RECORD_SPACE:-$SPACE_DEFAULT}" == 1 ]]; then ARGS+=(--record-space); fi
            if [[ "${FORWARD_GUARD:-0}" == 1 ]]; then ARGS+=(--forward-guard); fi
        fi
        if [[ "${ROAD_OCCUPANCY:-0}" == 1 ]]; then ARGS+=(--road-occupancy); fi
        AUTO_FAST=0
        if [[ "$ACTION" == demo-cross-truck && "${2:-hybrid}" == hybrid &&
              -z "${YONGAM_SNOW_FILTER:-}${YONGAM_SNOW_OPTICS:-}" ]]; then
            AUTO_FAST=1
        fi
        if [[ "$AUTO_FAST" == 1 || "${YONGAM_SNOW_FILTER:-}" == surface ||
              "${YONGAM_SNOW_FILTER:-}" == classic-fast ]]; then
            SNOW_SITE="$PROJECT_ROOT/../yongam-integrated-20261127/results/snow-neighbor-benchmark/site"
            if [[ -d "$SNOW_SITE/scipy" && -d "$SNOW_SITE/numpy" ]]; then
                export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$SNOW_SITE"
            fi
        fi
        if [[ "$AUTO_FAST" == 1 ]] && "$DEMO_PYTHON" -B -c 'import scipy.spatial' >/dev/null 2>&1; then
            export YONGAM_SNOW_FILTER=classic-fast
        elif [[ "$AUTO_FAST" == 1 ]]; then
            # 12/14: scipy가 없으면 결과는 같지만 눈 필터가 약 6배 느려져 교차로 구간 화면이 끊긴다.
            echo '경고: scipy를 찾지 못해 눈 필터 고속 경로(classic-fast)를 쓰지 못합니다. 결과는 같지만 화면이 느려집니다.' >&2
            echo '      설치: "$DEMO_PYTHON" -m pip install scipy (requirements.txt 참고)' >&2
        fi
        exec "$DEMO_PYTHON" -B -u scripts/yongam_busy_intersection.py --output "results/$RUN_ACTION-$RUN_TAG" "${ARGS[@]}" ${ROBUST_TRACKING:+--robust-tracking} ;;
    demo-lanes)
        # demo-busy-flow와 같은 교통(서쪽 직진 차량, 오토바이 자동 추월)에 흐름 차선 표시만 더한다.
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        ARGS=(--west-traffic --motorcycle --rolling --flow-lanes)
        case "${2:-clear}" in
            clear) ;;
            hybrid|raw) ARGS+=(--snow-mode "$2" --snow-seed "${3:-72}") ;;
            *) echo 'demo-lanes [clear|hybrid|raw] [눈 시드]'; exit 2 ;;
        esac
        exec "$DEMO_PYTHON" -B -u scripts/yongam_busy_intersection.py --output "results/$ACTION-$RUN_TAG" "${ARGS[@]}" ${ROBUST_TRACKING:+--robust-tracking} ;;
    demo-paint-lanes)
        # 도색 반사 차선 인식을 1순위로, 흐름 차선을 보조로 쓴다. 흔적 기억 없이 첫 주행부터 동작하는지 본다.
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        ARGS=(--west-traffic --motorcycle --rolling --flow-lanes --paint-lanes --map-offset "${2:-0.6}")
        case "${3:-follow}" in
            follow) ARGS+=(--lane-follow) ;;
            map) ;;
            *) echo 'demo-paint-lanes [지도 오차 m] [follow|map]'; exit 2 ;;
        esac
        exec "$DEMO_PYTHON" -B -u scripts/yongam_busy_intersection.py --output "results/$ACTION-$RUN_TAG" "${ARGS[@]}" ${ROBUST_TRACKING:+--robust-tracking} ;;
    demo-lanes-drive)
        # 같은 교통에서 직선 구간의 차로 안 위치를 흐름 차선 중심으로 맞춘다(follow) 또는 지도만 따른다(map).
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        ARGS=(--west-traffic --motorcycle --rolling --flow-lanes --map-offset "${2:-0}")
        case "${3:-follow}" in
            follow) ARGS+=(--lane-follow) ;;
            map) ;;
            *) echo 'demo-lanes-drive [지도 오차 m] [follow|map] [memory|fresh]'; exit 2 ;;
        esac
        # memory: 가장 최근의 맑은 날 demo-lanes 흔적을 기억해 출발부터 차로를 쓴다. fresh: 이번 주행 흔적만.
        case "${4:-memory}" in
            memory) ARGS+=(--lane-memory auto) ;;
            fresh) ;;
            *) echo 'demo-lanes-drive [지도 오차 m] [follow|map] [memory|fresh]'; exit 2 ;;
        esac
        exec "$DEMO_PYTHON" -B -u scripts/yongam_busy_intersection.py --output "results/$ACTION-$RUN_TAG" "${ARGS[@]}" ${ROBUST_TRACKING:+--robust-tracking} ;;
    demo-walk-parked|demo-walk-parked-snow|demo-parked-control|demo-motorcycle|demo-motorcycle-baseline)
        "$DEMO_PYTHON" -B scripts/team_check.py --server
        if [[ "$ACTION" == "demo-motorcycle"* ]]; then
            MODE=occlusion
            if [[ "$ACTION" == "demo-motorcycle-baseline" ]]; then MODE=reactive; fi
            exec "$DEMO_PYTHON" -B -u scripts/yongam_north_occlusion_trial.py --demo "$MODE" --speed 110 --output "results/$ACTION-$RUN_TAG"
        fi
        if [[ "$ACTION" == "demo-parked-control" ]]; then
            exec "$DEMO_PYTHON" -B -u scripts/random_pedestrian_trial.py --parked-control --output "results/$ACTION-$RUN_TAG"
        fi
        SECTION=west                                   # 정차 차량 뒤 수동 보행자(횡단보도 장면은 뺐음)
        ARGS=()
        if [[ "$ACTION" == *-snow ]]; then ARGS+=(--snow-mode "${2:-hybrid}" --snow-seed "${3:-72}"); fi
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

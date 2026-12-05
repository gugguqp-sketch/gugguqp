# 12월 5일 CARLA 검증 자료

[회차별 CSV](run-index.csv)는 12월 5일 저장된 CARLA 결과 22개를 모았습니다. 완료 16회, 최소 간격 기준 중단 3회, 시간 제한 1회, 실행 오류 2회입니다. 서로 다른 코드와 설정의 개발 기록이므로 한 조건의 반복 성공률로 합산하지 않습니다.

- `records/`에는 회차별 원본 `summary.json`과 저장된 경우의 방향키·Space 입력 CSV, 반응 타임라인, 트럭 이동 CSV를 뒀습니다. `run-index.csv`의 시간을 시뮬레이션 시작부터 초로 표시하고, `driving_wall_s`만 실제 경과 시간으로 표시합니다. 빈 값은 기록이 없는 칸입니다.
- `space_request_s`는 입력을 받은 시각, `scheduled_release_s`는 출발이 예약된 시각, `motorcycle_motion_s`는 속도 5 km/h를 넘은 시각입니다. 첫 관측과 브레이크 시각도 각각 따로 표시합니다. `input_source`는 입력을 받는 창을 나타냅니다. 검증용 자동 입력도 같은 창으로 보냈습니다.
- [가까운 위치에서 출발한 검증](records/manual-space-close-20261205/summary.json)에서는 Space를 0.20초에 접수하고 0.23초에 출발을 예약했습니다. 첫 관측 2.90초, 오토바이 제동 3.90초, 보행자 제동 19.50초를 기록했고 충돌 없이 끝났습니다.
- [사용자가 Space를 1.90초에 누른 회차](records/demo-cross-truck-20261205-115010-16201/summary.json)는 오토바이 제동 5.50초와 최소 간격 0.49m를 기록했고, 간격 기준으로 중단됐습니다.
- [통합 브라우저 재생 ZIP](combined-replay.zip)은 트럭 뒤와 후방 추월의 재생용 기록입니다. `lidar-fusion/`에서 압축을 풀고 [재생 안내](../../docs/FUSION_20261205.md#브라우저에서-두-화면-함께-재생하기)의 명령을 실행하면 됩니다. 전체 raw LiDAR 패킷은 작업 PC에 보관했습니다.

[마름모 격자](records/demo-cross-truck-20261205-112119-4339/마름모격자.png) · [밴 박스](records/faster-van-box-20261205/밴접근.png) · [보행자 카메라](records/manual-space-close-20261205/보행자카메라_밝기복구.png)

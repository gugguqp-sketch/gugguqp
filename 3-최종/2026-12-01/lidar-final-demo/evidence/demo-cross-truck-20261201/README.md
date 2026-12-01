# 맞은편 트럭 뒤 오토바이 시연 기록 (2026-12-01)

팀 PC 실제 CARLA 0.9.15에서 `bash run_demo.sh demo-cross-truck`을 돌린 기록입니다. 설명은 [시연 문서](../../docs/CROSS_TRUCK_DEMO.md)에 있습니다.

| 파일 | 내용 |
| --- | --- |
| [v3-run-summary.json](v3-run-summary.json) | v3 코드(LiDAR 32채널·초당 96,000점), 오토바이 시드 32701의 `summary.json` |
| [v3-run-terminal.txt](v3-run-terminal.txt) | 같은 판 터미널 출력(첫 줄 앞부분 잘림) |
| [v2-video-bike-no-box.jpg](v2-video-bike-no-box.jpg) | v2 코드 실행 화면 녹화(20시 18분)에서 오토바이가 우리 차 옆을 지나는 0.5초 간격 3장. 인식 박스가 없습니다 |

## v3 판 요약

| 시각 | 일어난 일 |
| --- | --- |
| 2.63~4.23초 | 우리 차가 보행자 앞에서 정지 후 재출발 |
| 8.00초 | Space. 우리 차가 중앙선 0.86초 전이라 오토바이가 3.2초 늦게 출발(목표 72 km/h) |
| 9.47초 | 우리 차 앞끝이 중앙선에 닿음 |
| 11.73초 | 오토바이 앞끝이 정지선 통과 |
| 12.23초 | LiDAR 첫 관측(우리 차에서 약 10 m) |
| 약 12.5초 | 최소 간격 0.18 m, 간격 기준(0.5 m)으로 중단 |

`motorcycle_risk`와 `motorcycle_brake_s`가 모두 `null`입니다. 판단 코드가 오토바이를 위험 대상으로 정한 적이 없고 제동도 없었습니다.

이 판은 Space를 늦게 눌러 오토바이가 우리 차보다 늦게 왔습니다. LiDAR 성능 수치로는 "첫 관측 거리"만 씁니다.

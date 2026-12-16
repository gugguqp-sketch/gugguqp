# 용암 교차로 LiDAR 최종 시연

<!-- 상태 카드: 3-최종/README.md 의 폴더 상태 표와 맞춘다 -->
> **2026-12-01** · 상태: 이전 판(12/1 최종발표 시연본) · 작성: NJM · 실패 기준: 0.5 m 근접 중단 + 충돌  
> 최신 시연: [2026-12-16/신호연동_통합시연](../../2026-12-16/신호연동_통합시연/README.md) · 전체 목록: [3-최종/README.md](../../README.md)

충북대학교 지능로봇공학과 멜론 머스크 팀의 CARLA 시연 실행본입니다. LiDAR에서 얻은 물체의 위치와 이동을 예정 경로와 비교해 감속·정지·재출발을 판단합니다.

- [최종발표 PPT · 그래프와 통계 반영](presentation/용암_LiDAR_최종발표_그래프통계수정본.pptx)
- [전체 개발 과정과 반복 시험](../../../docs/DEVELOPMENT_HISTORY.md)
- [눈 필터 설계와 조건별 기록](docs/SNOW_LIDAR_TRIAL.md)
- [맞은편 트럭 뒤 오토바이 시연(12월 1일 추가, 실제 CARLA 미확인)](docs/CROSS_TRUCK_DEMO.md)

## 실행

검증 환경은 Ubuntu x86_64, Python 3.10, CARLA 서버와 Python API 0.9.15입니다. [환경 준비](docs/TEAM_UBUNTU_SETUP.md)

이 폴더에서 CARLA를 켜고 맵을 준비합니다. 다른 시연이 진행 중이면 해당 회차 종료 후 실행합니다.

```bash
bash run_demo.sh check-server
bash run_demo.sh prepare-signal
```

별도 터미널에서 `bash run_demo.sh monitor`를 실행한 뒤 [LiDAR 시연 모니터](http://127.0.0.1:8765/demo)를 엽니다.

| 장면 | 실행 | 조작 |
| --- | --- | --- |
| 정차 밴 뒤 보행자 | `bash run_demo.sh demo-walk-parked-snow` | 보행자 창에서 Enter로 시작합니다. 방향키로 진입한 뒤 같은 쪽 보도로 돌아옵니다. |
| 횡단보도와 오토바이 | `bash run_demo.sh demo-cross-bike` | Enter로 시작해 방향키로 횡단합니다. 횡단을 마치고 자율차가 다시 움직일 때 같은 창에서 Space로 추월을 요청합니다. |
| 맞은편 트럭 뒤 오토바이 | `bash run_demo.sh demo-cross-truck [hybrid\|raw] [눈 시드] [오토바이 시드]` | Enter 뒤 자율차는 첫 입력을 기다립니다. Space를 누르면 출발하고, 맞은편 정지선 트럭 뒤 오토바이가 자율차의 중앙선 진입에 맞춰 나옵니다. 방향키로 횡단부터 해도 됩니다. 이 시연만 LiDAR 64채널·초당 256,000점입니다. [설명](docs/CROSS_TRUCK_DEMO.md) |
| 눈 필터 비교 | `bash run_demo.sh demo-busy-snow hybrid 72` | 모니터의 **필터 전/후**로 같은 관측을 비교합니다. 주행 중 **눈 필터 켜기/끄기**로 처리 모드를 바꿀 수 있습니다. |

⚠ **고칠 점:** 맞은편 트럭 뒤 오토바이 장면에서 LiDAR가 오토바이를 점군으로 인식하지 못합니다. 약 10 m 앞에서야 처음 관측했고, 위험 판단과 제동이 없었습니다. v4에서 이 시연만 LiDAR를 64채널로 올렸고 실제 CARLA에서는 아직 확인하지 않았습니다. [원인 분석과 기록](docs/CROSS_TRUCK_DEMO.md#고칠-점)

보행자 창에서 드래그로 시점을 바꾸고, Shift로 달립니다. 회차가 끝나면 `results/`에서 요약과 센서 표시 기록을 확인합니다. 통합 횡단 시연은 방향·속도 입력과 차량 상태를 `manual_input.csv`에 함께 저장합니다.

## 검증

| 확인 항목 | 결과 |
| --- | --- |
| 합성 눈 15%의 같은 배치 3쌍 | 필터 켬 3회 완료, 끔 3회 시간 제한, 충돌 0건. 누적 정지 시간 중앙값은 44.70초에서 13.17초로 줄었습니다. [비교표와 회차 링크](evidence/snow-matched-repeat-20261130-064225/comparison.csv) |
| 횡단 입구에서 멈췄다 다시 진입 | 같은 보행 입력에서 영역만 좁힌 시험은 최소 0.48m에서 간격 기준으로 중단됐습니다. 진입 이력을 적용한 시험은 보행자 최소 1.59m, 추월 오토바이 최소 1.12m를 기록하고 충돌 없이 좌회전을 마쳤습니다. [이전 회차](evidence/crosswalk-entry-check-20261201/revised-paused-155138/replay-metrics.json) · [개선 회차](evidence/crosswalk-entry-check-20261201/revised-paused-155525/replay-metrics.json) |
| 직접 조작 | 두 회차가 0.46m와 0.47m에서 간격 기준으로 중단됐고, 다른 회차는 2.02m를 유지하며 좌회전을 마쳤습니다. 세 회차의 충돌 기록은 0건입니다. [중단 1](evidence/demo-cross-bike-20261201-153241-9811/summary.json) · [중단 2](evidence/demo-cross-bike-20261201-153338-10364/summary.json) · [완료](evidence/demo-cross-bike-20261201-153832-11410/summary.json) |
| CARLA 박스 표시 | 볼라드 4개의 표시 끊김은 각각 169→0, 166→2, 157→0, 131→3으로 줄었습니다. 보행자 파란 박스는 재현한 이동 구간에서 0.825초→1.00초로 늘었습니다. [볼라드 비교](evidence/crosswalk-entry-check-20261201/revised-continuous-152712/post-overlay-comparison.json) · [보행자 비교](evidence/crosswalk-entry-check-20261201/pedestrian-display-check-153642/pedestrian-overlay-comparison.json) |

위 박스 수치는 CARLA 표시 요청 시간과 유지 시간을 기준으로 계산했습니다. 빨간 위험 박스의 짧은 관측 누락은 코드 검사로 확인했습니다. 해당 CARLA 비교는 작업 전환으로 중단됐습니다. 보도에 서 있는 사람만 둔 대조의 초기 좌표가 의도와 달라 해당 결과는 평가 대상에서 제외했습니다. 위 결과의 범위는 용암 맵과 합성 눈 조건입니다.

PPT의 눈 필터 그래프는 여섯 회차의 누적 정지 시간 값 6개를 사용했습니다. 횡단 재진입 그래프는 두 회차에서 차량 위치 값 84개씩 총 168개를 사용했습니다. [영역 조정 입력·위치 기록](evidence/crosswalk-entry-check-20261201/revised-paused-155138/manual_input.csv) · [진입 이력 적용 입력·위치 기록](evidence/crosswalk-entry-check-20261201/revised-paused-155525/manual_input.csv)

## 추가 실험: LiDAR 차선 인식

`bash run_demo.sh demo-lanes`는 위 교차로 교통에 흐름 차선 표시만 더합니다. 이 맵의 차선 도색은 LiDAR에 잡히지 않으므로, 다른 차들이 지나간 흔적으로 차로·중앙선을 추론하고 반대 방향 차로·중앙선 위 주행을 표시합니다. `bash run_demo.sh demo-lanes-drive 0.6 follow`는 일부러 0.6 m 틀린 지도 경로를 흐름 차선으로 보정해 차로를 유지합니다. 도색 반사로 실제 차선을 인식해 주행하는 `bash run_demo.sh demo-paint-lanes 0.6 follow`는 [도색 반사 차선 설명](docs/PAINT_LANES.md)에 있습니다. 방법·결과·한계는 [흐름 차선 설명](docs/FLOW_LANES.md)에 있습니다.

서로 다른 출발·종료 조건의 회차는 각각의 요약으로 확인합니다. [11월 28일 필터 전환 실행본](../../2026-11-28/lidar-snow-demo/README.md) · [11월 30일 팀 PC 트럭 가림 시험](../../2026-11-30/truck-13-real-runs/README.md)

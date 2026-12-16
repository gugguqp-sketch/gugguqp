# 용암 교차로 LiDAR 눈 필터 시연

<!-- 상태 카드: 3-최종/README.md 의 폴더 상태 표와 맞춘다 -->
> **2026-11-28** · 상태: 이전 판 · 작성: NJM · 실패 기준: 0.5 m 근접 중단 + 충돌  
> 최신 시연: [2026-12-16/신호연동_통합시연](../../2026-12-16/신호연동_통합시연/README.md) · 전체 목록: [3-최종/README.md](../../README.md)

CARLA 혼잡 교차로에서 합성 눈이 섞인 LiDAR 점군을 처리합니다. 주행 중 모니터에서 필터를 켜거나 끄면 다음 관측부터 자율차의 위험 판단에 들어가는 점군이 바뀝니다.

## 개발 순서

1. [11월 27일 시연](../../2026-11-27/lidar-live-demo/README.md)에 수동 보행자 두 장면, 차량과 보행자가 있는 교차로, CARLA의 예정 경로와 위험 후보 표시를 만들었습니다.
2. 혼잡 교차로에 Enter로 오토바이 출발을 요청하는 기능을 연결했습니다. 교차 차량과 경로가 겹치면 대기하거나 요청을 거절합니다. 자율차 옆으로 지나가는 목표 간격은 시드로 재현합니다. [추월 회차 CSV](evidence/overtake/overtake_runs.csv) · [출발 요청 CSV](evidence/overtake/overtake_launch_requests.csv)
3. LiDAR 패킷에 합성 눈을 넣고 거리 보정 반사강도, 주변 점의 밀도, 연속 관측으로 제거할 점을 골랐습니다. 결과 점군을 같은 추적·제동 로직으로 보냈습니다. [필터 방식과 정적·주행 비교](docs/SNOW_LIDAR_TRIAL.md)
4. 모니터에 입력·제거·통과 점 수와 제거점 표시를 추가했습니다. 같은 프레임을 **필터 전/후**로 보고, 라이브 시연 중 **눈 필터 켜기/끄기**로 실제 필터를 변경할 수 있습니다.

## 실행 방법

검증 환경은 Ubuntu x86_64, Python 3.10, CARLA 서버와 Python API 0.9.15입니다. [CARLA 환경 준비](docs/TEAM_UBUNTU_SETUP.md)

이 폴더에서 아래 명령을 실행합니다. CARLA가 켜져 있고 다른 시험이 끝난 상태에서 맵을 준비합니다.

```bash
bash run_demo.sh check-server
bash run_demo.sh prepare-signal
```

새 터미널에서 `bash run_demo.sh monitor`를 실행하고 [LiDAR 시연 모니터](http://127.0.0.1:8765/demo)를 엽니다. 주행 터미널에서 아래 명령을 실행합니다.

| 명령 | 장면 |
| --- | --- |
| `bash run_demo.sh demo-busy-snow hybrid 72` | 합성 눈 15%와 필터 켬으로 시작 |
| `bash run_demo.sh demo-busy-snow raw 72` | 같은 합성 시드로 필터 끔에서 시작 |
| `bash run_demo.sh snow-lidar 8 72` | 정적 장면 8프레임의 필터 비교 |
| `bash run_demo.sh demo-busy-enter 7` | Enter로 오토바이 출발 요청 |
| `bash run_demo.sh demo-walk-cross` | 횡단보도 보행자 수동 조작 |
| `bash run_demo.sh demo-walk-parked` | 정차 밴 뒤 보행자 수동 조작 |

- 주행 중 모니터의 **LiDAR로 본 주변** 아래 버튼을 누릅니다. **필터 전**을 누르면 제거된 점 일부가 주황색으로 보입니다. **화면 고정**을 켰다면 **실시간 보기**로 돌아옵니다.
- 혼잡 교차로에서 오토바이를 출발시키려면 주행 터미널에서 Enter를 누릅니다. q 뒤 Enter는 회차 종료입니다.
- 수동 보행자 창에서 Enter로 자율차를 출발시키고 방향키와 Shift로 보행자를 움직입니다. 마우스를 누른 채 드래그하면 시점이 돌아갑니다.

## CARLA 실측 결과

주행 중 필터를 바꾼 회차는 시드 72, 합성 눈 15%, 오토바이 출발 입력 없이 기록했습니다. **제거 점 1,277개**는 필터를 다시 켠 직후인 2.80초에 모니터에 표시한 구역의 수치입니다.

| 회차 | 필터 전환 | 주행 결과 | 충돌 이벤트 |
| --- | ---: | --- | ---: |
| [전환 검증](evidence/demo-busy-snow-20261128-184252-11029/summary.json) | 2회 | 33.90초 좌회전 완료 | 0건 |
| [후반 전환](evidence/demo-busy-snow-20261128-184739-14650/summary.json) | 4회 | 41.03초 좌회전 완료 | 0건 |
| [초·중반 전환](evidence/demo-busy-snow-20261128-184956-16868/summary.json) | 4회 | 37.83초 좌회전 완료 | 0건 |
| [반복 전환](evidence/demo-busy-snow-20261128-185057-18351/summary.json) | 10회 | 45초 시간 제한으로 미완료 | 0건 |

별도 고정 조건에서는 필터 켬이 31.73초에 좌회전을 완료했고, 필터 끔은 45초 시간 제한에 도달했습니다. 각 1회 시험입니다. [같은 조건 비교 CSV](evidence/snow-matched-drive-20261128-105017/comparison.csv)

눈 반사점은 시뮬레이션에서 합성했습니다. 실제 강설 자료와 주행 중 오토바이를 출발시키면서 필터를 전환하는 복합 조건은 추가 검증 범위입니다. 시연을 실행하면 새 회차가 `results/`에 저장됩니다.

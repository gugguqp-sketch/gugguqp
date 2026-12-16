# 용암 교차로 LiDAR 시연 실행본

<!-- 상태 카드: 3-최종/README.md 의 폴더 상태 표와 맞춘다 -->
> **2026-11-27** · 상태: 이전 판 · 작성: NJM · 실패 기준: 0.5 m 근접 중단 + 충돌  
> 최신 시연: [2026-12-16/신호연동_통합시연](../../2026-12-16/신호연동_통합시연/README.md) · 전체 목록: [3-최종/README.md](../../README.md)

팀원이 수동 보행자를 조작하고 CARLA 화면과 LiDAR 발표 모니터를 함께 관찰할 수 있는 실행본입니다. 혼잡 교차로, 차도 추월 오토바이, 북쪽 트럭 가림 비교도 각각 실행할 수 있습니다.

## 개발 순서

1. **수동 보행자 두 위치**를 만들고 Ubuntu 전용 조작 창을 연결했습니다. 방향키로 이동하고 마우스 드래그로 시점을 돌립니다.
2. **LiDAR 발표 모니터**에서 측정점, 예정 경로, 실제·목표 속도, 브레이크 명령과 반응 시각을 확인할 수 있게 했습니다.
3. **CARLA 경로 표시**를 추가했습니다. 초록은 조향에 사용하는 예정 경로, 노랑은 저속 접근, 빨강 점선은 정지 판단입니다. 분홍 테두리는 정지·감속 판단에 사용한 LiDAR 관측 후보입니다. 혼잡 오토바이 장면의 하늘색 테두리는 주변 관측 후보입니다.
4. **혼잡 교차로**에 배경 차량 8대와 보행자 4명을 배치했습니다. 서쪽에서 동쪽으로 가는 차량 3대를 더 넣어 좌회전 경로와 겹치는 상황을 확인했습니다.
5. **오토바이 추월과 저속 접근**을 추가했습니다. 북쪽 차량이 교차로를 지난 뒤 오토바이가 남쪽에서 출발해 차도를 따라 추월합니다. 자율차는 제동 여유가 남아 있을 때 저속으로 접근합니다.

자율차는 지도 경로를 따라 조향하고, 일반 LiDAR 점군과 자기 차량 상태로 위험·감속·정지를 판단합니다. 배경 차량은 시험마다 같은 장면을 만들 수 있도록 정해진 움직임을 사용합니다. 기록의 실제 차량·보행자 위치는 평가에 사용합니다.

## 실행

검증 환경은 Ubuntu x86_64, Python 3.10, CARLA 서버와 Python API 0.9.15입니다. 수동 보행자 창은 Ubuntu 시스템 Python에서 GTK 3와 Cairo를 씁니다. [CARLA 준비 안내](../../../2-중간/2026-11-05/simulation/docs/TEAM_UBUNTU_SETUP.md)

이 폴더에서 실행합니다. 기존 CARLA 전용 Python이 있으면 첫 명령에 경로를 지정하세요.

```bash
export DEMO_PYTHON=/path/to/venv/bin/python
bash run_demo.sh check
```

CARLA 실행 창에서 다음을 실행합니다.

```bash
cd /path/to/CARLA_0.9.15
./CarlaUE4.sh -quality-level=Low -ResX=800 -ResY=600 -windowed -nosound
```

저장소의 이 폴더로 돌아와 서버를 확인하고, 서버를 새로 켰을 때 용암 맵을 불러옵니다.

```bash
bash run_demo.sh check-server
bash run_demo.sh prepare-signal
```

별도 터미널에서 `bash run_demo.sh monitor`를 켜고 [LiDAR 발표 모니터](http://127.0.0.1:8765/demo)를 엽니다. 주행 터미널에서는 아래 명령 중 하나를 실행합니다.

| 명령 | 확인할 장면 |
| --- | --- |
| `bash run_demo.sh demo-walk-cross` | 교차로 횡단보도 수동 보행자 |
| `bash run_demo.sh demo-walk-parked` | 정차 밴 뒤에서 나타났다 돌아가는 수동 보행자 |
| `bash run_demo.sh demo-parked-control` | 밴만 있는 대조 시험 |
| `bash run_demo.sh demo-busy-intersection` | 배경 차량 8대와 보행자 4명 |
| `bash run_demo.sh demo-busy-west` | 서쪽 직진차 3대가 더 들어오는 혼잡 교차로 |
| `bash run_demo.sh demo-busy-flow` | 차량 11대·보행자 4명·오토바이 1대와 저속 접근 판단 |
| `bash run_demo.sh demo-busy-bike` | 같은 배경 구성에서 기존 정지 판단 |
| `bash run_demo.sh demo-motorcycle-baseline` / `demo-motorcycle` | 북쪽 트럭 뒤 110 km/h 조건의 기존 판단 / 가림 감속 |

수동 보행자 창에서 **Enter**로 자율차를 출발시킵니다. 보행자는 방향키로 이동하고, **Shift**를 누르면 더 빠르게 움직입니다. 조작 명령은 기본 4.6 m/s, Shift 9.6 m/s입니다.

- **횡단보도**에서 반대편 보도까지 건넙니다. 이 실행본의 횡단보도 자율차는 직선으로 접근합니다. 좌회전 중 횡단 장면은 개발 과제로 남아 있습니다.
- **정차 밴 뒤**에서는 차로 쪽에 잠깐 나옵니다. 다시 밴 뒤로 돌아가 키를 놓고 자율차가 기다리는지, 다시 출발하는지 관찰합니다.
- 회차별 `results/` 폴더를 보존합니다. 측정에 사용하는 대표 파일은 `summary.json`, `vehicles.csv` 또는 `reaction-timeline.json`입니다. 보행자 진입 타이밍은 회차마다 기록하고 실패 회차도 보존합니다.

팀원의 Space 출발 오토바이는 [별도 실행 안내](../truck-12-space-start/README.md)에서 볼 수 있습니다. 그 시나리오와 이 실행본을 같은 실행 기준으로 검증한 기록은 아직 없습니다.

## 확인한 결과

| 장면 | CARLA 결과 | 자료 |
| --- | --- | --- |
| 횡단보도 보행자 | 재현 입력에서 제동과 재출발을 확인했습니다. 실제 방향키 회차는 최소 0.59 m였고 횡단 완료 기준이 남았습니다. | [재현 입력](evidence/walk-crosswalk-fixed-input/summary.json) · [직접 조작](evidence/walk-crosswalk-live/summary.json) |
| 정차 밴 뒤 보행자 | 지정 입력에서 제동 후보 일치와 재출발을 확인했습니다. 실제 조작에서는 0.74 m에서 제동·재출발한 회차와 0.396 m에서 간격 기준으로 중단한 회차가 있었습니다. | [재현 입력](evidence/walk-parked-fixed-input/summary.json) · [직접 조작](evidence/walk-parked-live/summary.json) · [기준 중단](evidence/walk-parked-live-gap-abort/summary.json) |
| 혼잡 교차로와 서쪽 직진차 | 차량 8대 조건에서 21.87초에 완료했습니다. 11대 조건에서는 서쪽 직진차 3대를 각각 제동 후보로 확인하고 26.57초에 좌회전을 완료했습니다. | [8대](evidence/busy-8-cars/summary.json) · [11대](evidence/busy-11-cars/summary.json) |
| 혼잡 교차로·차도 추월 오토바이 | 오토바이 최고 56.42 km/h, 북쪽 차량 정리 후 출발, 12.53초에 위험 후보와 일치했습니다. 자율차는 최소 1.14 m, 충돌 기록 0건으로 28.87초에 좌회전을 끝냈습니다. | [회차 요약](evidence/busy-rolling-motorcycle/summary.json) |
| 북쪽 트럭 가림 110 km/h | 가림 감속에서 브레이크 명령 10% 초과 2.83초, 첫 반사점 3.40초, 최소 간격 1.25~1.26 m였습니다. 12초 안에 좌회전까지는 완료하지 못했습니다. | [22회 결과](evidence/north-occlusion/summary.json) · [실측 그래프](evidence/north-occlusion/speed-vs-gap.svg) |

[선별 시험 CSV](evidence/runs.csv) · [CARLA 경로 화면](evidence/screens/carla-route.png) · [보행자 모니터](evidence/screens/monitor-crosswalk.png) · [오토바이 모니터](evidence/screens/monitor-motorcycle.png)

결과는 용암 맵의 구간별 시험입니다. 고정된 배경 차량의 동선과 지정된 시험 조건에서 확인했습니다. OpenDRIVE 맵, 코드, 설명, 선별 결과를 제공합니다. 실행에는 별도의 CARLA 본체와 Python 환경이 필요합니다.

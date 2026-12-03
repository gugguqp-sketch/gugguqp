# 용암 교차로 LiDAR 시연 · 2026-12-04

12월 3일 시연본(팀원 운전자 시점 화면 포함)을 바탕으로 오토바이 장면 두 개를 같은 틀로 맞췄습니다. [변경 내용과 확인 결과](docs/WEST_WALKER_BIKE_DEMO.md)

- **보행자는 사람이 직접 조종합니다.** 팀원이 만든 보행자 창(방향키 보행, Shift 달리기)을 그대로 씁니다. 보행자는 횡단보도가 아니라 **서쪽 도로 갓길에 선 밴 앞, 우리 차 LiDAR에서 밴에 가려 보이지 않는 자리**에 서 있습니다(계산상 보행자 앞 약 3~6 m에 와야 보임).
- **오토바이는 Space를 누른 순간 출발합니다.** Enter는 우리 차 출발입니다. 자동으로 출발 시각을 맞추던 기능은 껐습니다.
- **두 장면 모두 합성 눈 필터(hybrid), 자율차 3.5 m/s(12.6 km/h)입니다.**
- **우리 뒤에서 추월하는 오토바이(`demo-rear-bike`, 새 명령):** 12월 2일 `demo-cross-bike`의 추월 오토바이를 되살리고 최고 속도를 62 km/h에서 **72 km/h**로 올렸습니다(차로를 바꾸는 동안의 실제 이동 속도도 72 km/h를 넘지 않게 함).
- **맞은편 트럭 뒤 오토바이(`demo-cross-truck`):** 위에서 내려다본 창과 CARLA 돌아보기 시점을 없앴습니다. 트럭은 그대로 오토바이를 보내고 우리 차가 지나간 뒤 서쪽 도로로 우회전하고, 밴 3 m 뒤에서 멈춥니다.
- 이 변경은 CARLA가 없는 작업 환경에서 단위 시험과 가짜 CARLA 흐름 시험으로만 확인했습니다. **실제 CARLA에서는 아직 돌려 보지 않았습니다.**

## 수정해야 할 사항

- **A 상황**(`demo-rear-bike`): 오토바이가 빨라서 위험으로 인식을 안 함 + 교차로에 차량 추가 + 서쪽 도로 갓길 주차 차량 늘리기 + 오토바이 출발 시간 제한 해제(지금은 Enter 뒤 약 3초 안, 우리 차가 좌회전 시작 전에만 Space를 받음)
- **B 상황**(`demo-cross-truck`): 프레임 드랍 해결

## 이슈 (고쳐야 될 상황)

| 상태 | 장면 | 이슈 |
| --- | --- | --- |
| ❌ | A | 오토바이가 빨라서(최고 72 km/h) 자율차가 위험 판단으로 인식하지 못함 |

## 실행

CARLA 0.9.15와 Python 환경은 [Ubuntu 준비 안내](docs/TEAM_UBUNTU_SETUP.md)를 따릅니다. 이 폴더에 `.venv-carla`가 없으면 각 터미널에서 기존 가상 환경을 지정합니다. 예: `export DEMO_PYTHON=~/다운로드/team-final/autonomous-driving-sim/.venv-carla/bin/python`

```bash
bash run_demo.sh check-server
bash run_demo.sh prepare-signal          # 용암 맵이 준비되지 않았을 때
bash run_demo.sh monitor                 # 별도 터미널, 브라우저 http://127.0.0.1:8765/demo
```

| 장면 | 실행 | 조작(보행자 창) |
| --- | --- | --- |
| 밴 앞 보행자 + 우리 뒤 추월 오토바이 | `bash run_demo.sh demo-rear-bike [hybrid\|raw] [눈 시드]` | Enter = 우리 차 출발. **우리 차가 좌회전을 시작하기 전(Enter 뒤 약 3초 안)** Space = 뒤에서 오토바이 출발(늦으면 "추월 요청 구간을 지났습니다"). 방향키 ↑로 보행자가 밴 앞에서 차도로 나오고 ↓로 돌아갑니다. 최고 속도는 `BIKE_KMH=62`처럼 바꿉니다. |
| 밴 앞 보행자 + 맞은편 트럭 뒤 오토바이 | `bash run_demo.sh demo-cross-truck [hybrid\|raw] [눈 시드] [오토바이 시드]` | Enter = 우리 차 출발, Space = 그 순간 트럭 뒤 오토바이 출발(50~80 km/h, 시드로 정함). 보행자 조작은 위와 같습니다. LiDAR 64채널. |
| 정차 차량 뒤 보행자(수동) | `bash run_demo.sh demo-walk-parked-snow` | 바뀐 것 없음 |
| 눈 필터 비교 | `bash run_demo.sh demo-busy-snow hybrid 72` | 바뀐 것 없음(자동으로 횡단보도를 건너는 배경 보행자 포함, 발표의 눈 필터 수치가 이 장면 기록) |
| 도색 반사 차선 인식 | `bash run_demo.sh demo-paint-lanes 0.6 follow` | 바뀐 것 없음(아래 12월 2일 내용, 운전자 시점 화면 포함) |

자율차 속도는 `EGO_SPEED=4.2 bash run_demo.sh demo-rear-bike`처럼 바꿉니다. `demo-cross-bike`는 `demo-rear-bike`로 바뀌어 안내 문구만 냅니다.

## 주의

- **Space 누르는 때에 따라 장면이 달라집니다.** 트럭 뒤 오토바이는 Space 뒤 약 3.6~4.2초에 북쪽 정지선을 지납니다. 가짜 CARLA에서는 Enter 직후(0.1초) 누르면 오토바이가 먼저 지나가고 자율차가 기다렸고(4판 중 3판), 0.5~2초에 누르면 우리 차가 중앙선에 들어갈 무렵 오토바이가 나와 간격 0.5 m 기준으로 중단된 판이 많았습니다. 실제 CARLA는 우리 차 가속이 달라 시각이 밀릴 수 있으니 미리 몇 번 연습해 맞춰 주세요. 출발 순간 터미널에 "정지선 예정 ○초 · 우리 차 중앙선 예상 ○초"가 나옵니다. [Space 시각별 결과](docs/WEST_WALKER_BIKE_DEMO.md#space-누르는-때)
- 보행자가 돌아간 뒤 우리 차가 다시 출발하는 시간은 실제 CARLA에서 확인해야 합니다. 12월 3일 정차 차량 뒤 보행자 장면의 재출발 개선은 그 장면 전용이라 여기에는 들어 있지 않습니다.
- LiDAR가 트럭 뒤 오토바이를 늦게 잡는 문제(12월 1일 실제 기록)는 그대로입니다.

---

# (이전) 용암 교차로 LiDAR 시연 · 2026-12-03

> 12월 4일에 오토바이 장면이 다시 바뀌었습니다(위). 아래 `demo-cross-truck`의 키 입력 창·위에서 본 화면·돌아보기 시점은 없어졌습니다.

[12월 2일 차선 인식 시연본](../../2026-12-02/lidar-lane-demo/README.md)을 바탕으로 시연 장면을 정리했습니다.

- **횡단보도 보행자 장면을 뺐습니다.** `demo-walk-cross`, `demo-walk-cross-snow`, `demo-cross-bike`는 실행하면 안내 문구만 냅니다. 보행자 장면은 정차 차량 뒤에서 나오는 수동 보행자(`demo-walk-parked-snow`)만 남겼습니다.
- **맞은편 트럭 뒤 오토바이(`demo-cross-truck`):** 횡단보도 보행자 없이 키 입력 창(Enter 준비, Space 출발)만 씁니다. 트럭은 오토바이를 보내고 우리 차가 지나간 뒤 서쪽 도로(바깥 차로)로 우회전합니다. 우리 차에서 보면 왼쪽(서쪽)으로 빠집니다. 자율차 목표 속도는 2.6 m/s(9.4 km/h)에서 3.5 m/s(12.6 km/h)로 올렸습니다. [변경 내용과 확인 결과](docs/CROSS_TRUCK_DEMO.md)
- 이 변경은 CARLA가 없는 작업 환경에서 단위 시험과 가짜 CARLA 흐름 시험으로만 확인했습니다. **실제 CARLA에서는 아직 돌려 보지 않았습니다.**

## 실행

CARLA 0.9.15와 Python 환경은 [Ubuntu 준비 안내](docs/TEAM_UBUNTU_SETUP.md)를 따릅니다. 이 폴더에 `.venv-carla`가 없으면 각 터미널에서 기존 가상 환경을 지정합니다. 예: `export DEMO_PYTHON=~/다운로드/lidar-final-demo/.venv-carla/bin/python`

```bash
bash run_demo.sh check-server
bash run_demo.sh prepare-signal          # 용암 맵이 준비되지 않았을 때
bash run_demo.sh monitor                 # 별도 터미널, 브라우저 http://127.0.0.1:8765/demo
```

| 장면 | 실행 | 조작 |
| --- | --- | --- |
| 정차 차량 뒤 보행자(수동) | `bash run_demo.sh demo-walk-parked-snow` | 보행자 창에서 Enter로 시작합니다. 방향키로 정차 차량 뒤에서 차도로 나왔다가 같은 쪽 보도로 돌아옵니다. 맑은 날은 `demo-walk-parked`. 바뀐 것 없음 |
| 맞은편 트럭 뒤 오토바이 | `bash run_demo.sh demo-cross-truck [hybrid\|raw] [눈 시드] [오토바이 시드]` | 키 입력 창에서 Enter(준비) 뒤 Space를 누르면 우리 차가 출발하고 트럭 뒤 오토바이가 나옵니다. 좌회전을 마친 우리 차는 서쪽 도로에 서고, 트럭이 뒤에서 서쪽 도로로 들어가면 끝납니다. 속도는 `EGO_SPEED=4.2 bash run_demo.sh demo-cross-truck`처럼 바꿉니다. [설명](docs/CROSS_TRUCK_DEMO.md) |
| 눈 필터 비교 | `bash run_demo.sh demo-busy-snow hybrid 72` | 바뀐 것 없음. 이 혼잡 교차로 장면(`demo-busy-*`)에는 자동으로 횡단보도를 건너는 배경 보행자 1명이 그대로 있습니다(발표의 눈 필터 수치가 이 장면 기록). |
| 도색 반사 차선 인식 | `bash run_demo.sh demo-paint-lanes 0.6 follow` | 바뀐 것 없음(아래 12월 2일 내용) |

키 입력 창에는 교차로와 북쪽 도로를 위에서 내려다본 화면이 나옵니다(위쪽 = 북쪽, 트럭 뒤 오토바이가 보임). CARLA 화면은 우리 차 뒤를 따라가다가, 좌회전을 마치면 서쪽 도로 위에서 교차로를 돌아보는 고정 시점으로 바뀌어 트럭 우회전이 보이게 합니다.

## 주의

- 자율차가 빨라진 만큼 오토바이에 반응할 시간이 줄어듭니다. 가짜 CARLA에서 같은 시드 30회를 비교하면 간격 0.5 m 기준 중단이 2.6 m/s 3회, 3.5 m/s 8회, 4.2 m/s 14회였습니다(가짜 LiDAR 결과라 방향만 참고). 발표 시연은 같은 오토바이 시드로 미리 몇 번 돌려 보고 고르는 것을 권합니다.
- LiDAR가 오토바이를 늦게 잡는 문제(12월 1일 실제 기록, 약 10 m 앞에서 처음 관측)는 그대로입니다. [고칠 점](docs/CROSS_TRUCK_DEMO.md#고칠-점-v4에서-이어짐)

---

# (이전) 용암 교차로 LiDAR 차선 인식 시연 · 2026-12-02

[12월 1일 팀 시연본](../../2026-12-01/lidar-final-demo/README.md)의 도색 반사·흐름 차선 인식을 사용한다. 횡단보도 볼라드 박스를 이어서 표시하고, 차량 박스는 이동 방향에 맞춰 크기와 위치를 보정한다. CARLA와 브라우저에 같은 차량 박스 계산을 적용한다.

## 실행

CARLA 0.9.15와 Python 환경은 [Ubuntu 준비 안내](docs/TEAM_UBUNTU_SETUP.md)를 따른다. 이 폴더에 `.venv-carla`가 없는 경우 각 터미널에서 `DEMO_PYTHON`을 기존 CARLA 가상 환경의 Python 절대 경로로 지정한다.

1. CARLA 서버를 켜고 이 폴더에서 `bash run_demo.sh check-server`를 실행한다.
2. 용암 맵이 준비되기 전이면 `bash run_demo.sh prepare-signal`을 실행하고 완료를 기다린다.
3. 별도 터미널에서 `bash run_demo.sh monitor`를 실행하고 [LiDAR 모니터](http://127.0.0.1:8765/demo)를 연다.
4. `bash run_demo.sh demo-paint-lanes 0.6 follow`로 시연한다. 지도 경로에 0.6m 오차를 넣고 차선 인식으로 차로 내 위치를 보정하는 조건이다.

[도색 반사 방식](docs/PAINT_LANES.md)과 [차량 흐름 방식](docs/FLOW_LANES.md)의 상세 조건을 참고한다. 노면 도색의 반사율은 CARLA 점군에 추가한 모의 강도다.

## 운전자 시점 화면

차선 인식 시연에서는 모니터 맨 위에 운전자 시점 화면이 나온다. LiDAR로 인식한 차선은 빛나는 하늘색 선, 중앙선은 노란 두 줄, 양쪽 차선이 보이면 내 차로 바닥은 하늘색으로 칠한다. 움직이는 주변 차량은 입체 상자와 거리로 표시하고, 위험으로 분류된 차량은 빨간색이다. 카메라 영상이 아니라 LiDAR 인식 결과로만 그린 그림이다.

## 차량·볼라드 박스

- 횡단보도 볼라드는 마지막으로 관측한 위치를 최대 1.5초 유지한다. 차량과 볼라드에 각각 표시 자리를 배정한다.
- 차량 박스의 방향은 LiDAR 추적 속도를 사용한다. 관측된 표면을 진행 방향으로 맞추고 가려진 부분은 이전 크기와 일반 승용차 크기를 이용해 추정한다. 반사가 잠시 끊기면 최대 0.23초간 최근 움직임에 맞춰 위치를 표시한다.
- 파란색은 관측 후보, 분홍색은 현재 위험으로 분류된 후보다. 차체의 실제 위치와 크기는 비교 시험 채점에 사용했다.

## 검증 결과

CARLA 0.9.15에서 `demo-paint-lanes 0.6 follow`를 두 번 실행했다. 두 회차 모두 32.53초에 완료했고 충돌이 없었다. 매 회차 976프레임 중 709프레임에서 차선을 검출했다. 평가 가능한 564프레임의 인식 차로 중심 오차 중앙값은 8.1cm였다. 관련 Python 테스트 61개와 브라우저 스크립트 문법 검사를 통과했다.

[첫 회차](evidence/demo-paint-lanes-20261202-194055-66574/summary.json) · [두 번째 회차](evidence/demo-paint-lanes-20261202-194147-67535/summary.json) · [검증 파일 안내](evidence/README.md)

같은 LiDAR 입력으로 이전 표시와 비교했을 때 볼라드 4개의 표시 공백은 모두 0회였다. 북쪽 차량 3대의 박스 중심 오차 중앙값은 약 70~73cm에서 21~27cm로 줄었다. 교차 차량 3대의 중심 오차도 46~47cm에서 5~8cm로 줄었다. 북쪽 차량의 길이 오차 중앙값은 22~63cm였고, 가장 긴 표시 공백은 0.50초였다. [박스 비교표](evidence/box-continuity.json)

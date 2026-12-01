# 맞은편 트럭 뒤 오토바이 · 자동 반복 시험 (2026-11-24, 실제 CARLA 미검증)

## 왜 만들었나 (받은 피드백과 연결)

- F3 "얼마나 어려운 시나리오에서 성공하는가" → 오토바이 속도 60~100 km/h, 트럭과의 간격 0.3~2.0초를 시드로 무작위로 바꿔 수십 번 자동 반복하고 **성공 영역 지도**(속도 × 간격)로 보여 준다.
- F4 "10 Hz라 빠른 오토바이가 스캔 사이를 지나간다" → 100 km/h면 한 스캔(0.1초) 동안 2.78 m를 움직여 기존 추적 허용 거리 1.5 m를 넘는다. 도로 방향으로만 허용 거리를 늘리는 설정을 추가했다(아래 3).
- F1·F7·P1 "얼마나 위험한 상황까지", "시나리오 근거" → 트럭 뒤에서 오토바이가 튀어나오는 상황(가림)을 조건별 수치로 남긴다.
- "보이지 않는 것과 없는 것을 구분" → 가림 확인 진입 조건(OcclusionEntryGate)을 추가했다.

## 시험 두 가지

| | ① 우리 차 뒤에서 추월 | ② 맞은편 트럭 뒤에서 등장 (새로 추가) |
|---|---|---|
| 스크립트 | 기존 `yongam_complete_trial.py` (그대로) | 새 `yongam_truck_trial.py` (교차로 좌회전 한 번만) |
| 오토바이 | 기존 무작위 M | 맞은편 차로에서 트럭을 따라 **직진**(추월 아님). 15%는 교차로에서 우회전(위험 없음 → 헛 대기 확인용) |
| 추가 기록 | `M-route-planned.json`, `M-trajectory.csv`, `paths.svg` (기록 전용, 판정 영향 없음) | 같은 세 파일 + `summary.json`의 `sweep_row` |

기본 시연(`signal`=v29, `signal-fast-cross` 등)의 동작은 바꾸지 않았다. 새 기능은 새 설정·새 명령에서만 켜진다.

## 무작위 조건 (시드 하나로 결정 → 같은 시드 = 같은 조건)

`configs/yongam/truck-occlusion-v1.json` 의 `random`:

- 오토바이 속도 60~100 km/h, 트럭 속도 25~40 km/h
- 간격 0.3~2.0초: 트럭 뒤끝이 교차 구간에 닿은 뒤 오토바이 앞이 닿기까지
- 차로 안 옆 위치 ±0.8 m, 차로 안 S자 흔들림(진폭 0~0.35 m, 파장 15~40 m). 교차로 10 m 앞부터 흔들림은 0으로 줄어든다(중앙선 넘지 않음 검사 포함)
- 우회전 비율 15%

트럭과 오토바이는 시험 관리용 상대라서 **정한 경로·속도로 정확히 움직인다**(물리 대신 위치 지정, 재현성 목적). 자율차 A만 물리로 달리고, A의 판단 입력은 자기 LiDAR·자기 상태·지도 경로뿐이다. 트럭 시작 위치는 앞끝이 `truck.eta_s`(5초) 뒤 교차 구간에 닿도록 정해, A가 트럭에 양보해야 하는 상황을 만든다.

## 비교하는 알고리즘

| 이름 | 진입 판단 |
|---|---|
| `current` | 지금 쓰는 FlowEntryGuard(맞은편 차 통과 즉시 출발 + 간격 수용) |
| `occlusion` | 위 판단이 "가도 된다"고 해도, 맞은편 차로 확인 구간이 **실제로 보일 때만** 출발. 필요한 확인 거리가 LiDAR 거리보다 길면 볼 수 있는 곳까지만 확인하고, 못 본 길이는 `unchecked_beyond_m` 로 기록 |
| `occlusion-strict` | 필요한 거리 전부를 직접 못 보면 출발하지 않음(LiDAR 45 m의 한계를 보여 주는 용도) |

확인 거리 = 가정 속도 × (내가 교차 구간을 빠져나가는 시간 + 1.5초). 정지 상태에서 21 m 교차로를 좌회전하면 빠져나가는 데 약 7초가 걸려, 60 km/h 가정이면 약 150 m가 필요하다. **45 m LiDAR로는 원리적으로 다 볼 수 없다**는 점이 이 시험의 중요한 결과 중 하나다(그래서 LiDAR 45/100 m 비교를 넣었다).

## 추가·수정 파일

새 파일
- `scripts/yongam_truck_trial.py` — 시험② 한 번 실행
- `scripts/yongam_truck_moto.py` — 시드 무작위 조건, 차로 안 경로 이동, 위치 지정 이동기, 오토바이 등장 시각, 기록·그림
- `scripts/yongam_occlusion.py` — LiDAR 그림자 계산, OcclusionEntryGate
- `scripts/run_truck_sweep.py` — 자동 반복(시드 × 알고리즘 × LiDAR 거리 × 가정 속도), `runs.csv` 수집, 끊기면 이어서 실행
- `scripts/plot_truck_sweep.py` — `report.html` (요약표, 성공 영역 지도, 대기 시간, 처음 감지 거리)
- `configs/yongam/truck-occlusion-v1.json`
- 검사: `scripts/test_yongam_occlusion.py`(11), `scripts/test_yongam_truck_moto.py`(7), `scripts/test_lidar_tracking_gate.py`(4)
- `tools/smoke_truck_trial.py`, `tools/fake_carla/carla.py` — CARLA 없이 흐름만 확인하는 가짜 carla(판단 성능 검증 아님)

수정 파일(기본값에서는 동작 동일)
- `scripts/lidar_tracking.py` — `Tracker(along_gate_speed=None)` 추가. 값을 주면 도로 방향(y)으로만 허용 거리 = max(1.5 m, 속도 × 시간 간격)
- `scripts/yongam_lidar_follow.py` — `merge_max_extent`(기본 6 m) 설정 가능. 트럭(약 10 m)이 벽으로 버려지지 않도록 시험②에서만 13 m
- `scripts/yongam_complete_trial.py` — 끝부분에 오토바이 경로 기록 3개(실패해도 상태 그대로, `M_outputs_error` 로만 남김)
- `run_demo.sh` — `truck-trial`, `truck-sweep`, `truck-report`

## 팀 PC 실행 순서

```bash
cd ~/다운로드/team-final/autonomous-driving-sim
# 터미널 1: CARLA 서버
bash run_demo.sh server
# 터미널 2
bash run_demo.sh prepare-signal
bash run_demo.sh truck-trial 3 current 45        # 한 번만: 시드 3, 지금 알고리즘, LiDAR 45 m
bash run_demo.sh truck-trial 3 occlusion 45      # 같은 조건, 가림 확인
bash run_demo.sh truck-sweep --seeds 0-2 --dry-run   # 실행 목록만 보기
bash run_demo.sh truck-sweep --seeds 0-29 --algorithms current,occlusion --ranges 45,100
bash run_demo.sh truck-report results/sweep-truck-<시각>
```

결과 폴더 하나(`results/team-truck-…` 또는 `results/sweep-…/<조건>-s<시드>/`)에 남는 것
- `summary.json` — 상태(통과/충돌/진입 안 함), 사건 기록, `sweep_row`(그래프용 한 줄), 가림 판정 기록
- `vehicles.csv` — A·트럭·오토바이 매 프레임 위치·속도(A는 페달·조향·판단 상태 포함)
- `M-route-planned.json`, `M-trajectory.csv`, `paths.svg`(위에서 본 경로, 처음 감지·출발 지점 표시)
- `executed_*.py` — 실행한 코드 사본

채점(판단에는 안 씀): 충돌 = 차체 상자 겹침. A–오토바이 최소 간격, 오토바이를 처음 LiDAR로 잡은 시각·거리, 정지선 대기 시간, 실제 간격(`moto_actual_headway_s`)도 기록한다. 공정성: 오토바이가 우회전한 주행은 충돌 비율 분모에서 빼고 "헛 대기"로 따로 센다.

## 확인한 것 / 확인 못 한 것

확인함(이 작업 환경, CARLA 없음)
- 새 검사 22개 통과. 기존 검사는 수정 전 코드와 결과가 같음(가짜 carla 한계로 원래 실패하던 검사도 그대로, 출력 문구까지 같음).
- 가짜 carla(`tools/`)로 시험②가 끝까지 돌고 모든 기록 파일·`runs.csv`·`report.html`이 만들어짐.

가짜 carla에서 본 흥미로운 동작(**실제 CARLA에서 다시 확인해야 함**)
- `current` + LiDAR 100 m에서 충돌이 많았다. 원인: LiDAR가 다가오는 트럭의 **앞면만** 보므로 트럭 길이를 1 m 정도로 알고, 간격 수용 계산이 "트럭이 곧 교차 구간을 빠져나간다"고 판단해 트럭 바로 뒤로 출발 → 가려져 있던 오토바이와 충돌. 45 m에서는 시야 부족으로 간격 수용을 하지 않아 이 일이 없었다.
- `occlusion` 은 같은 시드에서 충돌 0, 대신 대기 시간이 1~2초 길었다.
- 가짜 LiDAR는 바닥·배경 반사가 없고 가림을 1도 칸으로 흉내 낸 것이라, 위 숫자는 발표 자료로 쓰면 안 된다.

미확인(팀 PC에서 확인 필요)
- 트럭 모델(european_hgv → carlacola → fusorosa → cybertruck 순서로 찾음)이 서버에 있는지
- 실제 LiDAR에서 트럭이 한 덩어리로 묶이는지(필요하면 `north_group_max_y_m`, `merge_max_extent_m` 조정)
- 한 주행 시간(가짜 환경 0.6초, 실제는 1~2분 예상) → 60회면 1~2시간
- 회전 중 판단(FlowTurnGuard)이 100 km/h 오토바이를 실제로 얼마나 잡는지

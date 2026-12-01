# ⑨ 오토바이 수동 조작 + 교차로 차량 4대

**날짜** 2026-11-27 · **이전 버전** ⑧ A 맞은편 정지·오토바이 ② 에 옆 / C 중앙선 순간(`truck-8-AC-centerline`)

⑧에 적어 둔 고칠 점(A 오토바이가 코딩으로 안 부딪히게 막아 둔 느낌, C 오토바이 출발 시점)을 사람이 직접 오토바이를 모는 방식으로 풀었습니다. 방향키로 조작하고 최고 80 km/h로 제한합니다. 결정적인 순간(A: 우리 차 왼쪽 옆에 온 순간, C: 북쪽 정지선을 지나는 순간)의 속도가 50 km/h 이상이면 유효, 아래면 속도 미달로 기록하고, 상황이 성립하지 않으면 아무것도 기록하지 않습니다. 교차로를 지나는 차는 트럭 포함 4대로 줄였습니다. 자동 오토바이 시험(truck-trial, truck-sweep)은 그대로 남겼습니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| ⑧ 고칠 점 ① | ●●● | A 오토바이를 사람이 몰아 우리 차를 봐 주는 코드가 없어짐 → 피했다면 우리 판단 덕 |
| ⑧ 고칠 점 ② | ●●● | C 오토바이가 튀어나오는 시점을 사람이 정함(우리 차 출발 뒤 교차로 중앙 직전 등) |
| F3 | ●●● | 사람이 일부러 노리는 상황. 판정 순간 속도·② 기준 시각·옆 간격을 판마다 기록 |
| F4 | ●●○ | 결정적인 순간 속도를 50 km/h 기준으로 유효/속도 미달로 나눠 기록(최고 80 km/h = 스캔 한 번에 2.2 m) |
| F1 | ●●○ | 우리 차 충돌만 기록 → 결과표가 "우리 차가 위험에 어떻게 대응했나"로 정리됨 |
| F5 | ●●○ | 우리 뒤 5 m 에서 붙어 오는 오토바이, 트럭 뒤에 숨은 오토바이를 360° LiDAR 로 계속 추적 |
| F6 | ●○○ | 차량 4대로 줄여 혼합 교통 근거는 약해짐(대신 통제된 시험) |
| F2·F7·F8·P1~P3 | ○○○ |  |

<details><summary>피드백 번호 뜻(펼치기)</summary>

| 번호 | 받은 피드백 |
|---|---|
| F1 | LiDAR 알고리즘이 얼마나 위험한 상황까지 되는지 보여 달라("8 m까지 했습니다"로는 부족) |
| F2 | 같은 조건에서 외부 LiDAR 자료와 수치로 비교 |
| F3 | "실패해서 고쳤다"가 아니라 얼마나 어려운 시나리오에서 성공하는지 |
| F4 | 10 Hz 스캔이면 빠른 오토바이가 스캔 사이를 지나갈 수 있다 → 그래프로 분석하고 해결책 제시 |
| F5 | LiDAR의 장점·특이점 주장(상용차는 후방 경고를 레이더로 함) |
| F6 | 주행도 LiDAR 기반이어야 함. 지금은 고정 경로, 신호등·차선 인식 없음 |
| F7 | 시나리오 근거를 자세히 물어볼 것 |
| F8 | 차선 변경 후 좌회전이 불법처럼 보임 |
| P1 | 논문·통계에서 나온 현실적인 시나리오 |
| P2 | 어떤 센서가 상대를 잡는지 |
| P3 | V2V 통신이 더 낫지 않나 |

●●● 크게 보완 · ●●○ 일부 보완 · ●○○ 조금 · ○○○ 관련 없음
</details>


## 이전 버전에서 바뀐 점

- 새 실행 `bash run_demo.sh truck-manual [cutin|yield] [current|occlusion] [LiDAR 거리] [시드] [auto|pygame|terminal]`, 결과 모아 보기 `truck-manual-report`
- 조작(`scripts/yongam_manual_moto.py`): ↑ 가속, ↓ 감속(멈춘 뒤 뒤로 안 감), ←→ 방향, ESC 끝. 최고 80 km/h, 속도가 높을수록 조향을 작게·부드럽게. pygame 창 또는(없으면) 터미널 방향키
- 생성: A 는 우리 차와 같은 순간 우리 차 뒤끝 5 m 뒤(같은 차로), C 는 트럭이 나오고 1 초 뒤 트럭이 처음 나온 자리. 둘 다 정지 상태, 실제 물리로 움직임
- 화면: CARLA 화면이 오토바이를 뒤에서 따라감(기본). `--view A` 면 CARLA 화면은 우리 차, pygame 창에 오토바이 카메라
- 실제 시간에 맞춰 진행(사람이 몰 수 있게), 제한 시간 150 초. 배경 차·트럭이 사람 오토바이를 앞차로 보고 감속
- 판정: 결정적인 순간 50 km/h 이상 유효·미만 속도 미달(기록), 순간이 없으면 불성립(결과 폴더 자체를 안 만듦, 터미널에 이유만). 충돌은 우리 차 것만, 원인 표시 없음
- 교차로 차량 트럭 포함 4대: 맞은편 1 + 동서 2(동 1·서 1, `mix.ew_balanced`). 일정 겹침 검사 간격 0.1 → 0.05 초
- 검사용: 가짜 carla 에서 가상 운전자로 수동 흐름을 돌리는 `tools/smoke_truck_manual.py`, 가짜 carla 에 오토바이 물리 추가

## 파일

- [`truck-manual-moto.zip`](truck-manual-moto.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `configs/yongam/truck-occlusion-v1.json`
  - `docs/TRUCK_OCCLUSION_20261124.md`
  - `docs/progress.md`
  - `run_demo.sh`
  - `scripts/collect_manual_runs.py`
  - `scripts/lidar_tracking.py`
  - `scripts/plot_truck_sweep.py`
  - `scripts/test_yongam_manual_moto.py`
  - `scripts/test_yongam_mixed_traffic.py`
  - `scripts/yongam_flow_guard.py`
  - `scripts/yongam_manual_moto.py`
  - `scripts/yongam_mixed_traffic.py`
  - `scripts/yongam_truck_trial.py`
  - `tools/fake_carla/carla.py`
  - `tools/smoke_truck_manual.py`
  - `tools/smoke_truck_trial_lib.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-manual-moto.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh truck-manual cutin        # A: 우리 차 뒤에서 칼치기
bash run_demo.sh truck-manual yield        # C: 트럭 뒤에서 튀어나오기
bash run_demo.sh truck-manual-report       # 모인 결과 표
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 단위 검사 59개 통과(수동 조작·판정 12개, 동서 1대씩 1개 추가) + flow_guard 검사 스크립트 통과
- [검사] 가짜 carla 가상 운전자 108판: 빠르게→유효, 느리게→속도 미달, 오른쪽으로·정지선 전·가만히→불성립(기록 안 함)으로 판정
- [검사] 터미널 방향키: 가상 터미널로 ↑, ↑+←, ↓, q 입력 확인
- [검사] 자동 모드 90판: 실행 오류 0, 시나리오 오류 1
- [미검증] pygame 창(이 환경에 pygame 없음), 실제 CARLA 오토바이 물리·조작감·실시간 속도

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera) → [③](../../2026-11-24/truck-3-overtake-traffic) → [④](../../2026-11-25/truck-4-mixed-traffic) → [⑤](../../2026-11-26/truck-5-follow-camera) → [⑥](../../2026-11-27/truck-6-AC-moto) → [⑦](../../2026-11-27/truck-7-AC-timing-courtesy) → [⑧](../../2026-11-27/truck-8-AC-centerline) → [⑨](../../2026-11-27/truck-9-manual-moto)

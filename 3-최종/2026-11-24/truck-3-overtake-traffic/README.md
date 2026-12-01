# ③ 오토바이가 트럭을 추월 + 교차로 다른 차량 추가

**날짜** 2026-11-24 · **이전 버전** ② 카메라 수정본(`truck-2-camera`)

오토바이가 트럭을 뚫고 지나가던 문제를 "교차로 앞에서 트럭을 추월하고 제 차로로 돌아오는" 움직임으로 바꿨습니다(사용자 선택). 맞은편 앞차·뒤차, 우리 차 뒤 차, 동·서 신호 대기 차를 추가했습니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| F3 | ●●● | 트럭 뒤에서 튀어나오는 오토바이가 실제로 추월해 들어오고, 배경 차까지 있어 난도가 현실에 가까워짐 |
| F7·P1 | ●●○ | "트럭 옆에서 갑자기 나타나는 이륜차" 실제 사고 유형과 같은 모양 |
| F1 | ●●○ | `headway_s` = 오토바이가 제 차로로 돌아온 뒤 교차 구간 도착까지 시간(0.3~2.0초)으로 위험도를 정의 |
| 나머지 | ○○○ |  |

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

- 오토바이: 트럭 뒤에 숨어 오다 → 중앙선 쪽 차로로 나가 → 트럭 옆을 지나 → 교차로 입구 2 m 전까지 제 차로 복귀 → 60~100 km/h로 통과. 15%는 우회전
- 추월 거리 확보를 위해 맞은편 경로를 도로 3 북쪽으로 150 m 연장(`approach_extension_m`)
- 트럭 도착 시각(`truck_eta_s` 6~12초)을 정해 우리 차가 정지선에서 판단할 때 트럭이 다가오는 중이 되게 함
- 배경 차: 맞은편 앞차 0~2, 뒤차 0~2, 우리 뒤 차 0~2, 동·서 신호 대기 차(차로마다 0~2). 출발 전 겹침 검사, 겹치면 빼고 기록
- `scenario_overlaps`(시험 차량끼리 겹친 횟수, 0이 정상)와 경로 끝 차량 숨김 추가
- 보고서 성공 영역 지도 가로축을 "복귀 후 도착 시간"으로 변경, 경로 그림 범례 정리

## 파일

- [`truck-overtake-traffic.zip`](truck-overtake-traffic.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `configs/yongam/truck-occlusion-v1.json`
  - `docs/TRUCK_OCCLUSION_20261124.md`
  - `docs/progress.md`
  - `scripts/plot_truck_sweep.py`
  - `scripts/test_yongam_truck_moto.py`
  - `scripts/yongam_truck_moto.py`
  - `scripts/yongam_truck_trial.py`
  - `tools/fake_carla/carla.py`
  - `tools/smoke_truck_trial.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-overtake-traffic.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh truck-trial 3 current 100
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 단위 검사 26개 통과, 가짜 carla 40회 오류·겹침 0
- [미검증] CARLA 실행 전에 ④로 확장

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera) → [③](../../2026-11-24/truck-3-overtake-traffic)

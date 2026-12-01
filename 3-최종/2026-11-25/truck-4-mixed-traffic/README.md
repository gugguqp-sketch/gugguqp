# ④ 교차로 혼합 교통: 오토바이 유형 무작위 + 차량 8~10대 + 신호 순서

**날짜** 2026-11-25 · **이전 버전** ③ 추월·배경 차 버전(`truck-3-overtake-traffic`)

트럭·오토바이는 그대로 두고, 오토바이가 "트럭 뒤에서 튀어나옴"과 "우리 뒤에서 칼치기" 중 무작위로 나오게 했습니다. 맞은편 3~4대·동서 3~4대(30~40 km/h, 직진·좌·우회전 무작위)를 더해 차량 8~10대 교차로를 만들었습니다. 우리 뒤 차는 없습니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| F3 | ●●● | 오토바이 두 유형 × 차량 8~10대 × 방향 무작위로 난도를 크게 올리고, 유형별 성공 영역 지도로 보여 줌 |
| F5 | ●●○ | 뒤에서 오는 칼치기와 앞쪽 트럭 가림을 360° LiDAR 하나로 동시에 다루는 장면(레이더 후방 경고와 차이) |
| F1 | ●●○ | 충돌 외에 "양보 위반(우리 때문에 상대가 급감속)"과 "피할 수 없는 충돌"을 구분해 위험도를 더 정확히 셈 |
| F7·P1 | ●●○ | 실제 교차로처럼 신호 순서와 여러 방향 차량. 통계 출처는 따로 보강 필요 |
| P2 | ●●○ | 오토바이 유형별로 처음 LiDAR 감지 시각·거리 기록 |
| F6 | ●○○ | 가상 신호 순서를 따르는 주행(신호 인식은 아님, 규칙으로 앎) |
| F4 | ●○○ | 물체가 많아져 추적이 섞이는지 확인 가능 |
| F2·F8·P3 | ○○○ |  |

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

- 오토바이 유형 무작위(50:50): `occlusion` = 트럭 뒤 추월, `cutin` = 우리 뒤에서 중앙선 쪽으로 칼치기 후 직진(기존 시연 경로 모양). `--moto-type` 으로 고정 가능
- 배경 차량: 맞은편 3~4대, 동서 3~4대, 30~40 km/h, 직진·좌·우회전 무작위. ③의 우리 뒤 차·옆 도로 정지 차는 제거
- 가상 신호 순서: 동서 녹색 → 전 방향 적색 2초 → 남북 녹색(우리 비보호 좌회전). 교차로 900에는 실제 신호등이 없어 화면 표시로만 보여 줌
- 새 모듈 `scripts/yongam_mixed_traffic.py`: 위에서 본 원으로 차를 근사해 0.1초마다 겹침 검사, 겹치면 배경 차 출발을 늦춤. 신호 구간을 벗어나면 빼고 기록
- 모든 시험 차량에 "앞길 감속": 앞길에 같은 방향 차나 우리 차가 있으면 감속·정지(칼치기 오토바이는 마주 오는 트럭에도 양보)
- 채점 추가: `yield_violation`(우리 때문에 상대가 2.5 m/s² 넘게 감속), `collision_blame`(정지선 앞 정지 중 받힘 = 피할 수 없음)
- 보고서: "오토바이 유형 · 알고리즘 · LiDAR 거리"로 나눠 표시, 양보 위반 칸 추가
- 제한 시간 60초

## 파일

- [`truck-mixed-traffic.zip`](truck-mixed-traffic.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `configs/yongam/truck-occlusion-v1.json`
  - `docs/TRUCK_OCCLUSION_20261124.md`
  - `docs/progress.md`
  - `run_demo.sh`
  - `scripts/plot_truck_sweep.py`
  - `scripts/run_truck_sweep.py`
  - `scripts/test_yongam_mixed_traffic.py`
  - `scripts/test_yongam_truck_moto.py`
  - `scripts/yongam_mixed_traffic.py`
  - `scripts/yongam_truck_moto.py`
  - `scripts/yongam_truck_trial.py`
  - `tools/fake_carla/carla.py`
  - `tools/smoke_truck_trial.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-mixed-traffic.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh prepare-signal
bash run_demo.sh truck-trial 3 current 100 cutin       # 칼치기로 고정
bash run_demo.sh truck-trial 3 current 100 occlusion   # 트럭 뒤로 고정
bash run_demo.sh truck-sweep --seeds 0-19 --algorithms current,occlusion --ranges 45,100
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 단위 검사 32개 통과(팀 PC에서도 `Ran 32 tests … OK` 확인, 2026-11-26)
- [검사] 가짜 carla 90회(시드 30 × 3조건): 오류 0, 시험 차량끼리 겹침 0, 차량 8대 21회·9대 48회·10대 21회
- [실제 확인] 팀 PC CARLA에서 `truck-trial 3 current 100 cutin` 실행. 처음엔 지도를 안 불러와 오류 → `prepare-signal` 후 정상 실행(2026-11-26)
- [미검증] 자동 반복 수치

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera) → [③](../../2026-11-24/truck-3-overtake-traffic) → [④](../../2026-11-25/truck-4-mixed-traffic)

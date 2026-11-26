# ① 맞은편 트럭 가림 + 빠른 오토바이 자동 반복 시험(첫 버전)

**날짜** 2026-11-24 · **이전 버전** 2026-11-11 팀 최종본(`code_team-final`, 기본 시연 `signal-fast-cross`)

맞은편 트럭 뒤에 가려진 오토바이(60~100 km/h)가 나타날 때 우리 차가 비보호 좌회전을 어떻게 판단하는지, 시드로 조건을 바꿔 수십 번 자동 반복하고 성공 영역 지도로 보여 주는 시험을 새로 만들었습니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| F3 | ●●● | 시드마다 오토바이 속도 60~100 km/h·트럭과의 간격 0.3~2.0초를 바꿔 자동 반복하고, "속도 × 간격" 성공 영역 지도(report.html)로 어디까지 성공하는지 보여 줌 |
| F4 | ●●● | 100 km/h면 0.1초 스캔 사이 2.78 m를 움직여 추적 허용 거리 1.5 m를 넘음을 검사로 확인. 도로 방향으로만 허용 거리를 넓히는 추적 옵션(`along_gate_speed`) 추가 |
| F1 | ●●○ | 충돌만 실패로 세고 최소 간격·처음 감지 거리를 함께 기록해 "얼마나 위험한 조건까지"를 수치로 남김 |
| F5 | ●●○ | LiDAR 45 m / 100 m 비교 옵션. 가림(보이지 않음)과 없음을 구분하는 판단(OcclusionEntryGate) 추가 |
| F7·P1 | ●●○ | 트럭 뒤 이륜차가 튀어나오는 실제 사고 유형을 시나리오로 구성(통계 출처는 따로 보강 필요) |
| P2 | ●○○ | 오토바이를 LiDAR로 처음 잡은 시각·거리 기록 |
| F2·F6·F8·P3 | ○○○ | 해당 없음 |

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

- 새 시험 `scripts/yongam_truck_trial.py`: 교차로 좌회전 한 번만 도는 가벼운 시험. 트럭·오토바이는 정해진 경로·속도로 움직여 같은 시드면 같은 조건
- 새 판단 `scripts/yongam_occlusion.py`: LiDAR 그림자(가려진 구역)를 계산해 맞은편 확인 구간이 실제로 보일 때만 출발(`algorithm=occlusion`)
- 추적 `scripts/lidar_tracking.py`: `Tracker(along_gate_speed=...)` 옵션 추가. **기본값에서는 예전과 동작 동일**
- 물체 묶기 `scripts/yongam_lidar_follow.py`: 합친 덩어리 최대 길이(`merge_max_extent`) 설정 가능(트럭 약 10 m가 벽으로 버려지지 않게). **기본값 6 m 그대로**
- 기존 시연 `scripts/yongam_complete_trial.py`: 끝에 오토바이 계획·실제 경로 기록(`M-route-planned.json`, `M-trajectory.csv`, `paths.svg`)만 추가. 판정에는 영향 없음
- 자동 반복 `scripts/run_truck_sweep.py`, 보고서 `scripts/plot_truck_sweep.py`, `run_demo.sh`에 `truck-trial`·`truck-sweep`·`truck-report` 추가
- CARLA 없이 흐름만 확인하는 가짜 carla(`tools/`)
- 기본 시연(v29·signal-fast-cross) 설정과 동작은 바꾸지 않음

## 파일

- [`truck-occlusion-20261124.zip`](truck-occlusion-20261124.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `configs/yongam/truck-occlusion-v1.json`
  - `docs/TRUCK_OCCLUSION_20261124.md`
  - `docs/progress.md`
  - `run_demo.sh`
  - `scripts/lidar_tracking.py`
  - `scripts/plot_truck_sweep.py`
  - `scripts/run_truck_sweep.py`
  - `scripts/test_lidar_tracking_gate.py`
  - `scripts/test_yongam_occlusion.py`
  - `scripts/test_yongam_truck_moto.py`
  - `scripts/yongam_complete_trial.py`
  - `scripts/yongam_lidar_follow.py`
  - `scripts/yongam_occlusion.py`
  - `scripts/yongam_truck_moto.py`
  - `scripts/yongam_truck_trial.py`
  - `tools/fake_carla/carla.py`
  - `tools/smoke_truck_trial.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-occlusion-20261124.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh prepare-signal
bash run_demo.sh truck-trial 3 current 45      # 시드 3, 지금 알고리즘, LiDAR 45 m
bash run_demo.sh truck-trial 3 occlusion 45    # 같은 조건 + 가림 확인
bash run_demo.sh truck-sweep --seeds 0-29 --algorithms current,occlusion --ranges 45,100
bash run_demo.sh truck-report results/sweep-truck-<시각>
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 새 단위 검사 22개 통과. 기존 검사 결과가 수정 전 코드와 같음(기본값 동작 동일)
- [실제 확인] 팀 PC CARLA에서 시드 3 `current`·`occlusion`(LiDAR 45 m) 각각 실행 → 둘 다 "통과"로 끝남(2026-11-24, 화면 녹화로 확인)
- [미검증] 자동 반복 수치는 아직 CARLA에서 돌리지 않음
- [문제 발견 → ③에서 수정] 오토바이가 같은 차로에서 트럭을 "따라만" 가서 더 빠른 오토바이가 트럭을 뚫고 지나감

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion)

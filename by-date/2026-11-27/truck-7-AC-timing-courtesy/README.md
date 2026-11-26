# ⑦ A·C 타이밍 다시 맞춤 + 맞은편 차 양보 + 교차로 안 오인 급정거 대응

**날짜** 2026-11-27 · **이전 버전** ⑥ 오토바이 A·C 상황(`truck-6-AC-moto`)

⑥을 팀 PC CARLA에서 돌려 보니 A는 오토바이가 생략돼 안 나오고, C는 우리 차가 꺾은 지 4초 뒤에야 오토바이가 나와 어색했고, 우리 차가 교차로 안에서 자꾸 멈췄습니다. 그래서 기준 시각을 "우리 차가 실제로 핸들을 꺾기 시작한 순간(②)"으로 바꾸고, 우리 차가 교차로 안에 있으면 맞은편 배경 차가 정지선에서 양보하도록 했으며, 교차로 안 고정물·잡음을 빠른 물체로 오인하던 추적 설정을 좁혔습니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| F3 | ●●● | ② 뒤 오토바이가 옆에 오는 시간(A 0.8~2.0 s)·튀어나오는 시간(C 1.0~2.0 s)을 실제 좌회전 시작 기준으로 무작위화하고 실제 값을 기록 → "얼마나 급한 상황에서 성공하는지"를 시간으로 말할 수 있음 |
| F1 | ●●○ | 옆 간격 0.5~1.0 m(실제 쓴 값 기록), ② 뒤 실제 도착 시간, 반응 지연을 같이 남김 |
| F4 | ●●○ | 빠른 물체용 넓은 추적 문을 맞은편 진입로로 한정하고 교차로 안·우리 뒤는 기본 1.5 m. 가짜 환경 A 30판 비교(넓힘 전체 15/30 통과 → 북쪽만 27/30) |
| F6 | ●●○ | 우리 차가 교차로 안이면 맞은편 차가 정지선에서 기다리는 실제 교통 흐름(먼저 들어온 차 우선) |
| F7·P1 | ●○○ | 칼치기·양보 차 옆 이륜차 상황 타이밍을 사용자 그림(① 정지선 → ② 꺾기 시작·옆 → ③ 경로 교차) 그대로 맞춤 |
| P2 | ●○○ | 급정거 때 어떤 후보(번호·거리·추정 속도·상자)를 봤는지 기록 → 다음 실제 실행에서 무엇을 오인했는지 확인 |
| F2·F5·F8·P3 | ○○○ |  |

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

- ② 기록: 우리 차 진행 방향이 처음 방향에서 5° 넘게 틀어지는 순간(또는 회전 시작점 통과)을 `A_turn_s` 로 기록, 이벤트 "우리 차 좌회전 시작(②)". ⑥은 정지선 통과 때 ②를 예측해서 우리 차가 중간에 서면 타이밍이 어긋났음
- A 칼치기: ① 정지선 통과 때 우리 뒤에 만들고, ② 순간 우리 뒤끝에서 `오토바이 속도 × arrive_after_s` 만큼 떨어지도록 출발 자리 계산(길이가 모자라면 기다렸다 만듦). 우리 뒤끝 + 3~9 m 에서 왼쪽으로 빠짐. ② 전에 우리 차가 서면 뒤 3 m 에서 같이 늦춤(② 전에 앞지르지 않음). ② 때 제 차로 복귀 지점을 그때 우리 앞끝 1.5 m 앞으로 당기고, 우리 차가 맞은편 차로를 빠져나가면 바로 복귀
- A 생략 줄임: 마주 오는 차와 겹치면 옆 간격 0.5 m 로 한 번 더 시도(실제 쓴 값 `cutin_gap_m`, 뽑은 값 `cutin_gap_sampled_m`). 생략 이벤트에 겹친 위치 기록. 가짜 환경 생략 11/48 → 2/48
- C 트럭 양보 옆: 오토바이를 ② 순간 줄 뒤에 숨겨 만들고 ② 뒤 1.0~2.0 s(`yield_emerge_after_s`)에 트럭 앞을 지나도록 계산(줄이 길면 늦어짐, 실제 값 `yield_emerge_actual_s`)
- (다) 맞은편 차 양보(`courtesy_yield`, 기본 켬): 우리 차가 교차로 칸 안이고 맞은편 차로를 아직 못 빠져나갔으면 맞은편 배경 차·A 상황 트럭이 북쪽 정지선에 섬(4 m/s² 이하로 설 수 있을 때만). 우리 차가 빠져나가면 출발. 기록 `courtesy_yields`, 양보 위반 계산에서는 뺌
- 추적 `scripts/lidar_tracking.py`: `along_gate_skip=(lo, hi)` 구간에서는 넓힌 추적 문을 쓰지 않는 옵션. 트럭 시험은 `fast_gate_mode: north_only`(맞은편 북쪽 진입로만 넓힘). **기본값에서는 예전과 동작 동일**
- 판단 `scripts/yongam_flow_guard.py`: 위험 후보 최소 속도 옵션 `turn_threat_min_speed_m_s`(기본 0.5 = v29 그대로, 어떤 설정도 안 바꿈). 2.5 로 올려 보니 가짜 환경에서 오토바이를 늦게 잡아 충돌이 늘어 쓰지 않음
- 급정거 이벤트에 후보 번호·거리·추정 속도·상자(`emergency`) 기록
- 설정 이름 변경: `cutin_arrive_offset_s` → `cutin_arrive_after_s`(0.8~2.0), `yield_emerge_offset_s` → `yield_emerge_after_s`(1.0~2.0). 보고서 C 가로축 1.0~2.0 s

## 파일

- [`truck-AC-fix.zip`](truck-AC-fix.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `configs/yongam/truck-occlusion-v1.json`
  - `docs/TRUCK_OCCLUSION_20261124.md`
  - `docs/progress.md`
  - `scripts/lidar_tracking.py`
  - `scripts/plot_truck_sweep.py`
  - `scripts/test_lidar_tracking_gate.py`
  - `scripts/test_yongam_mixed_traffic.py`
  - `scripts/test_yongam_threat_speed.py`
  - `scripts/yongam_flow_guard.py`
  - `scripts/yongam_mixed_traffic.py`
  - `scripts/yongam_truck_trial.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-AC-fix.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh truck-trial 3 current 100 cutin     # A 칼치기로 고정
bash run_demo.sh truck-trial 3 current 45 yield      # C 트럭 양보 옆으로 고정
bash run_demo.sh truck-sweep --seeds 0-29 --algorithms current,occlusion --ranges 45,100
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 단위 검사 46개 통과(추적 구간 옵션 1개 보강, 위험 후보 최소 속도 3개 추가) + flow_guard 검사 스크립트 통과
- [검사] 가짜 carla 90판(시드 30 × current 45·current 100·occlusion 100): 실행 오류 0, A 생략 2/48, 시나리오 오류 3(통계 제외)
- [가짜 환경 관찰] A: ② 뒤 실제로 옆에 온 시간 1.3~3.7 s(가운데 약 2 s). C: ② 뒤 실제로 튀어나온 시간 1.6~3.7 s(가운데 2.2 s, 계획보다 0.2~1 s 늦음). 충돌: A current 45 m 2/16, current 100 m 1/16, occlusion 1/16, C 0. occlusion 은 C 에서 양보를 받지 않아 오토바이가 안 나옴(⑥과 같음)
- [미검증] 팀 PC CARLA 실행 전. 교차로 안 오인 급정거가 실제로 줄었는지는 실제 실행의 `emergency` 기록으로 확인 필요

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera) → [③](../../2026-11-24/truck-3-overtake-traffic) → [④](../../2026-11-25/truck-4-mixed-traffic) → [⑤](../../2026-11-26/truck-5-follow-camera) → [⑥](../../2026-11-27/truck-6-AC-moto) → [⑦](../../2026-11-27/truck-7-AC-timing-courtesy)

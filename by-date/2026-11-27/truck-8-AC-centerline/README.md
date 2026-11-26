# ⑧ A 맞은편 전부 정지·오토바이 ② 에 옆 / C 중앙선 순간에 오토바이 정지선

**날짜** 2026-11-27 · **이전 버전** ⑦ A·C 타이밍 + 맞은편 차 양보(`truck-7-AC-timing-courtesy`)

⑦을 팀 PC에서 본 뒤 받은 요청을 반영했습니다. A는 우리 차가 정지선을 넘은 뒤 서쪽 도로에 다 들어갈 때까지 맞은편 차가 정지선에서 기다리고, 오토바이는 우리 차가 핸들을 꺾기 시작하는 순간(②) 전후 −0.3~+0.5초에 왼쪽 옆에 오도록 매 순간 속도를 맞춥니다. C는 우리 차 앞끝이 중앙선을 넘는 순간 오토바이가 이미 북쪽 정지선을 지나 있도록(−1.0~0초) 트럭 줄 뒤에 숨은 채 속도를 맞춥니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| F4 | ●●● | 같은 A 칼치기 30판에서 우리 뒤 추적 문을 1.5 m로 두면 60~100 km/h 오토바이를 못 따라가 충돌 19판, 진입로에서 넓히면 충돌 0판 → "10 Hz 스캔 사이를 지나가는 빠른 오토바이" 문제와 해결책을 수치로 보여 줌 |
| F3 | ●●● | A는 ② 기준 −0.3~+0.5 s, C는 중앙선 순간 기준 −1.0~0 s로 가장 급한 순간에 맞춤. 실제 값(`cutin_beside_actual_s`, `yield_line_actual_s`) 기록 |
| F5 | ●●○ | A: 왼쪽 뒤 접근을 360° LiDAR로 미리 보고 ② 전에 멈춤(48판 모두). C: 가림 확인(occlusion)은 트럭 그림자 때문에 중앙선에 코를 넣지 않음 |
| F1 | ●●○ | C에서 current는 중앙선에 코를 넣은 뒤 0.5~0.9 s 안에 오토바이가 와 대부분 충돌 → 얼마나 위험한 상황인지 수치로 |
| F7·P1 | ●●○ | 사용자 그림 타이밍(A: ② 때 옆, C: 중앙선 때 정지선)을 그대로 구현 |
| F6 | ●○○ | A에서 먼저 교차로에 들어온 우리 차에 맞은편 차가 양보 |
| F2·F8·P2·P3 | ○○○ |  |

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

- A 맞은편 정지(ⓑ): 우리 차가 정지선을 넘은 순간부터 몸통이 모두 서쪽 도로(x < −10.3 m)에 들어갈 때까지 맞은편 배경 차·트럭이 북쪽 정지선에서 기다림(6 m/s² 이하로 설 수 있는 차만). ⑦은 교차로 칸 안 ~ 맞은편 차로 빠져나갈 때까지, 4 m/s²
- A 오토바이: `cutin_arrive_after_s` 0.8~2.0 s → −0.3~+0.5 s. ① 때 우리 뒤 40~90 m에서 만들고 ② 전까지 매 칸 예상 ②를 다시 계산해 속도를 0~1.3배로 고침. 우리 차가 ① 뒤 0.8 s 넘게 서 있으면 맞추기를 그만두고 지나감
- A 옆으로 빠지기를 매 칸 계산(초당 2.5 m 이하): 마주 오는 차가 옆을 지나면 0.2 m 떨어지는 만큼만 빠짐(⑦의 시나리오 오류 원인 해결), 우리 차가 서서 앞을 막으면 앞끝을 돌아 지나감
- A 카메라: 칼치기 판만 뒤 12 m·위 5.5 m(`follow_camera_cutin`)
- C 오토바이: 기준을 "우리 차 앞끝이 중앙선을 넘는 순간"(`A_center_s`)으로. `yield_emerge_after_s` → `yield_line_offset_s`(−1.0~0 s, 정지선 통과 시각). ① 때 줄 뒤에 숨겨 만들고 빠지기 시작하는 곳까지 숨은 채 속도 맞춤
- 추적 문 `fast_gate_mode`: ⑦의 `north_only` → `skip_junction`(교차로 안만 기본 1.5 m). 비교 표를 문서에 추가
- 보고서 C 가로축: 중앙선 순간 기준 정지선 통과(−1.0~0 s)

## 파일

- [`truck-AC-v8.zip`](truck-AC-v8.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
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
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-AC-v8.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh truck-trial 3 current 100 cutin     # A 칼치기 (카메라가 더 뒤·위)
bash run_demo.sh truck-trial 3 current 45 yield      # C 트럭 양보 옆
bash run_demo.sh truck-sweep --seeds 0-29 --algorithms current,occlusion --ranges 45,100
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 단위 검사 46개 통과 + flow_guard 검사 스크립트 통과
- [검사] 가짜 carla 90판: 실행 오류 0, 시나리오 오류 0(⑦ 3), 오토바이 생략 C 1판(트럭이 서기 전 진입)
- [가짜 환경 관찰] A: 48판 모두 우리 차가 ② 전에 왼쪽 뒤 오토바이를 보고 서서 오토바이가 먼저 지나감(충돌 1). C: current 충돌 19/28, occlusion 은 들어가지 않음. 추적 문 비교 north_only 충돌 19/30, skip_junction 0/30
- [한계] A 맞은편 정지 ⓑ: 30판 중 13판은 우리가 정지선을 넘은 직후(0.5~1.1 s) 이미 가까이 있던 맞은편 차 1대가 교차로를 지나감
- [미검증] 팀 PC CARLA 실행 전

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera) → [③](../../2026-11-24/truck-3-overtake-traffic) → [④](../../2026-11-25/truck-4-mixed-traffic) → [⑤](../../2026-11-26/truck-5-follow-camera) → [⑥](../../2026-11-27/truck-6-AC-moto) → [⑦](../../2026-11-27/truck-7-AC-timing-courtesy) → [⑧](../../2026-11-27/truck-8-AC-centerline)

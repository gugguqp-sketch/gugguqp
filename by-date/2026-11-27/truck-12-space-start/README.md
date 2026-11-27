# ⑫ 스페이스 출발 방식(사람은 출발 순간만)

**날짜** 2026-11-27 · **이전 버전** ⑪ A 출발 25 m · 표시등 작게 · 같은 시드 반복 연습(`truck-11-manual-practice`)

방향키로 오토바이를 직접 모는 것은 너무 어려워서, 사람은 스페이스로 출발 순간만 정하도록 바꿨습니다. 스페이스를 누르면(우리 차가 아직 신호 대기 중이면 우리 차가 출발하는 순간) 딱 한 번 계획을 세웁니다. 목표 속도 50~80 km/h(무작위), A는 우리 차가 좌회전을 시작하는 순간(②) 곧은 우리 차 왼쪽 0.5~1.0 m 옆, C는 우리 차 앞끝이 중앙선을 넘기 0~1초 전에 북쪽 정지선을 지나도록 가속과 출발 시각을 고릅니다. 출발 뒤에는 우리 차에 전혀 반응하지 않아, 우리 차가 그대로 꺾어 들어오면 부딪힙니다. 예전 방향키 조작은 truck-drive로 남겼습니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| ⑧ 고칠 점 ① | ●●● | 출발 뒤 오토바이는 우리 차를 보지 않음(서지도 피하지도 않음) → 피했다면 우리 판단 덕, 부딪히면 우리 차가 들어간 것 |
| F3 | ●●● | 매 판 "꺾기 시작하는 순간 0.5~1.0 m 옆"(A), "중앙선 0~1 초 전 가림에서 튀어나옴"(C)을 만들어 가장 아슬아슬한 상황을 반복 시험 |
| F1 | ●●○ | 판마다 옆 간격·목표 속도·계획과 실제 만남 시각 차이를 기록 |
| F4 | ●●○ | 50~80 km/h 무작위, 판정 순간 속도 기록 |
| F2·F5~F8·P1~P3 | ○○○ |  |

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

- `bash run_demo.sh truck-manual` 이 스페이스 출발 방식이 됨(`--control trigger`). 예전 방향키 조작은 `bash run_demo.sh truck-drive`
- 출발 계획(`scripts/yongam_manual_moto.py` plan_launch): 가속 2~7 m/s² 중 골라 정확히 맞춤, 너무 이르면 기다렸다 최대 가속, 너무 늦으면 최대 가속으로 바로(늦게 도착). 한 번 정하면 바꾸지 않음
- A: 우리 차 뒤 25 m 에서 정지 대기. 신호 대기 중에 누르면 예약 → 준비 자리까지 20 km/h 로 굴러가 섰다가 우리 차 출발 순간 계획. 길은 곧은 우리 차 왼쪽 면 기준 0.5~1.0 m, 정지선에 선 우리 차 뒤끝 + 3~9 m 까지 옆으로 다 빠짐
- C: 트럭(또는 그 뒤 차) 뒤끝 25 m 뒤에서 따라가다 같이 섬. 계획 때 줄 끝 기준으로 트럭 옆(0.3~0.8 m) 빠지는 길을 한 번 정함
- 기록: `trigger_case`, `trigger_target_kmh`, `trigger_accel`, `trigger_wait_s`, `trigger_meet_err_s` 등. 결과 모아 보기에 방식(스페이스 출발/직접 조작) 칸 추가
- 화면 기본: CARLA 화면이 우리 차를 따라감(`trigger.view`)

## 파일

- [`truck-space-start.zip`](truck-space-start.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `configs/yongam/truck-occlusion-v1.json`
  - `docs/TRUCK_OCCLUSION_20261124.md`
  - `docs/progress.md`
  - `run_demo.sh`
  - `scripts/collect_manual_runs.py`
  - `scripts/test_yongam_manual_moto.py`
  - `scripts/yongam_manual_moto.py`
  - `scripts/yongam_mixed_traffic.py`
  - `scripts/yongam_truck_trial.py`
  - `tools/smoke_truck_manual.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-space-start.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh truck-manual cutin current 100 7    # A: 우리 차가 신호 대기 중일 때 스페이스(예약)
bash run_demo.sh truck-manual yield current 100 7    # C: 우리 차가 움직이기 시작할 때 스페이스
bash run_demo.sh truck-manual-report
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 단위 검사 64개 통과(출발 계획 5개 추가)
- [검사] 가짜 carla 160판(누르는 때 4가지 × A·C × current·occlusion × 시드 10): 신호 대기 중·출발 때 누르면 유효, 출발 2 초 뒤·안 누름은 거의 불성립
- [검사] 계획한 만남 시각 vs 우리 차 실제 ② · 중앙선 시각: A −0.2 초, C +0.05 초(current). A 실제 옆 간격 = 계획값
- [관찰] 가짜 환경에서 A 는 우리 차가 왼쪽 뒤 오토바이를 보고 ② 전에 서서 충돌 0, C current 는 20판 중 17판 충돌
- [미검증] 실제 CARLA, 실제 우리 차 출발 가속(2 m/s² 가정)

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera) → [③](../../2026-11-24/truck-3-overtake-traffic) → [④](../../2026-11-25/truck-4-mixed-traffic) → [⑤](../../2026-11-26/truck-5-follow-camera) → [⑥](../../2026-11-27/truck-6-AC-moto) → [⑦](../../2026-11-27/truck-7-AC-timing-courtesy) → [⑧](../../2026-11-27/truck-8-AC-centerline) → [⑨](../../2026-11-27/truck-9-manual-moto) → [⑩](../../2026-11-27/truck-10-manual-tune) → [⑪](../../2026-11-27/truck-11-manual-practice) → [⑫](../../2026-11-27/truck-12-space-start)

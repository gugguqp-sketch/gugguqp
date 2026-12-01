# ⑥ 오토바이 상황 A(좌회전 중 칼치기)·C(양보해 서 있는 트럭 옆으로 튀어나옴)

**날짜** 2026-11-27 · **이전 버전** ⑤ 차량 시점 카메라(`truck-5-follow-camera`)

오토바이 상황을 두 가지로 정리했습니다. A는 우리 차가 정지선을 넘는 순간 뒤에서 나타나, 좌회전을 시작하는 지점에서 우리 차 왼쪽 0.5~1.0 m로 파고드는 칼치기입니다. C는 맞은편 트럭이 정지선에 서서 우리에게 양보하고 있을 때, 트럭 뒤에 숨어 있던 오토바이가 트럭 옆(중앙선 쪽)으로 빠져나와 튀어나오는 상황입니다. 시드마다 A·C가 50:50으로 나옵니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| F3 | ●●● | A(뒤에서 오는 위험)와 C(앞의 가려진 곳에서 오는 위험) 두 가지 어려운 상황을 옆 간격·튀어나오는 시점·속도별 성공 영역 지도로 보여 줌 |
| F5 | ●●● | 360° LiDAR 하나로 뒤 칼치기와 앞 트럭 가림을 모두 다룸(상용차의 레이더 후방 경고와 대비). C는 "보이지 않음 ≠ 없음"을 가장 깔끔하게 보여 줌 |
| F1 | ●●○ | 옆 간격 0.5~1.0 m, 반응 지연(튀어나옴 → 우리 차 감속·정지까지) 같은 수치로 위험도 표현 |
| F7·P1 | ●●○ | "좌회전 중 이륜차 칼치기", "양보해 준 차 옆에서 나온 이륜차"는 실제로 흔한 사고 유형(통계 출처는 보강 필요) |
| P2 | ●●○ | 오토바이를 가림 전에 LiDAR로 봤는지(`detected_before_emerge`), 처음 감지 시각·거리 기록 |
| F4 | ●○○ | 바짝 붙는 60~100 km/h 오토바이 추적 확인 |
| F6 | ●○○ | 신호 순서 + 양보 수락 규칙을 따르는 주행 |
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

- A 칼치기: 우리 차가 정지선을 넘는 순간 우리 좌회전 시작까지 걸릴 시간을 계산해, 그때 오토바이가 우리 왼쪽 옆에 오도록 뒤에서 출발시킴. 옆 간격 0.5~1.0 m, 도착 시점·빠지는 거리 무작위(④의 "신호 기준 시간"에서 "우리 차 기준"으로 변경)
- C 트럭 양보 옆: 트럭이 북쪽 정지선에 서서(감속 2.5 m/s²) 양보, 우리 차가 지나가면 재출발. 우리 차가 정지선을 넘으면 트럭과 뒤에 줄 선 차 뒤에 숨어 있던 오토바이가 줄 끝 뒤에서 중앙선 쪽으로 빠져 트럭 옆(0.3~0.8 m)을 지나 튀어나옴
- ④의 "교차로 앞 트럭 추월"은 `truck_overtake` 로 남겨 두고 기본 비율 0. 오토바이 유형 비율은 `mix.moto_type_weights`
- 새 판단 옵션 `scripts/yongam_yield_accept.py`(양보 수락, 기본 켬): 지금 진입 판단은 서 있는 맞은편 차에게도 계속 양보해서 C가 생기지 않음 → "맞은편 차가 정지선에 1.5초 이상 서 있으면 들어간다"는 사람 운전자 규칙을 LiDAR 관측만으로 추가. `accept_yield: false` 로 끄면 예전 판단
- 오토바이 등장 직전 다른 차와 겹침 검사(아직 안 나타난 차까지 포함), 4초 안에 안 풀리면 "생략"으로 기록. 시험 차량끼리 겹친 판은 `scenario_error`
- 기록 추가: 생략 이유, 옆 간격, 튀어나온 시각, 가림 전 감지 여부, 반응 지연, 트럭 정지·출발 시각과 이유
- 보고서: 상황별(A·C) 표, 성공 영역 지도 가로축(A=옆 간격, C=튀어나오는 시점), "오토바이 생략·불성립"·"시나리오 오류"·"반응 지연" 칸
- `run_demo.sh truck-trial` 5번째 인자: `random`·`cutin`(A)·`yield`(C)

## 파일

- [`truck-AC-moto.zip`](truck-AC-moto.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `configs/yongam/truck-occlusion-v1.json`
  - `docs/TRUCK_OCCLUSION_20261124.md`
  - `docs/progress.md`
  - `run_demo.sh`
  - `scripts/plot_truck_sweep.py`
  - `scripts/test_yongam_mixed_traffic.py`
  - `scripts/test_yongam_yield_accept.py`
  - `scripts/yongam_mixed_traffic.py`
  - `scripts/yongam_truck_trial.py`
  - `scripts/yongam_yield_accept.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-AC-moto.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh prepare-signal
bash run_demo.sh truck-trial 3 current 100 cutin     # A 칼치기로 고정
bash run_demo.sh truck-trial 3 current 45 yield      # C 트럭 양보 옆으로 고정
bash run_demo.sh truck-sweep --seeds 0-29 --algorithms current,occlusion --ranges 45,100
bash run_demo.sh truck-report results/sweep-truck-<시각>
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 단위 검사 42개 통과(양보 수락 5개, A·C 계산 5개 추가)
- [검사] 가짜 carla 90회(시드 30 × current 45·current 100·occlusion 100): 오류 0. 시험 차량끼리 겹침 3회(모두 A에서 오토바이가 우리 차 때문에 급제동한 뒤 마주 오는 차와 엇갈림 → 시나리오 오류로 통계 제외)
- [가짜 환경 관찰] current는 A·C 모두 충돌이 나옴(C가 더 많음). occlusion은 A에서 충돌 0, C에서는 트럭 그림자 때문에 양보를 받지 않고 기다림
- [미검증] 팀 PC CARLA 실행 전

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera) → [③](../../2026-11-24/truck-3-overtake-traffic) → [④](../../2026-11-25/truck-4-mixed-traffic) → [⑤](../../2026-11-26/truck-5-follow-camera) → [⑥](../../2026-11-27/truck-6-AC-moto)

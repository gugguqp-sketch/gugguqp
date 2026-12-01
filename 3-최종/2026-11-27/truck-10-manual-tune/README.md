# ⑩ 수동 조작 다듬기(A 출발 15 m, C 우리 차 표시등)

**날짜** 2026-11-27 · **이전 버전** ⑨ 오토바이 수동 조작 + 교차로 차량 4대(`truck-9-manual-moto`)

⑨ 수동 조작을 팀 PC에서 직접 몰아 본 뒤 받은 요청을 반영했습니다. A는 오토바이가 우리 차 뒤 15 m(기존 5 m)에서 출발합니다. C는 트럭에 가려 우리 차가 안 보여 언제 출발할지 알 수 없었기 때문에, 화면을 트럭 너머가 보이게 높이고 우리 차 위에 색으로 상태를 알려 주는 표시등을 달았습니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| F3 | ●●○ | A 에서 출발 거리가 늘어 판정 순간 50~80 km/h 를 낼 수 있음 → 빠른 칼치기까지 시험 |
| F4 | ●●○ | A 판정 순간 속도가 높아짐(가짜 환경 가상 운전자 54 → 67~72 km/h) |
| F1 | ●○○ | C 에서 타는 사람이 우리 차 출발을 보고 가장 위험한 순간을 노릴 수 있음 |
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

- A: 수동 오토바이 출발 자리 우리 차 뒤끝 5 m → 15 m(`manual.cutin_behind_m`). 남쪽 도로(49 m) 안
- C: CARLA 화면을 오토바이 뒤 9 m·위 7.5 m·아래로 22°로(`manual.camera_yield`) → 트럭 너머 교차로가 보임
- C: 우리 차 위 4.5 m 표시등(`manual.A_marker`): 빨강 = 정지선 대기, 노랑 = 출발함, 초록 = 정지선 넘음(판정 성립 시작). 글자 없음

## 파일

- [`truck-manual-tune.zip`](truck-manual-tune.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `configs/yongam/truck-occlusion-v1.json`
  - `docs/TRUCK_OCCLUSION_20261124.md`
  - `docs/progress.md`
  - `scripts/yongam_truck_trial.py`
  - `tools/fake_carla/carla.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-manual-tune.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh truck-manual cutin
bash run_demo.sh truck-manual yield
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 단위 검사 통과(수동 조작·혼합 교통·트럭 오토바이)
- [검사] 가짜 carla 가상 운전자 108판: 판정 결과 ⑨과 같음, A 생성 위치 우리 차 뒤 15 m 확인
- [미검증] 실제 CARLA 에서 표시등이 트럭 뒤에서 잘 보이는지, 높인 화면에서 조작이 편한지

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera) → [③](../../2026-11-24/truck-3-overtake-traffic) → [④](../../2026-11-25/truck-4-mixed-traffic) → [⑤](../../2026-11-26/truck-5-follow-camera) → [⑥](../../2026-11-27/truck-6-AC-moto) → [⑦](../../2026-11-27/truck-7-AC-timing-courtesy) → [⑧](../../2026-11-27/truck-8-AC-centerline) → [⑨](../../2026-11-27/truck-9-manual-moto) → [⑩](../../2026-11-27/truck-10-manual-tune)

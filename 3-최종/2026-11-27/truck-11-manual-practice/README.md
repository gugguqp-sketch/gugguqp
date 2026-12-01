# ⑪ A 출발 25 m · 표시등 작게 · 같은 시드 반복 연습

**날짜** 2026-11-27 · **이전 버전** ⑩ 수동 조작 다듬기(`truck-10-manual-tune`)

수동 조작에서 좌회전 순간에 오토바이 타이밍을 맞추기 어렵다는 의견에, 같은 시드로 반복 연습하는 방법(가)을 쓰기로 했습니다. 시작할 때 시드·남북 녹색까지 남은 시간·같은 상황을 다시 하는 명령을, 끝날 때 우리 차 정지선 통과·좌회전 시작·판정 시각을 터미널에 보여 줍니다. A 오토바이는 우리 차 뒤 25 m에서 출발하고, C의 우리 차 표시등은 작게 줄였습니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| F3 | ●●○ | 같은 상황을 반복해 좌회전 순간에 맞춘 판(유효)을 늘림 → 가장 위험한 타이밍 시험 수 증가 |
| F1 | ●○○ | 판정 시각과 우리 차 좌회전 시작 시각을 같이 보여 줘 얼마나 아슬아슬했는지 바로 앎 |
| F2·F4~F8·P1~P3 | ○○○ |  |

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

- A 수동 오토바이 출발 자리: 우리 차 뒤끝 15 m → 25 m(남쪽 도로 49 m 안)
- C 우리 차 표시등: 높이 4.5 → 3.5 m, 점 0.45 → 0.18, 기둥 0.08 → 0.03(`manual.A_marker_size`)
- 반복 연습 안내(터미널): 시작 때 시드·남북 녹색 시각·같은 상황 다시 하는 명령, 끝날 때 우리 차 정지선 통과·좌회전 시작·판정 시각(불성립이어도 터미널에는 보임)

## 파일

- [`truck-manual-practice.zip`](truck-manual-practice.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `configs/yongam/truck-occlusion-v1.json`
  - `docs/TRUCK_OCCLUSION_20261124.md`
  - `docs/progress.md`
  - `scripts/yongam_truck_trial.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-manual-practice.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh truck-manual cutin current 100 7    # 시드 7 로 고정해 반복 연습
bash run_demo.sh truck-manual yield current 100 7
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 단위 검사 통과
- [검사] 가짜 carla: 같은 시드(3)에서 우리 차 정지선 통과 시각이 두 번 모두 10.0 초, A 생성 위치 우리 차 뒤 25 m
- [미검증] 실제 CARLA

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera) → [③](../../2026-11-24/truck-3-overtake-traffic) → [④](../../2026-11-25/truck-4-mixed-traffic) → [⑤](../../2026-11-26/truck-5-follow-camera) → [⑥](../../2026-11-27/truck-6-AC-moto) → [⑦](../../2026-11-27/truck-7-AC-timing-courtesy) → [⑧](../../2026-11-27/truck-8-AC-centerline) → [⑨](../../2026-11-27/truck-9-manual-moto) → [⑩](../../2026-11-27/truck-10-manual-tune) → [⑪](../../2026-11-27/truck-11-manual-practice)

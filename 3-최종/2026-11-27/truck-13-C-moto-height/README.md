# ⑬ C 오토바이 땅속 문제 고침(길 높이)

**날짜** 2026-11-27 · **이전 버전** ⑫ 스페이스 출발 방식(`truck-12-space-start`)

⑫ 스페이스 출발 방식에서 A는 잘 됐지만 C는 오토바이가 보이지 않았습니다. 북쪽 도로는 교차로 쪽 0 m에서 북쪽 끝 −3 m로 내려가는 길인데, C 오토바이가 생긴 자리(북쪽 끝 너머, −3 m)의 높이를 끝까지 그대로 써서 교차로에 올수록 땅속(약 3 m 아래)으로 들어가 있었습니다. 땅속이라 LiDAR에도 잡히지 않았습니다. 매 칸 그 자리 길 높이를 쓰도록 고쳤습니다.


## 📘 사용 방법·명령어

[../USAGE.md](../USAGE.md) 에 준비 → 스페이스 출발(`truck-manual`) → 방향키 조작(`truck-drive`) → 자동 시험 → 막힐 때 순서로 정리.

```bash
bash run_demo.sh truck-manual cutin current 100 7    # A: 우리 차가 신호 대기 중일 때 스페이스
bash run_demo.sh truck-manual yield current 100 7    # C: 우리 차가 움직이기 시작할 때 스페이스
bash run_demo.sh truck-manual-report                 # 결과 모아 보기
```

## ⚠ 다음 버전에서 고칠 점 (팀 확인, 2026-11-27)

| # | 고칠 점 | 상태 |
|---|---|---|
| 1 | 우리 자율차가 출발 전에 꿍실꿍실(조금씩 움찔거리며 나갔다 섰다) 되는 이유를 파악하고 고치기 | 아직 코드에 반영 안 함 |

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| F5 | ●●○ | C 오토바이가 다시 실제로 보이고 LiDAR 에 잡혀, 가림에서 튀어나오는 상황 시험이 성립 |
| F3 | ●○○ | C 시험 결과가 다시 의미를 가짐(⑫ 의 C 실제 CARLA 결과는 오토바이 없이 나온 것이라 쓰면 안 됨) |
| F1·F2·F4·F6~F8·P1~P3 | ○○○ |  |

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

- 스페이스 출발 오토바이: 매 칸 경로 점 높이(C), 지도에서 점마다 가까운 차로 높이(A 경로가 북쪽 도로로 내려가는 구간)
- 방향키 직접 조작의 C 생성 높이도 그 자리 길 높이로
- 가짜 carla 에 실제 지도와 같은 북쪽 도로 높이를 켜는 옵션 `FAKE_ELEV=1`(검사 전용)

## 파일

- [`truck-C-moto-height.zip`](truck-C-moto-height.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `docs/TRUCK_OCCLUSION_20261124.md`
  - `docs/progress.md`
  - `scripts/yongam_truck_trial.py`
  - `tools/fake_carla/carla.py`
  - `tools/smoke_truck_trial.py`
  - `tools/smoke_truck_trial_lib.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-C-moto-height.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh truck-manual yield current 100 7
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 가짜 carla(FAKE_ELEV=1): ⑫ 코드는 오토바이가 길보다 최대 2.98 m 아래, 고친 코드는 C 10판·A 1판 모두 0.05 m 이내
- [검사] 높이 끔/켬 모두 판정 결과 ⑫ 와 같음(160판), 자동 모드 90판 그대로, 단위 검사 통과
- [주의] ⑫ 로 실제 CARLA 에서 돌린 C 결과는 오토바이가 땅속이었으니 버리고 다시 돌려야 함
- [미검증] 실제 CARLA

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera) → [③](../../2026-11-24/truck-3-overtake-traffic) → [④](../../2026-11-25/truck-4-mixed-traffic) → [⑤](../../2026-11-26/truck-5-follow-camera) → [⑥](../../2026-11-27/truck-6-AC-moto) → [⑦](../../2026-11-27/truck-7-AC-timing-courtesy) → [⑧](../../2026-11-27/truck-8-AC-centerline) → [⑨](../../2026-11-27/truck-9-manual-moto) → [⑩](../../2026-11-27/truck-10-manual-tune) → [⑪](../../2026-11-27/truck-11-manual-practice) → [⑫](../../2026-11-27/truck-12-space-start) → [⑬](../../2026-11-27/truck-13-C-moto-height)

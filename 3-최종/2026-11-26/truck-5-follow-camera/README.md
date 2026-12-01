# ⑤ 차량 시점 카메라 + 신호 표시 끔

**날짜** 2026-11-26 · **이전 버전** ④ 혼합 교통 버전(`truck-4-mixed-traffic`)

시험 화면을 우리 차를 뒤에서 따라가는 차량 시점으로 바꾸고, 가상 신호 표시(색 점·글자)는 기본으로 껐습니다. 신호 순서 자체는 그대로 지킵니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| F3·F5 | ●○○ | 발표 시연에서 우리 차 입장에서 칼치기·트럭 가림을 보여 주기 좋음(판단은 그대로) |
| 나머지 | ○○○ | 화면만 바뀜 |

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

- 관전 카메라 기본값 `camera=follow`: 우리 차 뒤 7.5 m·위 3.2 m에서 12° 내려다보며 따라감(`follow_camera`에서 조정)
- `fixed`(교차로 내려다봄)·`none` 선택 가능. `run_demo.sh truck-trial` 6번째 인자
- 가상 신호 표시 `show_signal_overlay` 기본 끔
- 판단·센서·채점은 ④와 같음

## 파일

- [`truck-follow-camera.zip`](truck-follow-camera.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `configs/yongam/truck-occlusion-v1.json`
  - `docs/progress.md`
  - `run_demo.sh`
  - `scripts/yongam_truck_trial.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-follow-camera.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh truck-trial 3 current 100 cutin          # 차량 시점(기본)
bash run_demo.sh truck-trial 3 current 100 cutin fixed    # 교차로 내려다보기
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [검사] 단위 검사 32개 통과, 가짜 carla 실행 확인
- [미검증] 팀 PC CARLA 화면 확인 전

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera) → [③](../../2026-11-24/truck-3-overtake-traffic) → [④](../../2026-11-25/truck-4-mixed-traffic) → [⑤](../../2026-11-26/truck-5-follow-camera)

# ② 관전 카메라 위치 수정

**날짜** 2026-11-24 · **이전 버전** ① 트럭 가림 첫 버전(`truck-1-occlusion`)

시험 화면이 지도를 불러올 때의 시점 그대로라 좌회전·오토바이가 안 보이던 문제를 고쳤습니다. 시작하면 우리 차 뒤 위쪽에서 교차로와 맞은편 차로가 보이게 카메라를 옮기고, 끝나면 원래 위치로 돌립니다.

## 받은 피드백 중 보완한 곳

| 피드백 | 보완 | 내용 |
|---|---|---|
| F3 | ●○○ | 시연 화면에서 트럭·오토바이·좌회전이 한 화면에 보여 "어떤 상황에서 성공했는지"를 눈으로 보여 줄 수 있음(판단은 그대로) |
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

- `scripts/yongam_truck_trial.py`: 관전 카메라(spectator)를 (x=12, y=48, z=24, 아래 26°, 북서쪽)로 옮기고 끝나면 복원
- `configs/yongam/truck-occlusion-v1.json`: `spectator` 설정 추가
- `tools/fake_carla/carla.py`: 가짜 carla에 관전 카메라 추가
- 판단·센서·채점은 ①과 같음

## 파일

- [`truck-camera-fix.zip`](truck-camera-fix.zip): 팀 PC 프로젝트 폴더에 덮어쓸 바뀐 파일 묶음
- [`files/`](files): 같은 내용을 풀어 둔 것(웹에서 보기용)

  - `configs/yongam/truck-occlusion-v1.json`
  - `scripts/yongam_truck_trial.py`
  - `tools/fake_carla/carla.py`

## 적용과 실행

```bash
cd ~/다운로드/team-final/autonomous-driving-sim        # 팀 PC 프로젝트 폴더
.venv-carla/bin/python -m zipfile -e ~/다운로드/truck-camera-fix.zip .            # 바뀐 파일 덮어쓰기(아무 출력 없으면 정상)
```

```bash
bash run_demo.sh truck-trial 3 occlusion 45
```

`prepare-signal`(지도 불러오기)은 CARLA 서버를 켠 뒤 한 번만 하면 됩니다. 결과는 `results/team-truck-…/`(`summary.json`, `vehicles.csv`, `paths.svg`, 오토바이 경로)에 남습니다.

## 검증 상태

- [미검증] CARLA 화면 확인 전에 ③으로 넘어감
- [검사] 가짜 carla로 실행·기록 확인

---
전체 흐름: [①](../../2026-11-24/truck-1-occlusion) → [②](../../2026-11-24/truck-2-camera)

# 트럭 가림·혼합 교통 시험 사용 방법 (2026-11-27 ⑬ 기준)

팀 PC 기준: 프로젝트 `~/다운로드/team-final/autonomous-driving-sim`, CARLA 0.9.15(`CARLA_ROOT=/home/ghb/carla`).
⑬ 까지의 zip 을 순서대로 덮어쓴 상태라고 가정합니다. 처음부터 맞추려면 ⑥~⑬ zip 을 번호 순서대로 덮어쓰세요(뒤 것이 앞 것을 덮어씀).

## 1. 준비 (컴퓨터 켤 때마다)

| 순서 | 명령 | 하는 일 | 정상 결과 |
|---|---|---|---|
| 1 | `cd ~/다운로드/team-final/autonomous-driving-sim` | 프로젝트 폴더로 이동 | 아무 출력 없음 |
| 2 | `bash run_demo.sh server` | CARLA 서버 켜기(창이 뜸). **이 터미널은 그대로 두고** 새 터미널을 엶 | CARLA 화면이 뜸 |
| 3 | `bash run_demo.sh prepare-signal` | 시험 지도 불러오기(서버 켤 때마다 한 번) | 오류 없이 끝남 |

zip 받았을 때 덮어쓰기(아무 출력 없으면 정상):

```bash
.venv-carla/bin/python -m zipfile -e ~/다운로드/받은파일.zip .
```

## 2. 오토바이 스페이스 출발 (시연·사람이 타이밍 정하기) — 기본

```bash
bash run_demo.sh truck-manual cutin current 100 7     # A: 우리 차 뒤에서 칼치기
bash run_demo.sh truck-manual yield current 100 7     # C: 양보해 준 트럭 뒤에서 튀어나옴
```

인자 순서: `truck-manual [cutin|yield] [current|occlusion] [LiDAR 거리 m, 기본 100] [시드, 비우면 무작위] [auto|pygame|terminal]`

| 키 | 뜻 |
|---|---|
| 스페이스 | 오토바이 출발(한 번만) |
| ESC (터미널은 q 도) | 그 판 끝내기 |

- 키는 **실행한 터미널 창을 한 번 클릭해 둔 상태**에서 누릅니다(pygame 이 있으면 pygame 창에서도 됨).
- **A: 우리 차가 신호 대기 중일 때 미리** 누르세요 → `출발 예약` → 우리 차가 출발하는 순간 맞춰 출발. 우리 차가 출발한 뒤 누르면 늘 늦게 도착합니다(오토바이가 25 m 뒤에 있어서).
- **C: 우리 차가 움직이기 시작할 때** 누르세요(미리 눌러도 예약돼서 같음).
- 누르면 터미널에 `출발 계획: 목표 NN km/h · 가속 N m/s² · N 초 뒤 … · 맞춤/늦음/일찍` 가 나옵니다.
- 출발 뒤 오토바이는 정해진 길·속도로만 갑니다(우리 차를 보고 서거나 피하지 않음). 목표 속도 50~80 km/h(시드로 무작위).
  - A: 우리 차가 좌회전을 시작하는 순간(②) 곧은 우리 차 왼쪽 0.5~1.0 m 옆.
  - C: 우리 차 앞끝이 중앙선을 넘기 0~1 초 전에 오토바이가 트럭 옆(0.3~0.8 m)으로 북쪽 정지선을 지남.
- 화면은 우리 차를 따라갑니다. 오토바이를 따라가려면 직접 `--view moto` 를 붙여 실행(아래 5 참고).

### 판정·기록

| 결과 | 조건 | 기록 |
|---|---|---|
| 유효 | 결정적인 순간(A: 오토바이가 우리 차 왼쪽 3 m 안 옆에 온 순간, C: 북쪽 정지선을 지나는 순간) 오토바이가 50 km/h 이상 | `results/team-manual-날짜-시각/` 에 남김 |
| 속도 미달 | 그 순간 50 km/h 미만 | 남김 |
| 불성립 | 그 순간이 없음(스페이스 안 누름, 우리 차가 정지선 넘기 전/빠져나간 뒤, 오른쪽으로 지나감, C 에서 트럭이 양보 중 아님 등) | **아무것도 안 남김**(터미널에 이유만) |

- 충돌은 우리 차가 부딪힌 것만 기록합니다.
- 끝나면 터미널에 `우리 차: 정지선 통과 N 초 · 좌회전 시작 N 초 · 판정 N 초 · 시드 N` 이 나옵니다. 같은 시드로 다시 하면 신호 시간·배경 차가 같습니다.

모아 보기(유효·성공·충돌·속도 미달 개수 표, `results/manual_runs.csv`):

```bash
bash run_demo.sh truck-manual-report
```

## 3. 오토바이 방향키 직접 조작 (예전 방식)

```bash
bash run_demo.sh truck-drive cutin current 100 7
bash run_demo.sh truck-drive yield current 100 7
```

↑ 가속, ↓ 감속(멈춘 뒤에도 뒤로 안 감), ←→ 방향, ESC 끝. 최고 80 km/h. 판정·기록 규칙은 위와 같음.
A 는 우리 차 뒤 25 m, C 는 트럭이 나오고 1 초 뒤 트럭이 나온 자리에서 정지 상태로 시작. C 는 화면이 높이 올라가고 우리 차 위 작은 표시등(빨강 대기·노랑 출발·초록 정지선 넘음)이 보임.

## 4. 자동 오토바이 시험 (사람 없이, 통계용)

```bash
bash run_demo.sh truck-trial 3 current 100 cutin      # 한 판: [시드] [알고리즘] [LiDAR 거리] [random|cutin|yield] [follow|fixed]
bash run_demo.sh truck-sweep --seeds 0-29 --algorithms current,occlusion --ranges 45,100   # 여러 판 자동 반복
bash run_demo.sh truck-report results/sweep-…          # 반복 결과 보고서(그림·표)
```

## 5. 직접 옵션을 줄 때

```bash
.venv-carla/bin/python -B scripts/yongam_truck_trial.py --config configs/yongam/truck-occlusion-v1.json \
  --output results/team-manual-test1 --moto-type yield --algorithm current --lidar-range 100 --seed 7 \
  --control trigger --keys terminal --view moto
```

| 옵션 | 값 |
|---|---|
| `--control` | `trigger`(스페이스 출발) · `manual`(방향키 조작) · `auto`(자동, 기본) |
| `--keys` | `auto`(pygame 있으면 pygame) · `pygame` · `terminal` |
| `--view` | `A`(우리 차 따라가기, 스페이스 출발 기본) · `moto`(오토바이 따라가기, 방향키 조작 기본) |

설정은 `configs/yongam/truck-occlusion-v1.json` 의 `manual`, `trigger`, `mix` 칸(예: `manual.cutin_behind_m` A 오토바이 출발 거리 25, `trigger.yield_follow_gap_m` C 트럭 뒤 간격 25, `mix.trigger_kmh` 목표 속도 [50, 80]).

## 6. 막힐 때

| 증상 | 해결 |
|---|---|
| `지도 확인 실패: 먼저 bash run_demo.sh prepare-signal` | `bash run_demo.sh prepare-signal` 후 다시 |
| `기존 시험 객체 존재` | 앞 판이 덜 정리됨 → 잠깐 기다렸다 다시, 계속되면 CARLA 서버 껐다 켜기 |
| `Killed`(서버가 꺼짐) | 메모리 부족. `pgrep -a CarlaUE4; free -h` 로 확인, 남은 서버는 `pkill -f CarlaUE4` 후 `bash run_demo.sh server` |
| 스페이스가 안 먹힘 | 실행한 터미널 창을 한 번 클릭하고 누르기 |
| `알 수 없는 명령입니다` | 폴더 확인(`cd ~/다운로드/team-final/autonomous-driving-sim`) |

## 7. 다음에 고칠 점 (팀 확인)

| # | 고칠 점 | 상태 |
|---|---|---|
| 1 | **우리 자율차가 출발 전에 꿍실꿍실(조금씩 움찔거리며 나갔다 섰다) 되는 이유를 파악하고 고치기** | 11-30 실제 기록으로 원인 찾음: 진입 출발 뒤 LiDAR 추적 범위 끝(x = 8 m)에서 잘린 길가 고정물을 다가오는 물체로 오인해 급정거 반복 → [기록과 분석](../2026-11-30/truck-13-real-runs/README.md). 아직 안 고침 |
| 2 | ~~A 오토바이 경로가 코딩으로 막아 둔 느낌~~ | ⑨~⑫ 에서 해결(사람이 출발 순간만 정하고 오토바이는 우리 차를 안 봄) |
| 3 | ~~C 오토바이 출발 시점~~ | ⑫ 에서 해결(스페이스 출발), ⑬ 에서 땅속 문제 고침 |

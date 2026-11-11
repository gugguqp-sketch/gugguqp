# 서쪽 도로 무작위 어린이 출현 (선택 `--random-child`, 2026-11-10, CARLA 미검증)

## 한 줄 요약

`--random-child` 를 붙이면 어린이(W)가 서쪽 도로 갓길 **정차 차량 P2·P3·P4 중 하나의 뒤**에서, 시드마다 다른 위치·시점·속도로 나옵니다.

- 붙이지 않으면 v29 그대로입니다: 항상 P4 앞 5 m, A 가 x −53 m 에 오면, 2 m/s.
- A 판단 코드와 입력은 바꾸지 않았습니다. 어린이 위치·출발 조건은 시험 관리 값이며 A 에 전달하지 않습니다.

## 바뀌는 값

| 값 | v29 | 무작위 범위 |
|---|---|---|
| 숨는 차량 | P4 (SUV) | P2 · P3 · P4 |
| 숨는 위치 | P4 앞범퍼에서 약 2.6 m | 그 차 앞범퍼와 다음 차 뒤범퍼 사이 틈 안, 양쪽 범퍼에서 1 m 이상 |
| 나오는 시점 | A 가 x −53 m (앞범퍼–어린이 약 13.9 m) | A 앞범퍼–어린이 12.5~16 m |
| 걷는 속도(나올 때·돌아갈 때) | 2.0 m/s | 1.6~2.4 m/s |
| 차로 안으로 들어오는 곳 | y −1.85 | y −2.4~−1.5 (차로 중심 −1.65) |
| 차를 보는 시간 | 0.4 s | 0.3~1.0 s |

**제외한 차량**

- P1: B 차로 변경 구간입니다.
- P5~P7: 차 사이 틈이 약 2.2 m 로 좁습니다.

**출발 시점 범위의 근거:** 팀 비교 시험(`early-ped`·`late-ped`)에서 쓴 12.4~15.4 m 를 조금 넓혔습니다.

**돌아가는 경사로:** 어린이 위치에 맞춰 함께 옮겨집니다(v29 와 같은 계산).

## 시험 공정성 처리

- **v29 와 같은 조건:** B 가 어린이 위치를 지나간 뒤에만 출발합니다.
- **출발 생략:** B 가 늦게 지나가 A 앞범퍼가 이미 어린이 8 m 안에 와 있으면, 어린이는 출발하지 않습니다. 이벤트 "무작위 어린이 출발 생략" 으로 남습니다.
  - 이때 "A 횡단 정지·재출발 확인" 은 실패가 아니라 `walker_random_notes` 에 기록만 합니다.
- **가림 검증:** 무작위 위치라서 출발 전에 어린이가 라이다에 보일 수 있습니다. 실패로 보지 않고 `walker_random_notes` 에 기록합니다.

## 사용

다른 옵션과 함께 쓸 수 있습니다. 같은 조건을 다시 하려면 `--child-seed 숫자` 를 붙입니다.

```bash
.venv-carla/bin/python -B scripts/yongam_complete_trial.py --config configs/yongam/complete-signal-v29.json --output results/child-$(date +%H%M%S) --random-child
.venv-carla/bin/python -B scripts/yongam_manual_m_trial.py --config configs/yongam/complete-signal-v29-flow.json --crash-only --random-child
.venv-carla/bin/python -B scripts/yongam_driver_m_trial.py --random-child
.venv-carla/bin/python -B scripts/yongam_random_m_trial.py --random-child --child-seed 7
```

## 기록

- 실행 처음에 `== 어린이 시드 …: P3 뒤(앞범퍼에서 2.9 m) · A 가 13.4 m 앞에 오면 출발 …` 이 나옵니다.
- `scenario-config.json` 의 `walker_random` 에 실제 쓴 값이 남습니다. 모니터 위쪽 실행 조건에도 표시됩니다.
- 오토바이 실행 스크립트 요약은 기존 파일 칸 수를 지키려고 별도 파일에 씁니다: `…-summary-child.csv`.

## 확인한 것 / 못 한 것

**확인 (CARLA 없이)**

- `test_yongam_random_child.py`:
  - 같은 시드는 같은 조건입니다.
  - 300 시드에서 P2·P3·P4 가 고루 나옵니다.
  - 모든 위치가 차 사이 틈 안, 범퍼에서 1 m 이상입니다.
  - 원래 설정이 보존됩니다.
  - 옵션이 없으면 v29 그대로입니다.

**못 함 (실제 CARLA)**

- 위치마다 A 의 정지 거리. P2 쪽은 A 가 회전 직후 가속 중이라 속도가 다를 수 있습니다.
- 출발 전 가림 정도
- 경사로가 정차 차량에 닿지 않는지 (v29 에서는 문제 없었음)

# 부딪혔을 때만 실패 (선택 `--crash-only`, 2026-11-10, CARLA 미검증)

## 한 줄 요약

`--crash-only` 를 붙이면 **실제로 부딪혔을 때만** 주행을 실패로 끝냅니다. 나머지 기준은 끝내지 않고 처음 한 번만 기록합니다.

- 붙이지 않으면 지금과 똑같습니다(v29 기준 그대로).
- 원래 설정 파일은 바꾸지 않고, 복사본에 `crash_only: true` 만 넣어 씁니다.

## 실패로 끝나는 것 (충돌)

| 조건 | 설명 |
|---|---|
| CARLA 충돌 센서 감지 | 모든 차·보행자에 달린 충돌 센서 (기존과 같음) |
| 차체 겹침 | 평가용 실제 차체 사이 거리가 0 (충돌 센서가 놓치는 경우 대비) |
| 보행자와 차체 겹침 | 보행자와 어떤 차든 거리 0 |

## 기록만 하는 것 (`summary.json` → `crash_only_notes`, 터미널 `[기록만] …`)

- 차체 간격 0.5 m 미달, 어린이 간격 0.3 m 미달
- 경로 오차 0.5 m 초과·차량 최고 속도 초과, 차체 주행영역 이탈
- 정차 차량이 밀림, 최종 주차 정지 유지
- 보행자 때문에 선 뒤 15 초 안에 복귀 확인 못 함
- 완주 뒤 확인 항목:
  - B 차로 변경 완료
  - B·C 진입 시간차
  - 오토바이 때문에 A 정지·재개
  - 보행자 가림 검증과 정지·재출발
  - 보행자 없는 조건에서 오정지

## 그대로 남는 것 (시험이 계속될 수 없거나 결과를 믿을 수 없는 경우)

- **라이다 처리 누락·측정 0.3 초 넘게 지연:** A 가 센서 없이 달리게 되므로 시험 무효입니다.
- **시뮬레이션·실제 시간 240 초 제한:** 없으면 끝나지 않을 수 있습니다.
- **경로 오차 1 m 초과:** 팀 경로 추종 코드(`RouteFollower`) 자체가 멈춥니다. 자동 차량만 해당합니다.
- **준비 단계 확인:** 맵, 버전, 차량 생성, 출발 구간(외곽) 자체 기준.
- **Esc 로 끝냄:** 사람 운전에서만 해당합니다.

## 결과 상태

- 끝까지 가고 충돌이 없으면: `충돌 없이 완주`
- 기록만 한 항목이 있으면: `충돌 없이 완주 (기준 미달 기록 N건)`
- 충돌이면: `실패`

## 사용

```bash
.venv-carla/bin/python -B scripts/yongam_manual_m_trial.py --crash-only
.venv-carla/bin/python -B scripts/yongam_driver_m_trial.py --crash-only
.venv-carla/bin/python -B scripts/yongam_random_m_trial.py --crash-only
.venv-carla/bin/python -B scripts/yongam_complete_trial.py --config configs/yongam/complete-signal-v29-flow.json --output results/flow-$(date +%H%M%S) --crash-only
```

# CARLA 검증 기록 · 2026-12-10

[전체 15회 결과 CSV](회차별_결과.csv) · [시간별 속도와 모니터 기록 CSV](속도·관측_표시_기록.csv)

입력 재현 10회와 직접 조작 5회를 모았습니다. 개발 중 다른 설정도 포함되어 완료 11회, 최소 간격 기준 중단 4회로 기록했습니다. 시각은 시뮬레이션 경과 시간이고, 차체 간격이 0.50m 미만이면 시험이 중단됩니다.

| 검증 | 변경 전 | 변경 후 |
| --- | --- | --- |
| Space 4.05초 · 가림 감속 시작 | 4.15초 | 2.65초 |
| Space 4.05초 · 가림 감속 중 연속 두 프레임의 최대 속도 하락 | 3.80km/h | 0.33km/h |
| Space 4.05초 · 오토바이 최소 간격 | 0.646m | 0.559m |
| Space 2.65초 · 서쪽 직선 진입 | 23.60초 | 13.45초 |

- 4.05초 비교는 같은 시드와 보행 입력 규칙을 사용한 [변경 전](records/comfort-baseline-405/summary.json)·[최종 설정](records/comfort-coast-405/summary.json) 재현 회차입니다. 속도 하락은 가림 감속으로 표시된 연속 두 프레임(0.05초)에서 차량 속도의 차이를 구했습니다. 값은 CARLA 시뮬레이션에서 측정했습니다.
- 2.65초 비교는 [직접 조작 회차](records/demo-cross-truck-20261210-095216-12711/summary.json)와 같은 Space 시점의 [입력 재현](records/relinked-265/summary.json)입니다. 두 회차의 서쪽 도로 보행 입력은 다릅니다. 시점은 모니터 기록에서 자율차가 `x < -10.3m`가 된 첫 표시 샘플을 사용했습니다.
- 최종 설정의 [Space 4.45초 재현](records/comfort-coast-445/summary.json)에서 접근 물체 표시가 7.85초, 100% 제동 명령이 8.15초에 기록됐습니다. 오토바이 최소 간격은 0.536m, 보행자 최소 간격은 0.741m였고 충돌 없이 완료했습니다.
- 최종 설정의 [직접 조작 회차](records/demo-cross-truck-20261210-101218-22941/summary.json)는 오토바이 최소 간격 1.516m와 보행자 제동을 기록했습니다. 밴 앞 보행자와의 간격이 0.434m에 도달해 중단됐고 충돌 이벤트는 0건입니다.

## 같은 입력으로 재현

`lidar-fusion/`에서 CARLA에 용암 맵을 준비하고 수동 시연을 종료한 뒤 실행합니다. `DEMO_PYTHON`은 CARLA 0.9.15와 SciPy가 설치된 Python 경로입니다. 입력 재현은 조작 창을 띄우지 않습니다.

```bash
PYTHONPATH=truck-team/scripts YONGAM_SNOW_FILTER=classic-fast "$DEMO_PYTHON" -B \
  scripts/rehearse_turn_inputs.py --space 4.45 --output results/rehearsal-445
```

차량이 밴에 접근해 `x < -24.5m`가 되는 시점에 보행자가 차도 쪽으로 1.10초간 이동합니다. 첫 보행 입력 4.20초 후에 보도 쪽으로 1.20초간 이동합니다. 눈 시드는 72, 오토바이 시드는 7입니다. 결과는 지정한 폴더의 `summary.json`, `manual_input.csv`, `telemetry.jsonl`에 저장됩니다.

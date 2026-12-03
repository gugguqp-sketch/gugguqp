# 2026-12-02 CARLA 검증 데이터

이 폴더에는 최종 시연 두 회차의 결과 파일과 앞서 실시한 박스 비교가 있다. CARLA 0.9.15에서 팀의 용암 맵과 지도 경로 오차 0.6m 조건으로 실행했다.

| 파일 | 내용 |
| --- | --- |
| `summary.json` | 주행 종료 상태, 충돌, LiDAR 차선 검출 및 오차 |
| `lane-drive-errors.csv` | 차로 중심 대비 프레임별 위치 오차와 보정 적용 여부 |
| `flow-lanes-input.jsonl.gz`, `flow-lanes-truth.json` | 흐름 차선 후처리에 다시 넣을 수 있는 입력과 채점용 지도 차로 |
| `telemetry.jsonl.gz`, `telemetry-latest.json`, `monitor-history.json` | 브라우저 표시 프레임, 마지막 프레임과 모니터 요약 |
| `browser-box-check.json` | 6.83초에 브라우저가 받은 보정 상자 좌표와 위험 여부 |
| `reaction-timeline.json`, `cleanup.json` | 제어 반응 시각, 회차 종료 후 시뮬레이터 정리 |
| `box-continuity.json` | 앞서 같은 센서 입력으로 비교한 볼라드 4개와 차량 6대의 표시 공백 및 차체 대비 오차 |

`.gz` 파일은 `gzip -dc 파일명.gz`로 읽는다. 브라우저의 기록 재생에 사용하려면 회차 폴더를 시연 폴더의 `results/` 아래로 복사하고, 같은 회차 폴더의 `telemetry.jsonl.gz`를 `telemetry.jsonl`로 풀어 둔다.

## 2026-12-03 추가

| 폴더 | 내용 |
| --- | --- |
| `fake-carla-20261203/` | 트럭 뒤 오토바이 장면 v5(보행자 없음·트럭 우회전·자율차 속도) 가짜 CARLA 흐름 시험 90회 요약과 기존 동작 보존 확인. 실제 CARLA 기록 아님 |

## 2026-12-04 추가

| 폴더 | 내용 |
| --- | --- |
| `fake-carla-20261204/` | 서쪽 도로 밴 앞 보행자 + 오토바이 두 장면(v6) 가짜 CARLA 흐름 시험 36회 요약(Space 시각별 결과, 보행자 사각지대, 트럭 멈춤 위치)과 기존 동작 보존 확인. 실제 CARLA 기록 아님 |

# 보행자 수동 조작과 오토바이 출발 타이밍 시험

<!-- 상태 카드: 3-최종/README.md 의 폴더 상태 표와 맞춘다 -->
> **2026-12-03** · 상태: 검증 기록 · 작성: NJM · 실패 기준: 0.5 m 근접 중단 + 충돌  
> 최신 시연: [2026-12-16/신호연동_통합시연](../../2026-12-16/신호연동_통합시연/README.md) · 전체 목록: [3-최종/README.md](../../README.md)

## 발표 통계에 쓰는 자료

| 장면 | 결과 | 근거 |
|---|---|---|
| 혼잡 교차로에서 Enter로 추월 요청 | 19회 중 완료 13회, 간격 부족 중단 5회, 취소 1회 | [추월 회차](tables/overtake_runs.csv)에서 run_id가 demo-busy-enter로 시작하는 행. [키 입력별 요청 기록](tables/overtake_launch_requests.csv)에는 한 회차의 재요청도 들어간다. |
| 팀 PC에서 Space로 출발 | 16회 중 무충돌 13회, 충돌 3회 | [팀 PC 표](tables/team-space-16.csv) · [팀원이 올린 16회 원본](../../2026-11-30/truck-13-real-runs/runs) |
| 정차 밴 뒤에서 차로 가장자리까지 나왔다가 복귀 | 보도 복귀 후 재출발 9.37초 → 0.50초 | 수정 전후 각 1회. records의 snow-restart-delay와 visible-speed-monitor 묶음에 조건별 comparison.json 수록 |
| 정차 밴 뒤에서 차로 안쪽까지 진입 후 복귀 | 재출발 6.40초 → 0.47초 | 위 두 묶음의 entry 조건. 다시 차도로 나오는 reentry는 별도 조건 |
| 횡단보도 보행자에 이어 오토바이 출발 | 합성 눈 재현 시험 3회 중 완료 2회, 근접 종료 1회, 충돌 0회 | manual-combo-check 묶음의 hybrid 로그 3개. 파일명이 같은 시각의 clear 로그는 별도 조건 |

## 알고리즘 설명

보행자는 방향키로 이동하고 Shift로 달린다. 정차 밴 장면에서는 차도로 나왔다가 같은 쪽으로 돌아가며, 횡단보도에서는 진입하거나 물러날 수 있다. 조작 입력은 보행자의 움직임을 만든다. 자율차는 LiDAR로 추적한 물체가 예정 경로와 겹치는지 판단해 제동하고, 앞쪽이 다시 비면 출발한다. [보행자 입력](algorithm/scripts/yongam_manual_walker.py) · [밴 뒤 주행 판단](algorithm/scripts/random_pedestrian_trial.py)

오토바이는 사람이 출발 시점을 정하고 이후 설정된 경로를 달린다. 혼잡 교차로에서는 요청·실제 출발·첫 관측·제동이 다른 시각이다. 주변 차량 때문에 출발이 보류되면 요청별 사유를 기록한다. [혼잡 교차로](algorithm/scripts/yongam_busy_intersection.py) · [팀 Space 조작](algorithm/truck-team/scripts/yongam_manual_moto.py)

## 원본과 집계 방법

- [회차 색인](tables/run-index.csv)에서 summary.json 위치와 ZIP 이름을 찾는다. [전체 파일 색인](tables/file-index.csv)에는 경로, ZIP, 크기와 SHA-256이 있다. 각 ZIP은 독립적으로 풀 수 있다.
- [위험 판단별 시각](tables/reaction-events.csv)은 기록된 위험 이벤트당 한 행이다. risk_at은 위험 판단, brake_at은 제동 명령, stopped_at은 실제 정지, clear_at은 위험 해제, resumed_at은 재출발이다. 단위는 시뮬레이션 초다. 보도 복귀 시각과 위험 해제 시각은 다를 수 있다.
- 회차 폴더에는 저장된 키 입력, 텔레메트리, 차량 위치, 요약, 모니터 기록이 들어 있다. [팀 수동 시험 로컬 집계](tables/manual_runs.csv)는 팀 PC 16회 표와 출처가 다르다.
- 요약 파일 수는 전체 수동 시연 횟수와 다르다. 직접 입력·입력 재현·무입력 대조·표시 점검·중간 개발 시험이 포함돼 있다. 같은 회차의 복사본이나 키 재입력을 별도 주행으로 세지 않는다. 빈 시간 값은 미기록이고, 충돌 없이도 근접 또는 시간 제한으로 끝날 수 있다.

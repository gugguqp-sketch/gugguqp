# 12월 6일 CARLA 검증 기록

## 트럭 시야 가림 구간 접근 속도 비교

[6회 비교 CSV](회차별_결과.csv) · [대표 회차 요약](records/creep-090-space-295/summary.json) · [대표 입력 로그](records/creep-090-space-295/manual_input.csv)

20Hz 물리와 10Hz LiDAR, 합성 눈 처리 `hybrid`, 눈 시드 72, 오토바이 시드 7에서 출발 시각 세 가지를 시험했습니다. 북쪽 시야가 가려졌을 때의 접근 목표 하한을 1.1m/s에서 0.9m/s로 조정했습니다. 회차마다 같은 규칙으로 Space와 보행 명령을 넣었습니다. 시험에서는 자율차의 `x`가 −24.5m를 지나면 보행자를 1.10초간 차도 쪽으로 움직이고, 첫 입력 4.20초 뒤부터 1.20초간 보도 방향으로 움직였습니다.

| Space 입력 | 수정 전 오토바이 최소 간격 | 수정 후 오토바이 최소 간격 | 수정 후 보행자 최소 간격 |
| --- | --- | --- | --- |
| 0.70초 | 1.732m · 완료 | 1.732m · 완료 | 0.556m |
| 2.95초 | 0.944m · 완료 | 1.076m · 완료 | 0.743m |
| 4.25초 | 0.490m · 간격 기준 중단 | 0.661m · 완료 | 0.741m |

- 간격은 시뮬레이션 차체 사이 최솟값입니다. 0.50m 미만이면 간격 기준으로 중단합니다. 충돌 이벤트는 여섯 회차에서 모두 0건입니다.
- 수정 후 브레이크 명령부터 0.5m/s로 다시 움직일 때까지 오토바이 대응은 1.40~1.55초, 보행자 대응은 1.45~1.65초였습니다. 기존에 완료한 두 시점의 주행 시간은 3.5~4.4 시뮬레이션 초 늘었습니다.
- `van-draws.csv`에는 밴 주변 파란 박스의 그리기 시각, 표시 수명, 중심 좌표가 있습니다. 수정 후 세 회차에 56~59번 그렸고, 같은 회차의 연속 그리기 사이에 표시가 만료되는 구간은 0건이었습니다.

## 발표 그래프와 추가 기록

- [PPT 9쪽 속도 그래프 CSV](../../../presentation/대표_주행_속도점.csv)는 대표 회차의 입력 로그 663프레임에서 4프레임마다 뽑고 마지막 프레임을 포함한 167점입니다. X축은 시뮬레이션 경과 초, Y축은 실제 차량 속도 km/h입니다.
- [PPT 10쪽 재출발 그래프 CSV](../../../presentation/재출발_그래프_수치.csv)는 Space 2.95초와 같은 시드·보행 규칙에서 재출발 설정을 세 가지로 시험한 결과입니다. 브레이크 명령 시점부터 명령 해제 뒤 실제 속도가 0.5m/s에 도달할 때까지 측정했습니다. 원본은 [기본](records/final-demo-bike-caution-295-20261205/summary.json), [대기 단축](records/final-demo-verified-restart-295-20261205/summary.json), [초반 가속](records/final-demo-van-restart-recheck-20261205/summary.json)입니다.
- [추가 14회 검증 목록](추가_검증_목록.csv)에는 수동 시연과 개발 중 조건을 바꾼 기록이 있습니다. 완료 12회, 최소 간격 기준 중단 1회, 시간 제한 1회입니다. 회차마다 설정과 입력이 달라 수치를 비교할 때는 각 요약의 조건을 함께 확인합니다.
- [차선·눈 통합 모니터](records/final-demo-lanes-snow-20261205/browser-lanes-and-snow.png) · [접근 구간 눈발](records/full-route-snow-camera-20261205/approach.png) · [교차로 눈발](records/full-route-snow-camera-20261205/junction.png) · [좌회전 후 직선 눈발](records/full-route-snow-camera-20261205/west-road.png) · [밴 주변 눈발](records/full-route-snow-camera-20261205/west-van.png)
- [필터 켬](records/snow-live-toggle-20261205/01-filter-on.png) · [끔](records/snow-live-toggle-20261205/02-filter-off.png) · [다시 켬](records/snow-live-toggle-20261205/03-filter-restored.png). 이 회차에서는 필터를 끈 구간에서 제거 점 집계가 멈췄고 다시 켜자 집계가 재개됐습니다. 주행은 시간 제한으로 종료되었습니다. [전환 기록](records/snow-live-toggle-20261205/browser-verification.json)

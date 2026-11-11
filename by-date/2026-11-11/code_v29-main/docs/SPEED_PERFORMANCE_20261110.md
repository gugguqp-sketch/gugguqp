# 좌회전·주차 속도 및 끊김 점검 — 2026-11-10

## 확인 결과

새 선택 설정 `configs/yongam/complete-signal-flow-fast-v1.json`을 실제 CARLA 0.9.15에서 한 번 전체 주행했다. `results/flow-fast-20261110-01`: 전체 118.8000 시뮬레이션초, 오류·충돌 이벤트 0, 주차 완료. verify_yongam_stopline.py와 verify_yongam_t_signal.py를 통한 기존 전체 검사 통과. 객체·월드 설정 복원 확인. 이는 고정 flow 한 조건 결과이며 랜덤 단계·다른 시드의 성공을 뜻하지 않는다.

| 항목 | 기존 녹화 flow | 새 fast-v1 실제 결과 |
|---|---:|---:|
| 첫 좌회전 지정 영역 최고 속도 | 12.86 km/h | 19.15 km/h |
| 주차 전진 최고 속도 | 4.67 km/h | 9.71 km/h |
| 주차 후진 최고 속도 | 1.56 km/h | 2.52 km/h |
| 주차 동작 시간 | 19.47초 | 10.47초 |
| 주차 중 최소 평가 차체 간격 | 0.630 m | 0.629 m |
| 전체 최소 평가 차체 간격 | 0.582 m | 0.582 m |

기존 비교는 `final-demo-recorded-flow-20261110-01`. 좌회전 영역은 A 차체 중심의 -12<x<3, -2<y<10인 표본이다. 구간 전체 평균이 아닌 최고 속도. 주차 시간은 주차 제어 루프 시간이며 전체 시연 시간이 아니다. 설정 목표는 회전 6m/s, 주차 전진 3m/s·후진 1.2m/s이나 짧은 거리/가감속 때문에 실측 최고값은 더 낮다. A–M 최소 평가 차체 간격은 새 설정에서 1.108m, 초입 횡단보도와 위험 정지 차체 XY 겹침 표본 0. 경로/간격/주차 위치 허용 기준을 완화하지 않았다.

## 수정

- `yongam_random_motorcycle.route_clearance`: 오토바이 출발 경로의 다각형 거리 반복 계산에서 외접상자 거리 하한으로 불필요한 정밀 계산을 생략. 원래 최소 간격과 경로 선택 순서 보존. 60개 회전 자세의 거리와 정지/이동 4조건 경로 선택 비교 통과.
- `yongam_parallel`: 전진·후진 목표, 감속률, 가속 입력 상한을 설정으로 분리. 기존 설정의 기본 동작은 유지.
- fast-v1은 회전 목표 4→6m/s, 주차 전진 1.5→3m/s, 후진 .65→1.2m/s, 감속률 .6→1.2m/s², 가속 입력 상한 .25→.45. 기존 v29/flow 파일과 `run_demo.sh signal` 기본은 보존.
- 회귀 145개 통과. 새 거리 비교 검사는 외부 ZIP 없이 실행 가능.

## 끊김: 부분 개선, 해결 완료로 표시하지 않음

기존 기록의 오토바이 출발 시점에서 Python 계획 계산이 약 200ms를 차지했고 CARLA world.tick은 약 3ms였다. 최적화 후 실제 7~8초 구간 최고 처리 시간은 225→107ms로 줄었다. 다만 설정 속도와 실행 환경도 달라 단독 최적화 효과를 분리한 비교는 아니다.

전체 주행 최대 처리 시간은 225→123ms지만 95백분위는 52.8→66.7ms, 100ms 초과 프레임 수는 6→15로 늘었다. 회전 중 다른 계산 병목이 남았으므로 전체 프레임이 매끄러워졌거나 렉이 모두 사라졌다고 주장하지 않는다. 다음 작업은 13초대 회전 제어 처리의 세부 시간 측정이다. 비교 수치는 `handoff/speed-performance/*measured.json`, `timing-comparison.json`(팀 ZIP 안)과 원본 frame-timings.json 참조.

## 별개 실패: 메모리 부족으로 CARLA 종료

앞선 팀원 시연 `team-show-flow-20261110-01`은 주차 도중 서버 연결 timeout으로 실패했다. 같은 시각 18:45:03 커널 로그에서 OOM killer가 CarlaUE4를 종료한 사실과 서버 exit137을 확인했다. 주차 성공으로 계산하지 않는다. 사용자가 불필요한 PPT/브라우저 창을 닫은 후 서버 재시작·맵 재준비, 새 fast-v1 전체 주행은 완료했다. 메모리 문제가 영구 해결됐다는 뜻은 아니다. 이전 성공 영상은 그대로 보존했다.

## 실행

기존 서버와 맵 준비 후 한 번에 한 주행만 실행:

```bash
.venv-carla/bin/python -B scripts/yongam_complete_trial.py --config configs/yongam/complete-signal-flow-fast-v1.json --output results/새로운결과폴더
.venv-carla/bin/python -B scripts/verify_yongam_stopline.py results/새로운결과폴더
.venv-carla/bin/python -B scripts/verify_yongam_t_signal.py results/새로운결과폴더
```

이번 속도 수정본은 녹화하지 않았다. 기존 4차 PPT·발표 영상은 이번 변경 전 조건이며 자동 업데이트하지 않았다. 원본 코드 4개와 설정은 `deliverables/speed-performance-20261110-01/before-speed-optimization.zip`으로 보존했다.

# 실행 기록 목차 (초기 → 중간 → 최종)

> 이 문서는 12월 2일까지 기준입니다. 그 뒤 자료와 폴더 상태는 [3-최종/README.md](3-최종/README.md)에 정리했습니다.

실제로 돌린 회차의 요약(`summary.json`), CSV, 터미널 출력, 영상·그림이 어디 있는지 단계별로 모은 목차입니다. 파일은 원래 자리에 그대로 있습니다.
- 코드: [CODE.md](CODE.md)
- 이슈: [ISSUES.md](ISSUES.md)

읽는 법
- **실제 CARLA**: CARLA에서 실제로 주행한 기록입니다. **팀 PC**라고 쓴 것은 팀 노트북에서 돌린 기록입니다.
- **코드 검사**: 가짜 CARLA나 단위 검사로만 확인한 것입니다. 실제 주행 근거로 쓰지 않습니다.
- 전체 원본(`results/`)은 크기 때문에 올리지 않았고, 각 폴더에는 골라 낸 요약만 있습니다.
- 시험마다 장면과 종료 기준이 달라서 회차 수를 성공률로 묶지 않습니다.

| 단계 | 기간 | 발표 자료 |
|---|---|---|
| [초기](#초기) | 9월 ~ 10월 8일 | [T자 계획 초안 9/28](2-중간/2026-11-05/simulation/docs/t-junction-presentation-20260928/t-junction-plan-draft.pptx) · [9/29](2-중간/2026-11-05/simulation/docs/t-junction-presentation-20260929/t-junction-plan-draft.pptx) · [초기 계획](2-중간/2026-11-05/simulation/docs/archive/INITIAL_PROJECT_PLAN.md) (10/4 계획 발표 PPT는 저장소에 없음) |
| [중간](#중간) | 10월 8일 ~ 11월 12일 | [11/5 중간발표 준비 영상 3개와 그래프](2-중간/2026-11-05/simulation/presentation/2026-11-05/README.md) · [발표 구성](2-중간/2026-11-05/simulation/docs/MIDTERM_PRESENTATION_PLAN.md) · [예상 질문](2-중간/2026-11-05/simulation/docs/MIDTERM_QA.md) · [11/12 발표 시연](2-중간/2026-11-12/DEMO_20261112.md) |
| [최종](#최종) | 11월 12일 이후 | [최종발표 PPT](3-최종/2026-12-01/lidar-final-demo/presentation/용암_LiDAR_최종발표_그래프통계수정본.pptx) |

---

## 초기

| 날짜 | 기록 위치 | 돌린 것 | 결과 | 확인 |
|---|---|---|---|---|
| 9월 9일 ~ 10월 4일 | [2-중간/2026-11-05/simulation/docs/history/](2-중간/2026-11-05/simulation/docs/history/README.md) | 날짜별 작업 기록(실패 과정 포함) | – | – |
| 9월 | [단일 차량](2-중간/2026-11-05/simulation/docs/single-vehicle-path-first-run.md) · [정지선](2-중간/2026-11-05/simulation/docs/stop-line-test.md) · [T자](2-중간/2026-11-05/simulation/docs/t-junction-first-run.md) · [두 차량](2-중간/2026-11-05/simulation/docs/two-vehicle-test.md) · [반복 3회](2-중간/2026-11-05/simulation/docs/repeatability.md) | 차량 1대 주행·정지, 정지선, T자 진입, 두 차량 순서 주행 | 문서별 결과 참고(두 차량 시험은 준비 단계 기록) | 실제 CARLA / 코드 검사 |
| 10월 3일 | [turn-A-live-result.md](2-중간/2026-11-05/simulation/docs/turn-A-live-result.md) · [dual-turn-encounter-20261003.md](2-중간/2026-11-05/simulation/docs/dual-turn-encounter-20261003.md) | A 단독 회전·회피·정지, 두 차량 동시 회전 중 마주침·정지 | A 단독 1회 성공 뒤 서버 Signal 11. 두 차량 결과는 문서 참고 | 실제 CARLA |
| 10월 4일 | [1-초기/2026-10-04/evidence/encounter-01/](1-초기/2026-10-04/evidence/encounter-01/) | Town04 두 차량 동시 회전 → 상대 확인 → 정지 유지 | **성공**(종료 코드 0). 41.769초, 상대 확인 중심거리 5.194 m, 최소 차체 간격 1.348 m, 충돌 0 | 실제 CARLA |
| 10월 4일 | [1-초기/2026-10-04/evidence/yield-01/](1-초기/2026-10-04/evidence/yield-01/) · [yield-02/](1-초기/2026-10-04/evidence/yield-02/) | 양보 합의 뒤 B 먼저 통과 | **실패**(종료 코드 1). A 대기·B 진행 합의와 B 재출발은 확인, B 도로 여유 검사에서 두 번 중단. 충돌 0 | 실제 CARLA |
| 10월 4일 | [1-초기/2026-10-04/evidence/server.log](1-초기/2026-10-04/evidence/server.log) · [server-exit-code.txt](1-초기/2026-10-04/evidence/server-exit-code.txt) · [road-check-verification.json](1-초기/2026-10-04/evidence/road-check-verification.json) | CARLA 서버 종료 기록, 도로 경계 재검사 | 서버 Signal 11, 종료 코드 139 | – |
| 정리 | [1-초기/2026-10-04/docs/STATUS.md](1-초기/2026-10-04/docs/STATUS.md) · [1-초기/2026-10-04/docs/PRESENTATION_FACTS.md](1-초기/2026-10-04/docs/PRESENTATION_FACTS.md) | 위 세 회차의 검증 상태 | 동시 접근·정지 성공, 양보 후 통과 미완성 | – |

---

## 중간

| 날짜 | 기록 위치 | 돌린 것 | 결과 | 확인 |
|---|---|---|---|---|
| 10월 29일 ~ 11월 5일 | [2-중간/2026-11-05/simulation/docs/history/](2-중간/2026-11-05/simulation/docs/history/README.md) | 날짜별 작업 기록(실패 과정 포함) | – | – |
| 10월 29일 | [10/29 기록](2-중간/2026-11-05/simulation/docs/history/2026-10-29.md) · [센서 계획](2-중간/2026-11-05/simulation/docs/feedback-sensor-plan.md) | 교수 피드백 반영: 일반 LiDAR 수신 → 후보 → 추적 → LiDAR만으로 제동, LiDAR로 상대 통과를 확인한 뒤 좌회전 | 문서 참고 | 실제 CARLA |
| 10월 30일 ~ 31일 | [10/30 기록](2-중간/2026-11-05/simulation/docs/history/2026-10-30.md) · [10/31 기록](2-중간/2026-11-05/simulation/docs/history/2026-10-31.md) · [용암 맵 개발](2-중간/2026-11-05/simulation/docs/yongam-development.md) | 용암 새 맵과 배경, B 차로 변경 + A LiDAR 감속·추종, 정차 차량 뒤 어린이 출현 → 정지 → 재출발 | 10/31 A 단독 주행·정지 성공(66.15초) 등, 문서 참고 | 실제 CARLA |
| 11월 1일 | [2-중간/2026-11-05/simulation/evidence/2026-11-01/](2-중간/2026-11-05/simulation/evidence/README.md) | 전체 구간, 보행자 출현·비출현 고정 조건 | 138.03초 / 133.43초, 전체 검사 통과. 이후 주차 접근 점군 변수 오류를 찾아 완성 검증으로는 쓰지 않음 | 실제 CARLA |
| 11월 2일 | [2-중간/2026-11-05/simulation/evidence/2026-11-02/](2-중간/2026-11-05/simulation/evidence/2026-11-02/README.md) | 신호 포함 전체 주행 | 141.97초, 오류·충돌 0, 위험 대응·정지·신호·내리막·주차 검사 통과(원래 PC 고정 조건) | 실제 CARLA |
| 11월 3일 | [2-중간/2026-11-05/simulation/evidence/2026-11-04/](2-중간/2026-11-05/simulation/evidence/2026-11-04/README.md) | v18 실제 15회차 | 완주·충돌 0, 무정차 기준 실패 | 실제 CARLA |
| 11월 4일 | [team-signal-20261104-234759-75364](2-중간/2026-11-05/simulation/evidence/2026-11-05/README.md) | **중간발표 준비본 기본 주행**(v20) | 126.53초, 오류·충돌 0, 정지선·신호·주차 검사 통과 | 실제 CARLA |
| 11월 4일 | [고정 12회](2-중간/2026-11-05/simulation/docs/MIDTERM_FROZEN_RESULTS_20261104.md) · [원본 요약](2-중간/2026-11-05/simulation/evidence/2026-11-05/) | 정상·비출현·단일 기능 제거 8회 + 보행자 거리 기준 4회 | 8회 완주·검사 통과, 거리 기준 4회는 장시간 대기로 실패 | 실제 CARLA |
| 11월 4일 | [MIDTERM_RESULTS_20261104.md](2-중간/2026-11-05/simulation/docs/MIDTERM_RESULTS_20261104.md) | LiDAR 점 누락 10%·30% | 30% 누락 0/2(최소 0.372 m, 충돌 0), 10% 누락 통과 | 실제 CARLA |
| 11월 4일 | [browser-verification](2-중간/2026-11-05/simulation/evidence/2026-11-05/browser-verification/) | 브라우저 모니터 표시 확인 | 화면 캡처와 확인 기록 | – |
| 11월 10일 | [02_최신구현과검증결과.md](2-중간/2026-11-12/demo-20261112/02_최신구현과검증결과.md) | fast-v10 주행(`ped-rear-fast-20261110-04`) | 100.30초, 충돌·오류 0, 주차 완료. 실패한 01~03회차도 적어 둠 | 실제 CARLA |
| 11월 11일 | [2-중간/2026-11-12/DEMO_20261112.md](2-중간/2026-11-12/DEMO_20261112.md) | `signal-fast-cross-camera` | 완주, 카메라 차선 193/193 인식, 오차 평균 0.01 m | 실제 CARLA |
| 11월 12일 | [3-최종/2026-11-25/README.md](3-최종/2026-11-25/README.md) | 11월 12일 고정 시연 | 충돌·실행 오류 없이 주차까지 완료 | 실제 CARLA |

- 중간 단계 기록의 다시 검사 방법: [2-중간/2026-11-05/simulation/evidence/README.md](2-중간/2026-11-05/simulation/evidence/README.md)
- 무작위·사람 조작 실행(11월 7일 ~ 11일)은 대부분 원래 PC `results/`에만 있고, 이슈는 [ISSUES.md](ISSUES.md#중간)에 적었습니다.

---

## 최종

| 날짜 | 기록 위치 | 돌린 것 | 결과 | 확인 |
|---|---|---|---|---|
| 11월 24일 | [① 검증 상태](3-최종/2026-11-24/truck-1-occlusion/README.md) | 트럭 가림, 시드 3 `current`·`occlusion`(LiDAR 45 m) | 둘 다 통과(화면 녹화로 확인). 자동 반복 수치는 CARLA에서 안 돌림 | 실제 CARLA (팀 PC) |
| 11월 24일 ~ 27일 | ②~⑬ 각 README의 "검증 상태" · [목록](CODE.md#트럭-가림-시험-목록) | 만들 때는 가짜 CARLA 90~160판과 단위 검사로 확인 | 팀이 팀 PC에서 본 결과는 다음 버전에 반영(⑦을 보고 ⑧, ⑫에서 C 오토바이가 안 보여 ⑬). ④는 `truck-trial 3 current 100 cutin` 정상 실행 확인(11/26). 회차 기록 파일은 저장소에 없음 | 코드 검사 + 팀 PC 화면 확인 |
| 11월 25일 | [3-최종/2026-11-25/evidence/](3-최종/2026-11-25/README.md) | 후방 오토바이 60·70·80 km/h 각 2회, 수동 보행자 구간 | 오토바이 6회 모두 충돌 없이 0.5 m 시험 기준에서 중단(최소 0.297~0.455 m). 보행자 교차로 시험은 간격 기준 중단 | 실제 CARLA |
| 11월 27일 | [lidar-live-demo/evidence/](3-최종/2026-11-27/lidar-live-demo/README.md) · [runs.csv](3-최종/2026-11-27/lidar-live-demo/evidence/runs.csv) | 수동 보행자 2장면, 혼잡 교차로 8대·11대, 추월 오토바이 | 9회 중 8회 완료, 1회 간격 기준 중단(0.396 m), 충돌 0 | 실제 CARLA |
| 11월 27일 | [north-occlusion](3-최종/2026-11-27/lidar-live-demo/evidence/north-occlusion/summary.json) | 북쪽 트럭 가림 110 km/h 22회 | 최소 간격 1.25~1.26 m, 12초 안에 좌회전 완료는 못 함 | 실제 CARLA |
| 11월 28일 | [lidar-snow-demo/evidence/](3-최종/2026-11-28/lidar-snow-demo/README.md) | 주행 중 눈 필터 전환 4회, 같은 조건 켬·끔 1회씩 | 전환 4회 중 3회 완료·1회 시간 제한. 켬 31.73초 완료, 끔 45초 시간 제한 | 실제 CARLA |
| 11월 28일 | [overtake_runs.csv](3-최종/2026-11-28/lidar-snow-demo/evidence/overtake/overtake_runs.csv) · [출발 요청](3-최종/2026-11-28/lidar-snow-demo/evidence/overtake/overtake_launch_requests.csv) | Enter 출발 추월 오토바이 19회 | 간격 기준 중단 5회 포함 | 실제 CARLA |
| 11월 30일 | [truck-13-real-runs/](3-최종/2026-11-30/truck-13-real-runs/README.md) · [runs.csv](3-최종/2026-11-30/truck-13-real-runs/runs.csv) | ⑬ Space 출발 오토바이 A 9판·C 7판(`current`, 시드 7) | 유효 16, 충돌 3. 출발 뒤 급정거 5~20번 | 실제 CARLA (팀 PC) |
| 11월 30일 | [lidar-final-demo/evidence/](3-최종/2026-12-01/lidar-final-demo/README.md#검증) 안의 `*-20261130-*` 폴더 | 별도 로컬 시험: 눈 켬·끔 짝 비교, 눈 속 수동 보행자, 박스 시간 보정, 횡단 뒤 Space 추월 | 합성 눈 켬 3회 완료·끔 3회 시간 제한, 누적 정지 시간 중앙값 44.70초 → 13.17초 · [비교표](3-최종/2026-12-01/lidar-final-demo/evidence/snow-matched-repeat-20261130-064225/comparison.csv) | 실제 CARLA |
| 12월 1일 | [crosswalk-entry-check-20261201/](3-최종/2026-12-01/lidar-final-demo/evidence/crosswalk-entry-check-20261201/) | 횡단 입구에서 멈췄다 다시 진입(같은 보행 입력) | 영역만 좁힌 시험 0.48 m에서 중단 → 진입 이력 적용 뒤 보행자 1.59 m·오토바이 1.12 m로 완료 | 실제 CARLA (재현 입력) |
| 12월 1일 | 같은 폴더의 표시 비교 | 볼라드·보행자 박스 표시 | 볼라드 끊김 169→0, 166→2, 157→0, 131→3. 보행자 박스 0.825초 → 1.00초 | 실제 CARLA |
| 12월 1일 | [demo-cross-bike 3회](3-최종/2026-12-01/lidar-final-demo/README.md#검증) | 직접 조작 횡단 + 추월 | 0.46 m·0.47 m 간격 기준 중단 2회, 2.02 m 완료 1회, 충돌 0 | 실제 CARLA |
| 12월 1일 | [demo-cross-truck-20261201/](3-최종/2026-12-01/lidar-final-demo/evidence/demo-cross-truck-20261201/README.md) | 맞은편 트럭 뒤 오토바이 v2 영상·v3 기록 | LiDAR 첫 관측 약 10 m, 위험 판단·제동 없음, 최소 0.18 m | 실제 CARLA (팀 PC) |
| 12월 1일 | [PAINT_LANES.md](3-최종/2026-12-01/lidar-final-demo/docs/PAINT_LANES.md#결과-2026-12-01-용암-교차로-맑음) | 도색 반사 차선, 일부러 0.6 m 틀린 지도로 7회 | 7회 완주·충돌 0, 차로 가운데에서 중앙값 5.1~6.8 cm. 지도만 따라가면 6.9초에 0.43 m로 중단 | 실제 CARLA |
| 12월 1일 | [FLOW_LANES.md](3-최종/2026-12-01/lidar-final-demo/docs/FLOW_LANES.md#결과-용암-교차로-2026-12-01) | 흐름 차선, 맑음 2회·눈 1회 | 차로 중심 오차 중앙값 0.5 cm·6.8 cm(맑음), 24.2 cm(눈). 저장한 LiDAR 입력을 다시 넣어 계산 | 실제 CARLA + 기록 재생 |
| 12월 2일 | [ROBUST_TRACKING.md](3-최종/2026-12-01/lidar-final-demo/docs/ROBUST_TRACKING.md#결과-저장한-같은-입력으로-재생-혼잡-교차로-1회) | 추적 강화 전·후, 혼잡 교차로 1회 기록을 같은 입력으로 재생 | 이동 보고 중 가짜 61% → 7.4%, 보행자 55건·오토바이 35건 이동 보고는 그대로 | 기록 재생 |
| 12월 2일 | 같은 문서 | 기존·강화 추적으로 혼잡 교차로 1회씩 주행 | 둘 다 완주·충돌 0. 멈춘 시간 11.0초 → 6.9초, 최소 간격 0.66 m → 1.14 m. 이전 회차 간 차이와 숫자가 같아 개선 효과는 미확인 | 실제 CARLA |

- v4(64채널) `demo-cross-truck`은 아직 실제 CARLA 기록이 없습니다.

# 코드 목차 (초기 → 중간 → 최종)

> 이 문서는 12월 2일까지 기준입니다. 그 뒤 자료와 폴더 상태는 [3-최종/README.md](3-최종/README.md)에 정리했습니다.

파일은 원래 자리에 그대로 두고, 단계별로 찾아갈 수 있게 정리한 목차입니다.
- 실행 기록: [RUN_LOGS.md](RUN_LOGS.md)
- 이슈: [ISSUES.md](ISSUES.md)
- 단계 폴더(날짜별 파일 목록): [1-초기](1-초기/README.md) · [2-중간](2-중간/README.md) · [3-최종](3-최종/README.md)

공통 사항
- 모든 코드는 CARLA 0.9.15(서버·Python API), Ubuntu 22.04 x86_64, Python 3.10 기준입니다.
- CARLA 본체, 가상환경(`.venv-carla`), 실행 결과 폴더(`results/`)는 크기 때문에 올리지 않았습니다.
- `.zip`은 그날 팀원에게 전달한 바뀐 파일 묶음입니다. 기존 폴더에 압축을 풀어 덮어쓰는 방식입니다.

| 단계 | 폴더 | 기간 | 마지막 실행본 |
|---|---|---|---|
| [초기](#초기) | [1-초기/](1-초기/README.md) | 9월 ~ 10월 8일 | [1-초기/2026-10-04/](1-초기/2026-10-04/README.md) · Town04 십자 교차로 양보 시험 |
| [중간](#중간) | [2-중간/](2-중간/README.md) | 10월 8일 ~ 11월 12일 | [2-중간/2026-11-12/demo-20261112/](2-중간/2026-11-12/demo-20261112/) · 11월 12일 발표 시연본 |
| [최종](#최종) | [3-최종/](3-최종/README.md) | 11월 12일 이후 | [3-최종/2026-12-01/lidar-final-demo/](3-최종/2026-12-01/lidar-final-demo/README.md) · 최종발표 시연본 |

---

## 초기

**9월 ~ 10월 8일** · CARLA 기본 맵에서 차량 1대 주행·정지선부터 시작해 비신호 T자·십자 교차로 양보까지 시험했습니다.

| 날짜 | 코드 위치 | 내용 | 대표 실행 |
|---|---|---|---|
| 9월 | [2-중간/2026-11-05/simulation/scripts/](2-중간/2026-11-05/simulation/scripts/) 안의 `single_vehicle_path_test.py`, `stop_line_test.py`, `t_junction_passage_test.py`, `minimal_drive_stop.py` 등 | 차량 1대 경로 추종, 정지선 제동, T자 진입, 두 차량 시험. 중간 묶음에 함께 들어 있습니다. | 각 문서 참고: [단일 차량](2-중간/2026-11-05/simulation/docs/single-vehicle-path.md) · [정지선](2-중간/2026-11-05/simulation/docs/stop-line-test.md) · [T자](2-중간/2026-11-05/simulation/docs/t-junction-first-run.md) |
| 9월 29일 ~ 10월 4일 | [1-초기/2026-10-04/scripts/](1-초기/2026-10-04/scripts/) · [1-초기/2026-10-04/configs/cross_turn/](1-초기/2026-10-04/configs/cross_turn/) | Town04 십자 교차로에서 A 좌회전·B 우회전 동시 접근, 상대 확인 후 정지, 양보 합의 | `1-초기/2026-10-04`에서 `.venv-carla/bin/python -B scripts/cross_turn_encounter_trial.py --plan configs/cross_turn/plan.json --output results/encounter-001` |
| 10월 4일 | [1-초기/2026-10-04/README.md](1-초기/2026-10-04/README.md) | 위 코드의 당시 설명서(파일별 역할, 실행 전제, 한계) | 양보 시험: `scripts/cross_turn_yield_trial.py` (당시 미완성) |
| 10월 7일 | [melon-musk-github-setup.zip](1-초기/2026-10-07/melon-musk-github-setup.zip) | GitHub 이슈 양식, `.gitignore` | – |

- `1-초기/2026-10-04/scripts/tracking_ambiguity.py`는 11월 27일에 추가된 빈 파일이라 초기 코드와 관계없습니다.
- `1-초기/2026-10-04`에서 자동 검사(서버 없이): `.venv-carla/bin/python -B -m unittest discover -s scripts -p test_turn_yield_agreement.py`

---

## 중간

**10월 8일 ~ 11월 12일** · 교수 피드백에 따라 판단을 실제 LiDAR 점군으로 바꾸고 용암동 모티브 맵을 만들었습니다. 용암 교차로 좌회전, 정차 밴 뒤 어린이, T자 우회전, 내리막, 갓길 주차를 한 번에 잇고 LiDAR 모니터를 붙였습니다. 11월 5일 중간발표 준비본 뒤에는 v29·flow, 사람이 모는 오토바이, 무단횡단, 카메라 차선 유지를 더해 11월 12일 발표 시연본을 만들었습니다.

| 날짜 | 코드 위치 | 내용 | 대표 실행 |
|---|---|---|---|
| 10월 29일 | [left_turn_lidar_probe.py](2-중간/2026-11-05/simulation/scripts/left_turn_lidar_probe.py) · [설명](2-중간/2026-11-05/simulation/docs/feedback-sensor-plan.md) | 교수 피드백 반영 첫 단계: 일반 LiDAR 점 수신 → 물체 후보 → 추적 → LiDAR만으로 제동 | 실행 명령은 [10월 29일 기록](2-중간/2026-11-05/simulation/docs/history/2026-10-29.md) 참고 |
| 10월 30일 | [2-중간/2026-10-30/](2-중간/2026-10-30/) · [맵 개발 기록](2-중간/2026-11-05/simulation/docs/yongam-development.md) | 용암 CARLA 맵(`yongam_carla/`), 용암 맵 초안, 멜론 맵 초안 | – |
| 10월 31일 | [run_scenario.py](2-중간/2026-10-31/run_scenario.py) | 용암동 맵 시나리오 실행기 첫 버전: 맞은편 차 양보, 추월 오토바이, 정차 승합차 앞 어린이 | `python run_scenario.py` (먼저 10월 30일 [yongam_carla/load_map.py](2-중간/2026-10-30/yongam_carla/load_map.py)로 맵 불러오기) |
| 11월 1일 ~ 5일 | [2-중간/2026-11-05/simulation/](2-중간/2026-11-05/simulation/README.md) | **중간발표 준비본** (주행 v20 · 배경 v13). 전체 구간 연결, LiDAR 주행 모니터 | `cd 2-중간/2026-11-05/simulation && bash run_demo.sh signal` |
| 11월 2일 | [m_choreography.png](2-중간/2026-11-02/m_choreography.png) | 오토바이 M 동선 그림 | – |
| 11월 4일 ~ 5일 | [2-중간/2026-11-04/](2-중간/2026-11-04/) · [2-중간/2026-11-05/](2-중간/2026-11-05/) | 무작위 끼어들기 v1~v3, 회전 중 끼어들기 v4, LiDAR 표시 v5, 용암 CARLA 맵 묶음 | 압축을 풀어 덮어쓰기 |
| 11월 5일 ~ 7일 | [town01_autoware.zip](2-중간/2026-11-05/town01_autoware.zip) · [2-중간/2026-11-06/](2-중간/2026-11-06/) · [engage_fix](2-중간/2026-11-07/engage_fix) · [engage_fix2](2-중간/2026-11-07/engage_fix2) · Autoware fix3·fix4 | Autoware 연동 시도(Town01, 용암 맵 Lanelet2 변환, engage 수정). 일정상 보류 | – |
| 11월 7일 | [team_v29_randomM.zip](2-중간/2026-11-07/team_v29_randomM.zip) | v29 + 오토바이 무작위 끼어들기 | – |
| 11월 9일 | [2-중간/2026-11-09/](2-중간/2026-11-09/) | 실제 자율차형 교차로 판단(flow), 속도별 급정거 거리, 맞은편 직진 차 통과 즉시 출발, LiDAR 모니터 보강 | – |
| 11월 10일 | [2-중간/2026-11-10/](2-중간/2026-11-10/) | 키보드로 모는 오토바이, 사람 운전자 모델 오토바이, 충돌만 실패 옵션, 무작위 어린이, 무단횡단 v1~v3 · [변경 정리](2-중간/2026-11-10/팀_v29_현재_변경_정리.md) | – |
| 11월 11일 | [code_team-final](2-중간/2026-11-11/code_team-final) | 팀원 최신본 + 무단횡단 + 카메라 차선 유지 + 실시간 확인 창 | `bash run_demo.sh signal-fast-cross-camera` |
| 11월 11일 | [code_v29-main](2-중간/2026-11-11/code_v29-main) | 우리 v29 + 키보드 오토바이·운전자 모델·충돌만 실패·무작위 어린이 + 팀원 최적화·서쪽 도로 속도 | `.venv-carla/bin/python -B scripts/yongam_manual_m_trial.py --config configs/yongam/complete-signal-v29-flow-west-fast.json --crash-only --random-child` |
| 11월 12일 | [2-중간/2026-11-12/demo-20261112/](2-중간/2026-11-12/demo-20261112/) · [demo-20261112.zip](2-중간/2026-11-12/demo-20261112.zip) · [설명](2-중간/2026-11-12/DEMO_20261112.md) | **11월 12일 발표 시연본**: 팀원 최신본(fast-v10) + 어린이 무단횡단 + 카메라 차선 유지 | `bash run_demo.sh signal-fast-cross` |

- 11월 11일 카메라 차선 묶음(v1~v5)과 서쪽 도로 속도 묶음은 [2-중간/2026-11-11/](2-중간/2026-11-11/)에 있습니다.

---

## 최종

**11월 12일 이후** · 구간 단위 검증과 수동 보행자를 더했습니다. 맞은편 트럭 가림 오토바이 시험(①~⑬), 실시간 LiDAR 시연 화면, 합성 눈 필터를 거쳐 12월 1일 최종발표 시연본을 만들었습니다.

| 날짜 | 코드 위치 | 내용 | 대표 실행 |
|---|---|---|---|
| 11월 25일 | [3-최종/2026-11-25/](3-최종/2026-11-25/README.md) | 수동 보행자 두 위치(Firefox 보행자 창), 교차로 구간 시험, 실측 CSV·그래프 | `"$DEMO_PYTHON" -B scripts/yongam_complete_trial.py --config configs/yongam/complete-signal-flow-manual-walker.json --output "results/manual-$(date +%s)"` |
| 11월 24일 ~ 27일 | [트럭 가림 ①~⑬](#트럭-가림-시험-목록) (아래 표) | 맞은편 트럭 가림 + 빠른 오토바이, 혼합 교통, 수동 조작, Space 출발 | `bash run_demo.sh truck-manual cutin current 100 7` · [사용 방법](3-최종/2026-11-27/USAGE.md) |
| 11월 27일 | [lidar-live-demo](3-최종/2026-11-27/lidar-live-demo/README.md) | LiDAR 시연 실행본: GTK 보행자 조작 창, 발표 모니터, CARLA 예정 경로·위험 후보 표시, 혼잡 교차로 | `bash run_demo.sh demo-walk-cross` |
| 11월 28일 | [lidar-snow-demo](3-최종/2026-11-28/lidar-snow-demo/README.md) | 합성 눈 + 주행 중 눈 필터 켜기·끄기, Enter로 오토바이 출발 요청 | `bash run_demo.sh demo-busy-snow hybrid 72` |
| 12월 1일 | [lidar-final-demo](3-최종/2026-12-01/lidar-final-demo/README.md) | **최종발표 시연본** (아래 장면 표) | `bash run_demo.sh demo-cross-bike` |
| 12월 2일 | [static_gate.py](3-최종/2026-12-01/lidar-final-demo/scripts/static_gate.py) · [tracking_eval.py](3-최종/2026-12-01/lidar-final-demo/scripts/tracking_eval.py) · [설명](3-최종/2026-12-01/lidar-final-demo/docs/ROBUST_TRACKING.md) | LiDAR 추적 강화: 정지물(벽면·작은 조각)의 가짜 이동 억제. 최종 시연본 폴더에 추가한 선택 옵션이고 기본 동작은 그대로 | `ROBUST_TRACKING=1 bash run_demo.sh demo-busy-flow` |

11월 30일은 코드를 바꾸지 않고 팀 PC 실행 기록만 올렸습니다([RUN_LOGS.md](RUN_LOGS.md#최종)).

### 최종 시연본 장면

`3-최종/2026-12-01/lidar-final-demo` 폴더에서 실행합니다. 준비: `bash run_demo.sh check-server` → `bash run_demo.sh prepare-signal`. 새 터미널에서 `bash run_demo.sh monitor`를 켜고 http://127.0.0.1:8765/demo 를 엽니다.

| 장면 | 실행 | 설명 |
|---|---|---|
| 정차 밴 뒤 보행자 | `bash run_demo.sh demo-walk-parked-snow` | 보행자 창에서 Enter로 시작, 방향키로 진입했다 돌아옴 |
| 횡단보도와 오토바이 | `bash run_demo.sh demo-cross-bike` | 횡단 뒤 자율차가 다시 움직일 때 Space로 추월 요청 |
| 맞은편 트럭 뒤 오토바이 (v4) | `bash run_demo.sh demo-cross-truck` | Space로 시작, 우리 차 중앙선 진입에 맞춰 오토바이 출발, 이 장면만 LiDAR 64채널 · [설명](3-최종/2026-12-01/lidar-final-demo/docs/CROSS_TRUCK_DEMO.md) |
| 눈 필터 비교 | `bash run_demo.sh demo-busy-snow hybrid 72` | 모니터에서 필터 전/후 비교, 주행 중 켜기·끄기 · [설명](3-최종/2026-12-01/lidar-final-demo/docs/SNOW_LIDAR_TRIAL.md) |
| 흐름 차선 | `bash run_demo.sh demo-lanes` · `bash run_demo.sh demo-lanes-drive 0.6 follow` | 다른 차의 이동 흔적으로 차로·중앙선 추론 · [설명](3-최종/2026-12-01/lidar-final-demo/docs/FLOW_LANES.md) |
| 도색 반사 차선 | `bash run_demo.sh demo-paint-lanes 0.6 follow` | 반사 강도로 차선 도색을 찾아 차로 가운데 주행 · [설명](3-최종/2026-12-01/lidar-final-demo/docs/PAINT_LANES.md) |

- 트럭 가림 시험 코드도 [truck-team/](3-최종/2026-12-01/lidar-final-demo/truck-team/)에 들어 있어 같은 폴더에서 `truck-manual` 등을 실행할 수 있습니다.
- 환경 준비: [TEAM_UBUNTU_SETUP.md](3-최종/2026-12-01/lidar-final-demo/docs/TEAM_UBUNTU_SETUP.md)

### 트럭 가림 시험 목록

맞은편 트럭 가림·혼합 교통 시험 ①~⑬입니다. 팀 PC 프로젝트(`team-final/autonomous-driving-sim`)에 zip을 번호 순서대로 덮어쓰는 방식입니다. 명령은 [USAGE.md](3-최종/2026-11-27/USAGE.md)에 있습니다.

| 번호 | 날짜 | 폴더 · 묶음 | 내용 |
|---|---|---|---|
| ① | 11월 24일 | [truck-1-occlusion](3-최종/2026-11-24/truck-1-occlusion/README.md) | 맞은편 트럭 가림 + 60~100 km/h 오토바이 자동 반복, 성공 영역 지도 |
| ② | 11월 24일 | [truck-2-camera](3-최종/2026-11-24/truck-2-camera/README.md) | 관전 카메라를 교차로가 보이게 |
| ③ | 11월 24일 | [truck-3-overtake-traffic](3-최종/2026-11-24/truck-3-overtake-traffic/README.md) | 오토바이가 트럭 추월, 배경 차 추가 |
| ④ | 11월 25일 | [truck-4-mixed-traffic](3-최종/2026-11-25/truck-4-mixed-traffic/README.md) | 오토바이 유형 무작위, 차량 8~10대, 신호 순서, 양보 위반 채점 |
| ⑤ | 11월 26일 | [truck-5-follow-camera](3-최종/2026-11-26/truck-5-follow-camera/README.md) | 차량 시점 카메라, 신호 표시 끔 |
| ⑥ | 11월 27일 | [truck-6-AC-moto](3-최종/2026-11-27/truck-6-AC-moto/README.md) | 오토바이 상황 A(좌회전 중 칼치기)·C(양보해 선 트럭 옆으로 튀어나옴) |
| ⑦ | 11월 27일 | [truck-7-AC-timing-courtesy](3-최종/2026-11-27/truck-7-AC-timing-courtesy/README.md) | A·C 타이밍을 실제 좌회전 시작에 맞춤, 맞은편 차 양보 |
| ⑧ | 11월 27일 | [truck-8-AC-centerline](3-최종/2026-11-27/truck-8-AC-centerline/README.md) | A: 맞은편 전부 정지·오토바이 ②에 옆 / C: 중앙선 순간에 정지선 |
| ⑨ | 11월 27일 | [truck-9-manual-moto](3-최종/2026-11-27/truck-9-manual-moto/README.md) | 오토바이 방향키 수동 조작(최고 80 km/h), 교차로 차량 4대 |
| ⑩ | 11월 27일 | [truck-10-manual-tune](3-최종/2026-11-27/truck-10-manual-tune/README.md) | A 출발 우리 차 뒤 15 m, C 우리 차 표시등 |
| ⑪ | 11월 27일 | [truck-11-manual-practice](3-최종/2026-11-27/truck-11-manual-practice/README.md) | A 출발 25 m, 표시등 작게, 같은 시드 반복 연습 |
| ⑫ | 11월 27일 | [truck-12-space-start](3-최종/2026-11-27/truck-12-space-start/README.md) | Space 출발 방식: 누른 순간 한 번 계획, 50~80 km/h |
| ⑬ | 11월 27일 | [truck-13-C-moto-height](3-최종/2026-11-27/truck-13-C-moto-height/README.md) | C 오토바이가 내리막 북쪽 도로 땅속에 묻히던 문제 고침 |

각 폴더에 `README.md`(바뀐 점·검증 상태), `files/`(바뀐 파일), `.zip`(전달 묶음)이 있습니다.

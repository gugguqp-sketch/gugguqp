# 멜론머스크 CARLA 자율주행 시뮬레이션 — 전체 자료 (날짜별)

충북대 멜론머스크 팀의 CARLA 0.9.15 자율주행 시뮬레이션 프로젝트 자료입니다.

**두 가지 핵심 상황**
1. 교차로 좌회전 중 뒤에서 추월하는 오토바이
2. 정차 차량 뒤에서 튀어나오는 어린이

**문서**
- 단계별(초기 → 중간 → 최종) 목차: [CODE.md](../CODE.md) 코드 · [RUN_LOGS.md](../RUN_LOGS.md) 실행 기록 · [ISSUES.md](../ISSUES.md) 이슈
- [개발 과정과 반복 시험](../docs/DEVELOPMENT_HISTORY.md)
- [CHANGELOG.md](../CHANGELOG.md): 날짜별 개선사항
- [ISSUES.md](../ISSUES.md): 단계·날짜별 이슈와 해결 상태

## 2026-12-01 최종발표 자료

- [시연 실행본, 성능 기록, 발표 PPT](2026-12-01/lidar-final-demo/README.md)
- [맞은편 트럭 뒤 오토바이 + 보행자 직접 조작 v4](2026-12-01/lidar-final-demo/docs/CROSS_TRUCK_DEMO.md) · `bash run_demo.sh demo-cross-truck` · ⚠ 고칠 점: LiDAR가 오토바이를 점군으로 인식하지 못함 · [실제 CARLA 기록](2026-12-01/lidar-final-demo/evidence/demo-cross-truck-20261201/README.md)

## 2026-11-28 실행본

- [용암 교차로 LiDAR 눈 필터 시연](2026-11-28/lidar-snow-demo/README.md) · 주행 중 필터 전환, 필터 전후 점군, 오토바이 출발 기록

## 2026-11-27 실행본

- [용암 교차로 LiDAR 시연](2026-11-27/lidar-live-demo/README.md) · 수동 보행자, 혼잡 교차로, 예정 경로와 위험 후보 표시, 선별 검증 자료
- [오토바이 Space 출발](2026-11-27/truck-12-space-start/README.md) · 팀원 트럭 가림·혼합 교통 실행 안내

## 최신 코드 바로 가기 (2026-11-11)

| 폴더 | 내용 | 대표 실행 |
|---|---|---|
| [2026-11-11/code_team-final](2026-11-11/code_team-final) | 팀원 최신본 + 무단횡단·카메라 차선 유지 | `bash run_demo.sh signal-fast-cross-camera` |
| [2026-11-11/code_v29-main](2026-11-11/code_v29-main) | 우리 v29 + 키보드 오토바이 등 | `.venv-carla/bin/python -B scripts/yongam_manual_m_trial.py --config configs/yongam/complete-signal-v29-flow-west-fast.json --crash-only --random-child` |

- 두 폴더 모두 CARLA 0.9.15(`~/carla`)와 파이썬 환경(`.venv-carla`)이 따로 필요합니다.
- 실행 결과 폴더(`results/`)는 크기 때문에 올리지 않았습니다.

- 최종발표 PPT는 [12월 1일 자료](2026-12-01/lidar-final-demo/README.md)에 있습니다. 초기 T자 계획 초안 PPT 2개는 이전 코드 전달 묶음에 있습니다.

## 날짜별 파일

날짜는 파일을 만든(전달한) 날입니다. `.zip` 은 그날 팀원에게 전달한 바뀐 파일 묶음입니다.

### 2026-10-04

- 이날 자료는 계획 발표 PPT 뿐이라 이 저장소에는 없습니다(PPT 제외).

### 2026-10-07

- [melon-musk-github-setup.zip](2026-10-07/melon-musk-github-setup.zip) · 0.0 MB · GitHub 이슈 양식·.gitignore

### 2026-10-30

- [melon_map](2026-10-30/melon_map)/ · 0.5 MB
- [melon_map.zip](2026-10-30/melon_map.zip) · 0.4 MB · 멜론 맵 초안
- [melon_map_topview.png](2026-10-30/melon_map_topview.png) · 0.4 MB · 맵 위에서 본 그림
- [yongam_carla](2026-10-30/yongam_carla)/ · 0.8 MB · 용암 CARLA 맵
- [yongam_map](2026-10-30/yongam_map)/ · 1.1 MB · 용암 맵 초안

### 2026-10-31

- [hud_preview_mock.jpg](2026-10-31/hud_preview_mock.jpg) · 0.1 MB · HUD 화면 시안
- [run_scenario.py](2026-10-31/run_scenario.py) · 0.1 MB · 시나리오 실행 스크립트(초기)

### 2026-11-02

- [m_choreography.png](2026-11-02/m_choreography.png) · 0.0 MB · 오토바이 M 동선 그림

### 2026-11-04

- [autoware_map_check.png](2026-11-04/autoware_map_check.png) · 0.7 MB · Autoware 맵 확인
- [carla-team-2026-11-04-random-cutin-v2.zip](2026-11-04/carla-team-2026-11-04-random-cutin-v2.zip) · 3.9 MB · 무작위 끼어들기 v2
- [carla-team-2026-11-04-random-cutin-v3.zip](2026-11-04/carla-team-2026-11-04-random-cutin-v3.zip) · 3.9 MB · 무작위 끼어들기 v3
- [carla-team-2026-11-04-random-cutin.zip](2026-11-04/carla-team-2026-11-04-random-cutin.zip) · 3.9 MB · 팀 공유: 무작위 끼어들기
- [yongam_carla_map.zip](2026-11-04/yongam_carla_map.zip) · 2.6 MB · 용암 CARLA 맵 묶음
- [yongam_carla_map_ver1.zip](2026-11-04/yongam_carla_map_ver1.zip) · 2.6 MB · 용암 CARLA 맵 ver1

### 2026-11-05

- [carla-team-2026-11-05-lidar-view-v5.zip](2026-11-05/carla-team-2026-11-05-lidar-view-v5.zip) · 3.9 MB · LiDAR 표시 v5
- [carla-team-2026-11-05-turning-cutin-v4.zip](2026-11-05/carla-team-2026-11-05-turning-cutin-v4.zip) · 3.9 MB · 회전 중 끼어들기 v4
- [lidar_judgment_preview.png](2026-11-05/lidar_judgment_preview.png) · 0.3 MB · LiDAR 판단 화면 미리보기
- [town01_autoware.zip](2026-11-05/town01_autoware.zip) · 0.0 MB · Town01 Autoware 시험

### 2026-11-06

- [yongam_autoware_fix1.zip](2026-11-06/yongam_autoware_fix1.zip) · 0.0 MB · Autoware 연동 수정 1
- [yongam_autoware_fix2.zip](2026-11-06/yongam_autoware_fix2.zip) · 0.4 MB · Autoware 연동 수정 2
- [yongam_team_autoware.zip](2026-11-06/yongam_team_autoware.zip) · 1.6 MB · 팀 Autoware 연동 묶음
- [yongam_team_autoware_map_check.png](2026-11-06/yongam_team_autoware_map_check.png) · 0.2 MB · Autoware 맵 확인

### 2026-11-07

- [engage_fix](2026-11-07/engage_fix)/ · 0.0 MB · Autoware engage 수정
- [engage_fix2](2026-11-07/engage_fix2)/ · 0.0 MB · Autoware engage 수정 2
- [team_v29_randomM.zip](2026-11-07/team_v29_randomM.zip) · 0.1 MB · v29 + 오토바이 무작위 끼어들기
- [yongam_autoware_fix3.zip](2026-11-07/yongam_autoware_fix3.zip) · 0.3 MB · Autoware 연동 수정 3
- [yongam_autoware_fix4.zip](2026-11-07/yongam_autoware_fix4.zip) · 0.4 MB · Autoware 연동 수정 4

### 2026-11-09

- [team_v29_flow_emergency.zip](2026-11-09/team_v29_flow_emergency.zip) · 0.2 MB · 속도별 급정거 거리
- [team_v29_flow_fix1.zip](2026-11-09/team_v29_flow_fix1.zip) · 0.1 MB · flow 수정 1
- [team_v29_flow_fix2.zip](2026-11-09/team_v29_flow_fix2.zip) · 0.1 MB · flow 수정 2
- [team_v29_flow_turn.zip](2026-11-09/team_v29_flow_turn.zip) · 0.1 MB · 실제 자율차형 교차로 판단(flow)
- [team_v29_quick_entry.zip](2026-11-09/team_v29_quick_entry.zip) · 0.1 MB · 맞은편 직진 차 통과 즉시 출발
- [team_v29_randomM_fix1.zip](2026-11-09/team_v29_randomM_fix1.zip) · 0.1 MB · 무작위 M 출발 계획 수정
- [team_v29_upgrade_20261109.zip](2026-11-09/team_v29_upgrade_20261109.zip) · 0.1 MB · LiDAR 모니터 보강

### 2026-11-10

- [team_fast_cross_walker.zip](2026-11-10/team_fast_cross_walker.zip) · 0.2 MB · 무단횡단(반대편 보도까지)
- [team_fast_cross_walker_v2.zip](2026-11-10/team_fast_cross_walker_v2.zip) · 0.2 MB · 무단횡단 + 차 앞 멈칫
- [team_fast_cross_walker_v3.zip](2026-11-10/team_fast_cross_walker_v3.zip) · 0.2 MB · 무단횡단 + 멈칫하며 차 쳐다보기
- [team_v29_crash_only.zip](2026-11-10/team_v29_crash_only.zip) · 0.2 MB · 충돌만 실패 옵션
- [team_v29_driver_motorcycle.zip](2026-11-10/team_v29_driver_motorcycle.zip) · 0.2 MB · 사람 운전자 모델 오토바이
- [team_v29_manual_motorcycle.zip](2026-11-10/team_v29_manual_motorcycle.zip) · 0.2 MB · 키보드 직접 운전 오토바이
- [team_v29_random_child.zip](2026-11-10/team_v29_random_child.zip) · 0.2 MB · 무작위 어린이 출현
- [팀_v29_현재_변경_정리.md](2026-11-10/팀_v29_현재_변경_정리.md) · 0.0 MB

### 2026-11-11

- [camera_lane_viewer_example.png](2026-11-11/camera_lane_viewer_example.png) · 0.1 MB · 확인 화면 예시(가상 영상)
- [code_team-final](2026-11-11/code_team-final)/ · 13.7 MB · **최신 코드: 팀원 최신본** + 무단횡단·카메라 차선 유지·실시간 창
- [code_v29-main](2026-11-11/code_v29-main)/ · 7.2 MB · **최신 코드: 우리 v29 폴더** (키보드 오토바이·운전자 모델·충돌만 실패·무작위 어린이 + 팀원 최적화·서쪽 도로 속도)
- [team_fast_cross_camera.zip](2026-11-11/team_fast_cross_camera.zip) · 0.2 MB · 카메라 차선 유지
- [team_fast_cross_camera_v2.zip](2026-11-11/team_fast_cross_camera_v2.zip) · 0.2 MB · + 확인 화면(다시 보기)
- [team_fast_cross_camera_v3.zip](2026-11-11/team_fast_cross_camera_v3.zip) · 0.2 MB · + 실시간 확인 창
- [team_fast_cross_camera_v4.zip](2026-11-11/team_fast_cross_camera_v4.zip) · 0.2 MB · 차선 색 기준 수정
- [team_fast_cross_camera_v5.zip](2026-11-11/team_fast_cross_camera_v5.zip) · 0.2 MB · 차선 인식 표시 처음부터
- [team_v29_west_fast.zip](2026-11-11/team_v29_west_fast.zip) · 0.2 MB · v29: 교차로 렉·서쪽 도로 속도·어린이 최신값

### 2026-11-24

- [① 맞은편 트럭 가림 + 빠른 오토바이 자동 반복 시험(첫 버전)](2026-11-24/truck-1-occlusion/README.md) · [truck-occlusion-20261124.zip](2026-11-24/truck-1-occlusion/truck-occlusion-20261124.zip) 0.1 MB · 트럭 가림 + 60~100 km/h 오토바이, 성공 영역 지도, 가림 확인 판단
- [② 관전 카메라 위치 수정](2026-11-24/truck-2-camera/README.md) · [truck-camera-fix.zip](2026-11-24/truck-2-camera/truck-camera-fix.zip) 0.0 MB · 관전 카메라를 교차로가 보이게
- [③ 오토바이가 트럭을 추월 + 교차로 다른 차량 추가](2026-11-24/truck-3-overtake-traffic/README.md) · [truck-overtake-traffic.zip](2026-11-24/truck-3-overtake-traffic/truck-overtake-traffic.zip) 0.1 MB · 오토바이가 트럭 추월, 배경 차 추가

### 2026-11-25

- [④ 교차로 혼합 교통: 오토바이 유형 무작위 + 차량 8~10대 + 신호 순서](2026-11-25/truck-4-mixed-traffic/README.md) · [truck-mixed-traffic.zip](2026-11-25/truck-4-mixed-traffic/truck-mixed-traffic.zip) 0.1 MB · 오토바이 유형 무작위, 차량 8~10대, 신호 순서, 양보 위반 채점

### 2026-11-26

- [⑤ 차량 시점 카메라 + 신호 표시 끔](2026-11-26/truck-5-follow-camera/README.md) · [truck-follow-camera.zip](2026-11-26/truck-5-follow-camera/truck-follow-camera.zip) 0.1 MB · 차량 시점 카메라, 신호 표시 끔

### 2026-11-27

- [⑥ 오토바이 상황 A(좌회전 중 칼치기)·C(양보해 서 있는 트럭 옆으로 튀어나옴)](2026-11-27/truck-6-AC-moto/README.md) · [truck-AC-moto.zip](2026-11-27/truck-6-AC-moto/truck-AC-moto.zip) 0.1 MB · 오토바이 A(칼치기)·C(트럭 양보 옆) 무작위, 우리 차 움직임에 맞춰 등장, 양보 수락 판단
- [⑦ A·C 타이밍 다시 맞춤 + 맞은편 차 양보 + 교차로 안 오인 급정거 대응](2026-11-27/truck-7-AC-timing-courtesy/README.md) · [truck-AC-fix.zip](2026-11-27/truck-7-AC-timing-courtesy/truck-AC-fix.zip) 0.1 MB · A·C 타이밍을 실제 좌회전 시작에 맞춤, 맞은편 차 양보(우리가 교차로 안일 때), 교차로 안 오인 급정거 대응
- [⑧ A 맞은편 전부 정지·오토바이 ② 에 옆 / C 중앙선 순간에 오토바이 정지선](2026-11-27/truck-8-AC-centerline/README.md) · [truck-AC-v8.zip](2026-11-27/truck-8-AC-centerline/truck-AC-v8.zip) 0.1 MB · A: 서쪽 도로 진입까지 맞은편 전부 정지·오토바이 ② 에 옆, C: 중앙선 순간에 오토바이 정지선, 추적 문 비교
  - ⚠ 다음에 고칠 점 2가지(A 오토바이 경로, C 오토바이 출발 시점): README 맨 위 참고
- [⑨ 오토바이 수동 조작 + 교차로 차량 4대](2026-11-27/truck-9-manual-moto/README.md) · [truck-manual-moto.zip](2026-11-27/truck-9-manual-moto/truck-manual-moto.zip) 0.2 MB · 오토바이 수동 조작(방향키, 최고 80 km/h), 판정 순간 50 km/h 기준 유효/속도 미달, 불성립 미기록, 교차로 차량 4대
- [⑩ 수동 조작 다듬기(A 출발 15 m, C 우리 차 표시등)](2026-11-27/truck-10-manual-tune/README.md) · [truck-manual-tune.zip](2026-11-27/truck-10-manual-tune/truck-manual-tune.zip) 0.1 MB · 수동 조작 다듬기: A 출발 우리 차 뒤 15 m, C 화면 높임 + 우리 차 표시등
- [⑪ A 출발 25 m · 표시등 작게 · 같은 시드 반복 연습](2026-11-27/truck-11-manual-practice/README.md) · [truck-manual-practice.zip](2026-11-27/truck-11-manual-practice/truck-manual-practice.zip) 0.1 MB · A 출발 우리 차 뒤 25 m, C 표시등 작게, 같은 시드 반복 연습 안내
- [⑫ 스페이스 출발 방식(사람은 출발 순간만)](2026-11-27/truck-12-space-start/README.md) · [truck-space-start.zip](2026-11-27/truck-12-space-start/truck-space-start.zip) 0.1 MB · 스페이스 출발 방식: 누른 순간 한 번 계획 → 정해진 길·속도(50~80 km/h), A ② 순간 옆 0.5~1.0 m, C 중앙선 0~1 초 전 정지선
- [⑬ C 오토바이 땅속 문제 고침(길 높이)](2026-11-27/truck-13-C-moto-height/README.md) · [truck-C-moto-height.zip](2026-11-27/truck-13-C-moto-height/truck-C-moto-height.zip) 0.1 MB · C 오토바이가 안 보이던 문제 고침: 내려가는 북쪽 도로에서 땅속에 묻혀 있었음
  - 📘 [사용 방법·명령어](2026-11-27/USAGE.md) · ⚠ 다음에 고칠 점: 우리 자율차가 출발 전에 꿍실꿍실 되는 이유 파악·고치기

### 2026-11-30

- [⑬ 실제 CARLA 실행 기록: 스페이스 출발 오토바이 16판](2026-11-30/truck-13-real-runs/README.md) · A 9판·C 7판, 유효 16·충돌 3(`current`, 시드 7) · ⚠ 출발 뒤 멈칫멈칫 원인 찾음(추적 범위 끝 고정물을 다가오는 물체로 오인해 급정거 반복)

### 2026-12-01

- [lidar-final-demo](2026-12-01/lidar-final-demo/README.md) · 최종 시연 실행본, 검증 기록, 발표 PPT
- [맞은편 트럭 뒤 오토바이 + 보행자 직접 조작 v4](2026-12-01/lidar-final-demo/docs/CROSS_TRUCK_DEMO.md) · 위 폴더에 추가. `demo-cross-truck`: Space로 시작(횡단은 선택), 우리 차 중앙선 진입에 맞춰 오토바이 출발, 이 시연만 LiDAR 64채널 · 보완: F3 ●●●, F4 ●●●, P2 ●●○, F7 ●●○, F5 ●○○
  - ⚠ 다음에 고칠 점: **LiDAR가 오토바이를 점군으로 인식하지 못함**(v3 실제 기록: 약 10 m 앞에서야 첫 관측, 위험 판단·제동 없음, 최소 0.18 m) · [원인 분석](2026-12-01/lidar-final-demo/docs/CROSS_TRUCK_DEMO.md#고칠-점)

## 참고

- 비공개 저장소용입니다. 발표 자료에 기사 화면 캡처, 논문 그림(출처 표기)이 들어 있습니다.
- 문서 담당 · 나재민(멜론머스크)

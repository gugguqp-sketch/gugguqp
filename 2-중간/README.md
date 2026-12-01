# 2-중간 (10월 8일 ~ 11월 12일)

교수 피드백 반영(실제 LiDAR 판단), 용암동 맵, 전체 구간 연결, 11/5 중간발표 준비본, v29·flow, 사람이 모는 오토바이, 무단횡단, 카메라 차선, 11/12 발표 시연까지입니다.

- 이 단계 목차: [코드](../CODE.md#중간) · [실행 기록](../RUN_LOGS.md#중간) · [이슈](../ISSUES.md#중간)
- 다른 단계: [1-초기](../1-초기/README.md) · [2-중간](../2-중간/README.md) · [3-최종](../3-최종/README.md) · [첫 화면](../README.md)

## 대표 실행본

| 폴더 | 내용 | 대표 실행 |
|---|---|---|
| [2026-11-05/simulation](2026-11-05/simulation/README.md) | 11/5 중간발표 준비본 (주행 v20 · 배경 v13) | `bash run_demo.sh signal` |
| [2026-11-11/code_team-final](2026-11-11/code_team-final) | 팀원 최신본 + 무단횡단·카메라 차선 유지 | `bash run_demo.sh signal-fast-cross-camera` |
| [2026-11-11/code_v29-main](2026-11-11/code_v29-main) | 우리 v29 + 키보드 오토바이 등 | `.venv-carla/bin/python -B scripts/yongam_manual_m_trial.py --config configs/yongam/complete-signal-v29-flow-west-fast.json --crash-only --random-child` |
| [2026-11-12/demo-20261112](2026-11-12/demo-20261112/) · [설명](2026-11-12/DEMO_20261112.md) | 11/12 발표 시연본: 팀원 최신본(fast-v10) + 어린이 무단횡단 + 카메라 차선 유지 | `bash run_demo.sh signal-fast-cross` |

- 모든 실행본은 CARLA 0.9.15(`~/carla`)와 파이썬 환경(`.venv-carla`)이 따로 필요합니다.
- 실행 결과 폴더(`results/`)는 크기 때문에 올리지 않았습니다.

## 날짜별 파일

날짜는 파일을 만든(전달한) 날입니다. `.zip`은 그날 팀원에게 전달한 바뀐 파일 묶음입니다. 크기는 처음 올릴 때 기준입니다.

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
- [simulation](2026-11-05/simulation/README.md)/ · **중간발표 준비본**(주행 v20 · 배경 v13) · 예전에는 저장소 맨 위 `simulation/`에 있었습니다. 9월부터의 날짜별 작업 기록([docs/history](2026-11-05/simulation/docs/history/README.md))과 발표 영상·그래프([presentation/2026-11-05](2026-11-05/simulation/presentation/2026-11-05/README.md))도 들어 있습니다.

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

### 2026-11-12

- [demo-20261112](2026-11-12/demo-20261112/)/ · **발표 시연본** · 예전에는 저장소 맨 위에 있었습니다.
- [demo-20261112.zip](2026-11-12/demo-20261112.zip) · 2.0 MB · 위 폴더를 받기 쉽게 묶은 것
- [DEMO_20261112.md](2026-11-12/DEMO_20261112.md) · 받는 법, 실행 명령, 실제 CARLA 확인 결과

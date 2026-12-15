# 3-최종 (11월 12일 이후)

구간 검증, 맞은편 트럭 가림 시험 ①~⑬, LiDAR 시연 화면, 합성 눈 필터, 최종발표(12/1)와 그 뒤 보완입니다.

- 이 단계 목차: [코드](../CODE.md#최종) · [실행 기록](../RUN_LOGS.md#최종) · [이슈](../ISSUES.md#최종)
- 다른 단계: [1-초기](../1-초기/README.md) · [2-중간](../2-중간/README.md) · [3-최종](../3-최종/README.md) · [첫 화면](../README.md)
- 새 자료는 이 폴더 아래 날짜 폴더(`3-최종/2026-12-02/` 같은 이름)에 올립니다.

## 대표 실행본

**2026-12-15 주차층 LiDAR 기반 후진주차**

- [실행·검증 기록](2026-12-15/README.md) · 빈 공간 탐색, 회전 반경 선택, 수동 조작 및 자동 입력 통합주행
- [통합 장면: 우리 뒤 추월 오토바이 + 맞은편 트럭 + 지하 주차](2026-12-15_통합장면/README.md) · `REAR_BIKE=1` 옵션. Space 약 2초에 출발하면 지하 주차까지 완료, 좌회전 중 출발하면 근접 중단(각 1회)
- [정차 밴 옆 보행자 통과 후 재출발](2026-12-15_통합장면/검증/보행자_통과후_재출발/README.md) · 수동 입력 재현과 네 가지 변형을 CARLA에서 검증
- [좌회전 중 우리 뒤 추월 오토바이 검증](2026-12-15_좌회전중추월/README.md) · CARLA 21회 + 64채널 7회. 출발 4.0~5.5초는 모두 근접 중단, 자율차 반응 없음. 원인은 추적 ID가 매 스캔 바뀌어 속도가 확정되지 않는 것

**2026-12-12 용암 교차로부터 지하 후진 주차까지**

- [최신 실행·통합 모니터·검증 기록](2026-12-12/README.md) · 마트 신호 추정, 자동 차단봉, 지하 후진 주차 및 저장 기록 재생

**2026-12-10 LiDAR 발표 시연 보완**

- [실행·PPT·검증 자료](2026-12-10/README.md) · 가림 감속, 오토바이 통과 뒤 좌회전 속도 회복, 접근·위험 표시, 경로 미관측 그래프

**2026-12-06 LiDAR 최종 시연과 발표 자료**

- [실행·PPT·검증 자료](2026-12-06/README.md) · 눈 필터와 차선 통합 표시, 트럭 가림 접근 속도, 재출발, 정차 밴 박스 보정과 실제 CARLA 회차 기록

**2026-12-05 LiDAR 통합 시연과 발표 자료**

- [시연·발표 자료](2026-12-05/README.md) · 트럭 뒤 오토바이 Space 출발, 수동 보행자, 차량 박스 보정, 눈 필터 가속, 공간 관측 재생 및 22회 개발 기록

**2026-12-04 서쪽 도로 밴 앞 보행자 + 오토바이**

- [시연본](2026-12-04/lidar-demo/README.md) · `demo-rear-bike`(A: 우리 뒤 추월 오토바이, 최고 72 km/h) · `demo-cross-truck`(B: 트럭 뒤 오토바이) · 보행자는 밴 뒤 LiDAR 사각지대에서 사람이 조종, 오토바이는 Space 순간 출발, 눈 필터 hybrid · [설명](2026-12-04/lidar-demo/docs/WEST_WALKER_BIKE_DEMO.md)
  - 수정해야 할 사항: A 상황 — 오토바이가 빨라서 위험으로 인식을 안 함 + 교차로에 차량 추가 + 서쪽 도로 갓길 주차 차량 늘리기 + 오토바이 출발 시간 제한 해제(지금은 Enter 뒤 약 3초 안, 우리 차가 좌회전 시작 전에만 Space를 받음) · B 상황 — 프레임 드랍 해결
  - ❌ 이슈: A에서 오토바이가 빨라서 위험 판단 인식을 못함

**2026-12-02 차선 인식 시연**

- [차량·볼라드 박스 보정 시연본](2026-12-02/lidar-lane-demo/README.md) · CARLA와 브라우저 표시 보정, 재시연 결과

**2026-12-01 최종발표 자료**
- [시연 실행본, 성능 기록, 발표 PPT](2026-12-01/lidar-final-demo/README.md)
- [맞은편 트럭 뒤 오토바이 + 보행자 직접 조작 v4](2026-12-01/lidar-final-demo/docs/CROSS_TRUCK_DEMO.md) · `bash run_demo.sh demo-cross-truck` · ⚠ 고칠 점: LiDAR가 오토바이를 점군으로 인식하지 못함 · [실제 CARLA 기록](2026-12-01/lidar-final-demo/evidence/demo-cross-truck-20261201/README.md)
- [LiDAR 추적 강화: 가짜 이동 억제](2026-12-01/lidar-final-demo/docs/ROBUST_TRACKING.md) · 12/2 위 폴더에 추가, 선택 옵션 `ROBUST_TRACKING=1`(기본 동작 그대로)

**2026-11-28 실행본**
- [용암 교차로 LiDAR 눈 필터 시연](2026-11-28/lidar-snow-demo/README.md) · 주행 중 필터 전환, 필터 전후 점군, 오토바이 출발 기록

**2026-11-27 실행본**
- [용암 교차로 LiDAR 시연](2026-11-27/lidar-live-demo/README.md) · 수동 보행자, 혼잡 교차로, 예정 경로와 위험 후보 표시, 선별 검증 자료
- [오토바이 Space 출발](2026-11-27/truck-12-space-start/README.md) · 팀원 트럭 가림·혼합 교통 실행 안내

## 날짜별 파일

날짜는 파일을 만든(전달한) 날입니다. `.zip`은 그날 팀원에게 전달한 바뀐 파일 묶음입니다. 크기는 처음 올릴 때 기준입니다.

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

### 2026-11-28

- [lidar-snow-demo](2026-11-28/lidar-snow-demo/README.md) · 용암 교차로 LiDAR 눈 필터 시연: 주행 중 필터 전환, 필터 전후 점군, 오토바이 출발 기록

### 2026-11-30

- [⑬ 실제 CARLA 실행 기록: 스페이스 출발 오토바이 16판](2026-11-30/truck-13-real-runs/README.md) · A 9판·C 7판, 유효 16·충돌 3(`current`, 시드 7) · ⚠ 출발 뒤 멈칫멈칫 원인 찾음(추적 범위 끝 고정물을 다가오는 물체로 오인해 급정거 반복)

### 2026-12-01

- [lidar-final-demo](2026-12-01/lidar-final-demo/README.md) · 최종 시연 실행본, 검증 기록, 발표 PPT
- [맞은편 트럭 뒤 오토바이 + 보행자 직접 조작 v4](2026-12-01/lidar-final-demo/docs/CROSS_TRUCK_DEMO.md) · 위 폴더에 추가. `demo-cross-truck`: Space로 시작(횡단은 선택), 우리 차 중앙선 진입에 맞춰 오토바이 출발, 이 시연만 LiDAR 64채널 · 보완: F3 ●●●, F4 ●●●, P2 ●●○, F7 ●●○, F5 ●○○
  - ⚠ 다음에 고칠 점: **LiDAR가 오토바이를 점군으로 인식하지 못함**(v3 실제 기록: 약 10 m 앞에서야 첫 관측, 위험 판단·제동 없음, 최소 0.18 m) · [원인 분석](2026-12-01/lidar-final-demo/docs/CROSS_TRUCK_DEMO.md#고칠-점)
- [LiDAR 추적 강화: 가짜 이동 억제](2026-12-01/lidar-final-demo/docs/ROBUST_TRACKING.md) · 12/2 위 폴더에 추가. 정지물(벽면·작은 조각)에 붙던 가짜 속도만 0으로, 같은 기록 재생에서 가짜 이동 보고 61% → 7.4%. 실제 주행 개선 효과는 아직 확인하지 못함

### 2026-12-04

- [lidar-demo](2026-12-04/lidar-demo/README.md) · 12월 2일 시연본 + 팀원 운전자 시점 화면 바탕. 횡단보도 보행자 대신 서쪽 도로 갓길 정차 밴 앞 사각지대 보행자(보행자 창으로 직접 조종), 오토바이 Space 순간 출발, 새 명령 `demo-rear-bike`(최고 72 km/h), `demo-cross-truck`의 위에서 본 창·돌아보기 시점 삭제, 트럭은 밴 3 m 뒤에서 정지. 단위 시험 47개·가짜 CARLA 36판만 확인 · 보완: F3 ●●●, F4 ●●●, P2 ●●○, F1 ●●○
  - 수정해야 할 사항: A 상황 — 오토바이가 빨라서 위험으로 인식을 안 함 + 교차로에 차량 추가 + 서쪽 도로 갓길 주차 차량 늘리기 + 오토바이 출발 시간 제한 해제(지금은 Enter 뒤 약 3초 안, 우리 차가 좌회전 시작 전에만 Space를 받음) · B 상황 — 프레임 드랍 해결
  - ❌ 이슈: A에서 오토바이가 빨라서 위험 판단 인식을 못함

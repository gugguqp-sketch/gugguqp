# CARLA 용암 모티브 자율주행 시뮬레이션

일반 LiDAR 관측으로 교차로 혼합 교통과 정차 차량 뒤 보행자 돌발 진입에 대응하는 대학 수업용 Python/CARLA 프로젝트다. 관측 후보와 자기 예정 경로로 감속·정지·재출발을 제어하고, T자 우회전·내리막·갓길 주차까지 이어간다. 브라우저는 측정·판단·평가를 보여주는 표시 도구다.

**2026-11-05 로컬 기본: 주행 v29 / 배경 v14 / CARLA 0.9.15.** 중앙 교차로 깊이27.2→21.2m 축소, 출발 화면 밖에서 접근하는 오토바이의 고속 추월·정상 북쪽 차로 복귀·직진 연장을 반영했다. `results/compact-surprise-20261105-12`:126.13초, 오류·충돌0, 정지선·신호·주차 포함 전체 검사 통과. 오토바이 실측 최고71.95km/h, 회귀137개 통과. 아직 원격에 게시하지 않았다.

**발표·고정 비교의 보존 기준은 v20 / 배경v13 / GitHub854216a다.** 녹화 동반 주행 `results/team-signal-20261104-234759-75364`는126.53초/전체검사 통과다. 고정 확인8회·거리 기준4회는 이 기준의 별도 실험이며 새v29 성능으로 합산하지 않는다. 이메일 ZIP과 기존 지도·설정은 당시 스냅샷으로 보존했다.

처음 실행하는 팀원은 [Ubuntu 설치·실행 안내](docs/TEAM_UBUNTU_SETUP.md)를 읽는다. 서버/API 0.9.15, Ubuntu22.04 x86_64, Python3.10이 확인 환경이다. CARLA 본체와 개인 가상환경은 소스 묶음에 포함하지 않는다.

## 빠른 실행

이미 전용 환경이 있는 PC:

```bash
bash run_demo.sh check
bash run_demo.sh check-server
```

서버가 꺼져 있다면 별도 터미널에서 CARLA 본체 경로를 지정해 실행한다.

```bash
export CARLA_ROOT="$HOME/carla-0.9.15"
bash run_demo.sh server
```

맵과 배경 준비가 필요한 경우에만 아래 명령을 실행한다. 다른 주행 시험과 동시에 준비하지 않는다.

```bash
bash run_demo.sh prepare-signal
```

브라우저 모니터 서버는 별도 터미널에서 실행하고 http://127.0.0.1:8765 를 연다. 이미 서버가 실행 중이면 중복 실행하지 않는다.

```bash
bash run_demo.sh monitor
```

CARLA와 브라우저를 나란히 놓고 브라우저에서 `실시간`을 누른 뒤 주행한다. 실행 후 출력되는 실제 결과 폴더를 검사 명령에 넣는다.

```bash
bash run_demo.sh signal
bash run_demo.sh verify-stopline results/실제결과폴더
```

중단은 실행 터미널의 Ctrl+C다. 객체·설정 정리가 확인되지 않으면 다음 시험을 시작하지 말고 `check-server`와 결과의 cleanup 기록을 확인한다. [안전 중단·라이선스 확인 범위](docs/SAFETY_AND_LICENSE_NOTES.md)를 참고한다.

## 중간발표 자료

- [랜덤 보행자 고정12회·공통 검사 선택 통합 결과(2026-11-07)](docs/RANDOM_PEDESTRIAN_FIXED_RESULTS_20261107.md): `signal-common`은 검증된 직선 범위에만 새 검사를 적용하는 실험 옵션이다. 기본 `signal`은 v29이며, 랜덤 단독 시험과 기존 혼합 교통 전체 시연을 구분한다.

- [발표 구성과 계획 대비 변경](docs/MIDTERM_PRESENTATION_PLAN.md)
- [실험 질문·통제 조건·평가 지표](docs/MIDTERM_EXPERIMENT_PROTOCOL.md)
- [고정 버전 확인·거리 기준 비교 결과](docs/MIDTERM_FROZEN_RESULTS_20261104.md)
- [개발 중 예비56회 결과와 실패](docs/MIDTERM_RESULTS_20261104.md)
- [모니터 화면 읽기](docs/MONITOR_GUIDE.md)
- [영상 녹화·PowerPoint 준비](docs/MIDTERM_VIDEO_GUIDE.md)
- [발표 질문 설명 초안](docs/MIDTERM_QA.md)
- [현재 상태와 다음 작업](docs/next-session.md)

고정 확인은 정상/보행자 비출현/가림 감속 제거/초기 대응 제거를 각2회 실행해8회 모두 완주·전체 명세 통과했다. 교차로 제어를 유지하고 보행자 판단만 바꾼 거리 기준4회는 장시간 대기로 중단됐다. 소수 반복의 지정 조건 비교이며 일반 도로 성공률이나 모든 거리 기준보다 우월하다는 뜻은 아니다. 개별 기능 제거에서도 완주와 전체 최소 보행자 간격이 비슷하므로 해당 기능의 우월성이 입증됐다고 주장하지 않는다.

## 구현과 제한

위험 판단 입력은 일반 LiDAR 후보, 자기 상태와 지도 경로다. 상대 객체의 실제 상태와 ID는 시험 관리·평가 계층에서 사용하고 위험 판단 입력과 구분한다. 신호는 지도/CARLA API로 판단하며 카메라 신호 인식이 아니다. 지도 위 자기 위치도 시뮬레이터 상태이며 LiDAR 위치 추정이 아니다.

물체 종류 분류, 빈 주차 자리 자동 탐색, 실제 차량 간 무선 통신은 구현 범위가 아니다. ROS2/Autoware/ScenarioRunner는 현재 실행에 필요하지 않다. 점 누락30%에서는 추적 손실·통과 확인 실패가 남아 있다. 확인되지 않은 관측을 임의 통과 허가로 바꾸거나 안전간격 기준을 완화하지 않았다.

화면 갱신5Hz, 시뮬레이션 제어30Hz, 녹화 파일30fps는 서로 다른 값이다. 저사양 PC의 실제 렌더 FPS를 보장하지 않는다. 팀원 PC의 실제 재현과 발표용 PowerPoint 재생은 각각 확인이 필요하다. 새 설치가 필요한 팀원은 위 설치 안내를 따르며 현재 PC에서 패키지를 자동 변경하지 않는다.

## 과거 기록

[날짜별 변경](CHANGELOG.md), [상세 개발 기록](docs/progress.md), [과거 실행 근거](evidence/README.md), [초기 계획](docs/archive/INITIAL_PROJECT_PLAN.md)을 보존한다. 과거 버전의 성공·실패 수치를 최신 설정의 결과와 섞지 않는다. 원본 루트에서 무차별 git add를 하지 않으며 원격 공유는 별도 작업으로 관리한다.

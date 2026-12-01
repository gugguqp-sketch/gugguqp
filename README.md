# CARLA 자율주행 팀 프로젝트

> [개발 과정과 반복 시험](docs/DEVELOPMENT_HISTORY.md) · 초기 양보 제어부터 보행자·오토바이와 눈 필터 검증까지의 기록

> **2026-12-01 최종발표 자료** · [최신 CARLA 시연 실행본과 검증 기록](by-date/2026-12-01/lidar-final-demo/README.md) · [발표 PPT](by-date/2026-12-01/lidar-final-demo/presentation/용암_LiDAR_최종발표_그래프통계수정본.pptx)

> **2026-11-30 트럭 가림 시험** · [팀 PC 실제 주행 16회와 충돌·반복 제동 분석](by-date/2026-11-30/truck-13-real-runs/README.md)

> **2026-11-28 실시간 눈 필터 시연** · [CARLA 실행, LiDAR 필터 켜기·끄기, 주행 비교 기록](by-date/2026-11-28/lidar-snow-demo/README.md)

> **2026-11-27 LiDAR 시연 실행본** · [수동 보행자, CARLA 경로와 위험 표시, 혼잡 교차로, 실측 결과](by-date/2026-11-27/lidar-live-demo/README.md)

> **2026-11-27 트럭 가림·혼합 교통 시험** · [오토바이 높이 보정 버전](by-date/2026-11-27/truck-13-C-moto-height/README.md) · [실행 방법](by-date/2026-11-27/USAGE.md) · [변경 이력](CHANGELOG.md)

> **2026-11-25 개발 업데이트** · [개발 단계, 수동 보행자 실행, 교차로 구간 검증](by-date/2026-11-25/README.md)

> **🎬 2026-11-12 발표 시연:** [DEMO_20261112.md](DEMO_20261112.md) · 코드 [demo-20261112/](demo-20261112/) · 받기 [demo-20261112.zip](demo-20261112.zip) · `bash run_demo.sh signal-fast-cross`
>
> **2026-11-11 추가:** 날짜별 전체 자료와 최신 코드는 [by-date/](by-date/README.md)에 있습니다.
> - 최신 코드: [팀원 최신본 + 무단횡단·카메라 차선 유지](by-date/2026-11-11/code_team-final), [우리 v29 + 키보드 오토바이 등](by-date/2026-11-11/code_v29-main)
> - [날짜별 개선사항(CHANGELOG)](CHANGELOG.md) · [날짜별 이슈(ISSUES)](ISSUES.md)
> - 아래 내용은 2026-11-05 중간발표 기준입니다.

**2026-11-05 중간발표 준비본**은 [simulation/](simulation/README.md)에 있습니다. 주행 v20, 배경 v13, CARLA 0.9.15, Python 3.10, Ubuntu 22.04 기준입니다.

## 지금까지 한 것

일반 LiDAR 관측을 이용해 교차로 맞은편 직진 차량과 추월 오토바이,정차 차량 뒤 보행자 돌발 진입에 대응하고 재출발합니다. 같은 차량으로 T자 우회전·내리막·갓길 주차까지 연결합니다. 브라우저에서 실제 후보·위험 판단·속도·제동·반응 시간표·지도·평가·저장 측정을 확인합니다.

최종 기본 주행126.53초/오류·충돌0/전체 검사 통과,코드 회귀132개 통과입니다. 고정 정상·비출현·단일 기능 제거8회는 모두 통과했고,보행자 거리 기준4회는 장시간 대기로 실패했습니다. 단일 기능 제거에서도 성공해 이번 조건에서 해당 기능의 우월성이 입증됐다고 주장하지 않습니다. 센서 점 누락30% 실패는 남아 있습니다.

## 먼저 볼 자료

- [실행·설치 안내](simulation/docs/TEAM_UBUNTU_SETUP.md)
- [발표 영상3개와 그래프](simulation/presentation/2026-11-05/README.md)
- [선별 원본과 재검사 방법](simulation/evidence/2026-11-05/README.md)
- [고정12회 결과와 한계](simulation/docs/MIDTERM_FROZEN_RESULTS_20261104.md)
- [발표 구성과 계획 변경](simulation/docs/MIDTERM_PRESENTATION_PLAN.md)
- [날짜별 개발 정리](simulation/docs/history/2026-11-05.md)
- [남은 작업과 재개 절차](simulation/docs/next-session.md)

## 실행

설명서대로 CARLA 서버와 Python환경을 준비한 뒤,simulation 폴더에서 실행합니다.

```bash
cd simulation
bash run_demo.sh check-server
bash run_demo.sh prepare-signal
```

별도 터미널에서 `bash run_demo.sh monitor` 실행 후 http://127.0.0.1:8765 를 열고,주행 터미널에서 `bash run_demo.sh signal`을 실행합니다. 결과는 `bash run_demo.sh verify-stopline results/실제결과폴더`로 검사합니다. 서버 재시작 후에는 맵/배경을 준비해야 합니다.

CARLA본체·가상환경·인증정보·대량 원본 기록은 포함하지 않습니다. 시나리오 객체는 설정된 규칙으로 움직이고,A는 일반 LiDAR 후보·자기 상태·지도 경로로 판단합니다. 물체 종류 분류·카메라AI·Radar·V2X·ROS2·Autoware는 현재 미사용입니다. 작은 지도는 시뮬레이터 자기 상태이며 LiDAR 위치 추정 성과가 아닙니다.

## 다음 할 일

PPT 구성·발표 PC 영상 재생·팀원 PC 재현과 실제 기여 확인이 우선입니다. 이후 점 누락30% 추적/대기 정책,더 구분력 있는 조건과 반복 수,연구 사례 대응·라이선스 검토를 보완합니다. Autoware는 중간발표 이후 별도 검토합니다.

루트 scripts/configs/evidence는 예전 공유본입니다. 최신 실행은 simulation/에서 시작하세요. 원격 이력은 강제로 덮어쓰지 않았습니다.

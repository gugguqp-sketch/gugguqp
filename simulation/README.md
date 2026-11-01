# CARLA 용암 모티브 자율주행 시뮬레이션

대학 수업용 Python/CARLA0.9.15 프로젝트다. 첫 좌회전 직전에서 출발해 교차로·오토바이 추월·차로 변경·가려진 어린이에 대응하고, 내리막을 지나 갓길에 전진 진입한 뒤 짧게 후진해 정렬한다.

**처음 받았다면 [팀원 Ubuntu 설치·실행 안내](docs/TEAM_UBUNTU_SETUP.md)부터 읽는다.**

- [날짜별 개발 요약](CHANGELOG.md)
- [날짜별 상세 기록](docs/history/README.md)
- [현재 시연 설명](docs/latest-demo.md)
- [GitHub 공유 방법](docs/GITHUB_SHARING.md)
- [실제 검증 근거](evidence/README.md)
- [다음 개발 인계](docs/next-session.md)

## 빠른 실행

Ubuntu22.04/Python3.10/CARLA 서버0.9.15가 검증 환경이다. 서버와 API 버전을 맞춘다. 이 저장소에 CARLA 본체나 개인 가상환경은 들어 있지 않다.

```bash
python3.10 -m venv .venv-carla
.venv-carla/bin/python -m pip install -r requirements.txt
bash run_demo.sh check
```

CARLA 본체의 `CarlaUE4.sh`가 있는 폴더를 지정한 뒤 터미널 A에서 서버를 켠다.

```bash
export CARLA_ROOT="$HOME/carla-0.9.15"
bash run_demo.sh server
```

터미널 B에서는 프로젝트 폴더로 이동한 뒤 순서대로 실행한다.

```bash
bash run_demo.sh check-server
bash run_demo.sh prepare
bash run_demo.sh demo
```

`prepare`는 진행 중인 시험이 없는 월드에 새 맵과 배경을 배치한다. 같은 월드가 유지된다면 매번 반복하지 않는다. `empty`는 어린이 비출현 비교, `intro`는 출발 구간 단독 재생이다.

## 현재 검증된 상태

| 조건 | 전체 시간 | 전체 판정 |
|---|---:|---|
| 어린이 출현 | 138.03초 | 통과 |
| 어린이 비출현 | 133.43초 | 통과 |

두 조건 모두 같은 A가 출발부터 주차까지 주행했고, 차량 간 충돌 없이 정지 유지·객체 정리·설정 복원까지 확인했다. 실제 후진은 약1m다. 출현 시험의 알려진 보행 경사로 지지접촉2건은 별도 기록했다.

현재 설정은 `configs/yongam/complete-v14.json`과 `complete-none-v14.json`, 맵/배경은 `maps/yongam-parking-v3/korean-shops-v13.json`이다. 대표 원본 시험의 사본은 `evidence/2026-11-01/`에 있다.

## 구현 범위

일반 라이다 측정→물체 후보/추적→위험 판단→속도/정지 결정→제어→기록으로 연결한다. A는 상대의 숨겨진 출발 시각이나 예정 경로를 읽지 않는다. 시나리오 객체 동작과 전체 실제 상태는 시험 관리·평가용으로 분리했다. Semantic ID는 가림 평가에만 사용한다.

교차로 진입 전에 인위적으로 정지하던 단계 연결을 제거했고, 카메라는 같은 추적 설정을 유지한다. M은 교차로 안에서 북쪽 정상 차로로 복귀한다. 내리막은 실제 높이차3m이며, 평행주차 공간은 지도에 지정했다. 빈 자리 자동 탐색·범용 차량/어린이 종류 분류·실제 무선 통신은 구현 범위가 아니다.

고정 조건의 성공이며 임의 도로의 일반 성공률은 아니다. 30Hz 제어와 항상30FPS를 혼동하지 않는다. 저사양 PC에서 프레임 지연이 남을 수 있다. ROS2/Autoware/ScenarioRunner는 현재 실행에 필요하지 않다.

과거 계획과 실패 결과는 삭제하지 않고 docs와 configs에 보존했다. [초기 계획 문서](docs/archive/INITIAL_PROJECT_PLAN.md)는 현재 구현 상태와 구별한다.

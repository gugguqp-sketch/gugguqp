# CARLA 용암 모티브 자율주행 시뮬레이션

대학 수업용 Python/CARLA0.9.15 프로젝트다. 첫 좌회전 직전에서 출발해 교차로·오토바이 추월·차로 변경·가려진 어린이에 대응하고, T자 신호 대기와 내리막을 지나 갓길에 전진 진입한 뒤 짧게 후진해 정렬한다.

**처음 받았다면 [팀원 Ubuntu 설치·실행 안내](docs/TEAM_UBUNTU_SETUP.md)부터 읽는다.**

- [날짜별 개발 요약](CHANGELOG.md)
- [날짜별 상세 기록](docs/history/README.md)
- [현재 시연 설명](docs/latest-demo.md)
- [내리막 전 T자 교차로 신호 시연](docs/T910_SIGNAL_DEMO.md)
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
bash run_demo.sh prepare-signal
bash run_demo.sh signal
```

`prepare-signal`은 최신 신호 맵과 배경을 배치하고 `signal`은 전체 시연을 재생한다. 결과 폴더를 확인한 뒤 `bash run_demo.sh verify-arrival results/결과폴더`로 검사한다. 이전11월1일 재생은 별도로 `prepare` → `demo`를 사용한다. 맵을 혼용하지 않는다.

## 현재 검증된 상태

최신11월2일 원래 PC 전체 시연은 **141.97초, 오류·충돌0, 전체 검사 통과**다. 북쪽 차량을 A가 움직일 때 관측한 뒤 정지했고, 오토바이·차로 변경·어린이·T자 신호·내리막·주차까지 같은 A로 이어졌다. 코드 회귀81개도 통과했다.

최신 설정은 `configs/yongam/complete-signal-v7.json`, 배경은 `maps/yongam-parking-v3/korean-shops-signal-v4.json`이다. 실제 기록은 `evidence/2026-11-02/`에 있다. [11월2일 변경·실패·검증 범위](docs/history/2026-11-02.md)를 참고한다.

11월1일 출현/비출현 기록은 과거 사본으로 보존한다. 최신 설정의 비출현 비교 및 팀원 PC 실제 실행은 아직 확인하지 않았다. 이전 v14의 주차 접근 점군 변수 오류는 수정했으며 과거 주차 접근 점군 판단을 최신 검증 근거로 쓰지 않는다.

## 구현 범위

일반 라이다 측정→물체 후보/추적→위험 판단→속도/정지 결정→제어→기록으로 연결한다. A는 상대의 숨겨진 출발 시각이나 예정 경로를 읽지 않는다. 시나리오 객체 동작과 전체 실제 상태는 시험 관리·평가용으로 분리했다. Semantic ID는 가림 평가에만 사용한다.

교차로 진입 전에 인위적으로 정지하던 단계 연결을 제거했고, 카메라는 같은 추적 설정을 유지한다. M은 교차로 안에서 북쪽 정상 차로로 복귀한다. 내리막은 실제 높이차3m이며, 평행주차 공간은 지도에 지정했다. 신호는 실제 CARLA 신호 API와 지도 정지선으로 판단하며 카메라 인식이 아니다. 빈 자리 자동 탐색·범용 차량/어린이 종류 분류·실제 무선 통신은 구현 범위가 아니다.

고정 조건의 성공이며 임의 도로의 일반 성공률은 아니다. 30Hz 제어와 항상30FPS를 혼동하지 않는다. 저사양 PC에서 프레임 지연이 남을 수 있다. ROS2/Autoware/ScenarioRunner는 현재 실행에 필요하지 않다.

과거 계획과 실패 결과는 삭제하지 않고 docs와 configs에 보존했다. [초기 계획 문서](docs/archive/INITIAL_PROJECT_PLAN.md)는 현재 구현 상태와 구별한다.

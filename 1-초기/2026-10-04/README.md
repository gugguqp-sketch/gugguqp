# 비신호 십자 교차로 차량 양보 제어 — 개발 중

## 프로젝트
모든 접근 도로가 왕복2차로인 교차로에서 파란 A는 왼쪽→정면 좌회전, 주황 B는 정면→왼쪽 우회전한다. 주차 차량이 A 출구 차로를 막는다. 두 차량이 동시에 접근·회전하다 상대를 확인해 정지하고, 양보·통과를 판단한다. 제조사별 분기 없음.

**현재 전체 통과는 미완성이다.** 동시 회전·정지는 성공했고 사용자가 화면을 확인했다. 양보 제안 일치와 B 재출발까지 확인했지만 B 회전 중 도로 여유 검사로 두 번 중단됐다. 실패 기록을 성공으로 표현하지 않는다.

## 환경
- Ubuntu22.04.5 / Python3.10.12 / CARLA 서버·API0.9.15
- Ryzen7 8845HS / Radeon780M 내장GPU / 장착16GB(약13GiB 표시)
- 서버 화면800×600, Low, windowed, nosound
- Town04_Opt 교차로1452, 방향별1차로·차로폭3.5m. 주변 신호등 없음, 정지 표지 있음.
- Python 가상환경 사용. CARLA 본체·wheel·가상환경은 이 저장소에 포함하지 않는다.
- Windows에서 직접 실행 검증하지 않았다. pgrep, /proc 등 Linux 기능 사용.
- 현재 ROS2/Autoware/Docker/ScenarioRunner/OpenSCENARIO는 사용하지 않는다.

## 코드
| 파일 | 역할 |
|---|---|
| scripts/cross_turn_encounter_trial.py | 검증된 동시 회전·정지 시험. 양보 통과까지 수행하지 않음 |
| scripts/cross_turn_yield_trial.py | 양보 메시지·통과 시험. 현재 B 도로 여유 검사에서 중단되는 개발본 |
| scripts/encounter_observation.py | 거리·방향 제한 합성 관측과 정지 상태 |
| scripts/turn_yield_agreement.py | 차량별 양보 제안 계산 |
| scripts/turn_route_follower.py | 경로 추종 조향 |
| scripts/t_junction_passage_test.py | 재사용 속도·제동 제어 |
| scripts/validated_road_surface.py | 차로 조회 실패 지점의 지도 경계 재검사 |
| configs/cross_turn/ | 채택 모델 경로·예측 궤적. 실제 주행 결과가 아님 |
| evidence/ | 실제 성공1회·실패2회의 CSV·요약·로그 |

그 밖의 scripts 파일은 실행에 필요한 기존 보조 모듈이다. 보조 파일의 독립 main에는 과거 결과 경로가 남아 있을 수 있으므로 아래 두 진입점만 현재 실행 대상으로 문서화한다. 루트에서 --help를 실행해 인자만 확인할 수 있다.

## 실행 전제
이미 준비된 Ubuntu CARLA0.9.15 및 같은 API 가상환경을 사용한다. requirements.txt는 의존성 기록이며 이 묶음 생성 과정에서 설치를 하지 않았다.

서버는 하나만 실행하고 Town04_Opt가 로드돼 있어야 한다. 기존 vehicle/walker/sensor 객체가 있으면 시험은 중단한다. 비동기 월드에서 실행하고 설정과 관찰 시점을 보존한다. 이 코드들은 서버 시작·맵 변경을 자동 수행하지 않는다.

서버 실행 예시(설치 위치에 맞게 사용):
```bash
./CarlaUE4.sh -ResX=800 -ResY=600 -quality-level=Low -windowed -nosound
```
기본 맵은 Town10HD_Opt일 수 있으므로 실제 맵을 확인해야 한다. Town04_Opt 로드에는 별도 승인된 준비 절차를 사용한다. 이 README만 읽고 사용 중인 월드를 바꾸지 않는다.

프로젝트 가상환경이 이 폴더의 .venv-carla에 준비돼 있고 결과 상위 폴더가 존재하는 경우:
```bash
mkdir -p results
.venv-carla/bin/python -B scripts/cross_turn_encounter_trial.py --plan configs/cross_turn/plan.json --output results/encounter-001
```
출력 폴더는 매번 새 이름을 쓴다. 동일 폴더를 재사용하면 중단한다. 초기20초 표시 후 자동 주행하므로 화면을 미리 준비한다.

개발 중인 양보·통과 시험(현재 미완성):
```bash
.venv-carla/bin/python -B scripts/cross_turn_yield_trial.py --plan configs/cross_turn/plan.json --output results/yield-001
```
오류 발생 시 원인 확인 없이 반복하지 않는다. 성공 판정은 코드0만이 아니라 CSV·충돌·정지 유지·정리를 함께 확인한다. Ctrl+C 중단 시 정리를 시도하나 서버 응답이 없으면 복원 보장은 못 한다. 서버 종료139와 Python 시험 종료1은 다른 값이다.

## 자동 검사
서버 없이 정책 테스트:
```bash
.venv-carla/bin/python -B -m unittest discover -s scripts -p test_encounter_observation.py
.venv-carla/bin/python -B -m unittest discover -s scripts -p test_turn_yield_agreement.py
```
`test_validated_road_surface.py`는 추가로 이 폴더 하위 `carla-0.9.15/CarlaUE4/Content/Carla/Maps/OpenDrive/Town04.xodr`가 필요하다. 맵은 묶음에 포함하지 않았다.

## 정확한 현재 한계
- 실카메라/가림/센서 인식 없음. 거리·방향 제한 시뮬레이터 정보를 사용.
- 실제 무선 통신 없음. 한 컴퓨터에서 명시적 데이터 전달.
- 속도는 제동 시점에 반영하며 빠른 차량에 무조건 우선권을 주지 않음.
- 정지 후 예상 통과 공간이 있는 차량이 양보하도록 제안. 두 차량이 독립 계산한 제안 일치를 확인. 단순한 두 차량 조건이며 전체 교통법규 준수 인증이 아님.
- 예측 경로 교환을 가정. 평가용 모든 정답정보를 실제 센서 인식으로 표현하지 않음.
- 제동표본에는 기본 정지표지 정지와 상대 발견 정지가 모두 있으므로 단계별 구분 필요.
- B 회전 도로 검사 중단 원인은 아직 완전히 해결되지 않음. 첫 실패 지점의 조회 근사오차를 보완했지만 두 번째 실패가 남음.
- CARLA 서버는 이후 Signal11/종료139 기록. 종료 계기·최종 원인 미확정.
- 비동기 시간 간격, 반복성·성능통계·FPS·실제 무선 성능 미검증.

## GitHub 공유 절차(아직 수행하지 않음)
이 github-code 폴더를 독립 저장소 루트로 사용한다. 원본 Ubuntu 프로젝트 전체를 git add 하지 않는다. .gitignore로 CARLA 본체·가상환경·새 결과 등을 제외한다. GitHub 저장소와 원격 URL은 아직 제공되지 않았고 이 작업은 업로드·커밋을 수행하지 않았다.

1. 폴더 안에서 `git init` 후 `git status --short`로 대상 확인.
2. README.md, .gitignore, AGENTS.md, requirements.txt, scripts, configs, docs, evidence, SHA256SUMS.txt만 추가.
3. 팀이 파일 목록과 공개 범위·라이선스를 확인한 뒤 첫 커밋.
4. 팀 GitHub 저장소 원격 연결 후 게시. 기능별 브랜치와 PR로 검토.

코드 공개 라이선스는 팀에서 아직 정하지 않았다. CARLA 패키지 라이선스가 자동으로 팀 코드에 적용된다고 가정하지 않는다.

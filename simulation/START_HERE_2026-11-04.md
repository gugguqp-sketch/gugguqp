# 이메일 공유 최신본 — 2026-11-04

이 ZIP이 현재 로컬 최신 코드다. GitHub의 11월2일 공유본보다 새롭다. 압축을 풀고 `autonomous-driving-sim` 폴더에서 시작한다. **이번 묶음은 아래 `run_email_demo.sh` 명령을 사용한다. 기존 `run_demo.sh signal/prepare-signal` 기본값은 이전 버전이므로 섞지 않는다.**

## 1. 팀원이 별도로 준비할 것

검증 조합은 Ubuntu22.04 / x86_64 / Python3.10 / CARLA 서버·Python API 모두0.9.15다. ROS2·Autoware는 사용하지 않는다. CARLA 본체·가상환경은 ZIP에 없다. 기존 `docs/TEAM_UBUNTU_SETUP.md`의 2~5절에서 환경/본체/가상환경 준비를 확인한다. 해당 문서의 과거 최신 설정·실행 명령은 이 안내로 대체한다.

CARLA 본체는 [공식0.9.15 릴리스](https://github.com/carla-simulator/carla/releases/tag/0.9.15)의 Linux 실행 패키지로 준비한다. 소스코드 ZIP은 본체가 아니다. 용량이 크므로 여유 공간을 먼저 확인한다. 이미 설치되어 있으면 다시 받을 필요 없다.

프로젝트 안에서 Python3.10 가상환경을 만들고 필요한 API를 설치한다. 아래 설치는 받는 팀원이 자기 PC에서 실행하는 명령이다.

```bash
python3.10 -m venv .venv-carla
.venv-carla/bin/python -m pip install -r requirements.txt
.venv-carla/bin/python -B scripts/verify_team_share.py
bash run_email_demo.sh check
```

해시 검사 `all_checks_passed: true`는 받은 파일의 일치 여부다. 시뮬레이션 성공 판정과 다르다. 기존 수정 폴더에 덮어쓰지 말고 새 폴더에 푼다.

## 2. 실제 주행 — 터미널 두 개

터미널 A에서 프로젝트 폴더로 이동한 다음 본체 경로를 자기 PC에 맞춰 지정한다.

```bash
export CARLA_ROOT="$HOME/carla-0.9.15"
bash run_email_demo.sh server
```

창이 열리면 A는 그대로 켜 둔다. 터미널 B에서도 프로젝트 폴더로 이동한다. 다음 명령을 하나씩 실행하고 완료 후 다음 줄을 실행한다.

```bash
bash run_email_demo.sh check-server
bash run_email_demo.sh prepare
bash run_email_demo.sh drive
```

`prepare`는 월드를 교체한다. 다른 주행과 동시에 실행하지 않는다. 최신 배경v13/좌회전 신호 맵과 주행v18을 한 쌍으로 사용한다. 재시연은 같은 맵에서 `drive`만 다시 실행한다. 서버 재시작 후에는 `prepare`부터 실행한다. 창은 Low/800×600 설정이다.

주행 뒤 콘솔에 나온 실제 결과 폴더로 검사한다.

```bash
bash run_email_demo.sh verify results/email-drive-실제폴더이름
```

검증 명령이 실패하면 결과 JSON의 실패 항목을 확인한다. 현재 알려진 T자 우회전 직전 잠깐 제동도 실패로 보고한다. 결과를 지우지 말고 공유한다. 중단할 때 B에서 Ctrl+C 후 객체 정리를 기다리고 A를 종료한다.

## 3. 개발 중 센서 모니터 — 선택 사항

기본 `drive`에는 모니터가 꺼져 있다. `drive-monitor`는 v19 개발 설정으로, 통합 실제 전체 주행은 아직 미검증이다. 별도 센서 설치 없이 기존 LiDAR 측정·속도·제어·판단 사본을 보여준다. 카메라 AI·레이더·V2X가 구현된 화면으로 설명하지 않는다.

터미널 C에서 다음을 실행하고 브라우저로 http://127.0.0.1:8765 를 연다.

```bash
bash run_email_demo.sh monitor
```

터미널 B에서는 `drive` 대신 다음을 실행한다. 두 주행을 동시에 실행하지 않는다.

```bash
bash run_email_demo.sh drive-monitor
```

화면 서버는 자기 PC에서만 접근하며 차량을 제어하지 않는다. 주행이 없으면 대기 화면이다. 화면 확인 후 터미널 C에서 Ctrl+C로 종료한다.

## 4. 현재 완료와 미완료

- 최근 변경: 북향 대각 오토바이 추월·속도 유지, 정지선 앞 맞은편 양보, 어린이 복귀 후 빠른 재출발, 건물 간격/바닥/상호 개선, 노면 방향 표시, T자 차로 변경·B 좌회전 대기·횡단보도3개, 기본 원형 적색/녹색 좌회전 표시.
- v18 실제15: 전체 주행·주차 완료, 충돌0, 약126.87초. **우회전 직전 약0.13초 제동 때문에 무정차 추가 기준은 실패.** 완주와 모든 기준 통과를 구분한다.
- 최신 빨간 원형등 렌더 수정과 v19 모니터 통합 이후 전체 재주행은 아직 미검증이다. 재현 자료는 `evidence/2026-11-04`에 있다.
- 핵심 연구 상황은 둘 다 포함: 교차로 맞은편 차량·오토바이 대응 / 정차 차량 사이 보행자 돌발 출현. 논문 사례 대응·사고 통계·반복 비교 실험·팀원 PC 재현은 남아 있다. SAE4단계 달성으로 주장하지 않는다.

## 5. 보내야 할 파일과 오류 보고

이 ZIP 하나에 scripts/configs/maps/ui/docs/최신 증거 자료가 포함되어 있다. CARLA 본체, 개인 SSH 키, 비밀번호, `.venv-carla`, Git 저장소 전체를 따로 보내지 않는다. 과거 대용량 시험 전체는 제외하고 원래 PC에서 보존한다.

팀원은 Ubuntu/Python/CARLA 버전, 실패한 명령과 마지막 오류 문장, 새로 생성된 결과 폴더를 알려주면 된다. 초기부터 다른 맵이 뜨면 `prepare`의 완료 여부를 먼저 확인한다. 팀원 PC에서의 성능·실행 성공은 별도 검증이 필요하다.

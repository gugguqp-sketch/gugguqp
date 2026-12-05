# 팀원 Ubuntu에서 실행하기

11월4일 로컬 최신 실행은 주행v19/배경v13이다. 최근 실제 검증은 [현재 시연 설명](latest-demo.md)을 참고한다. 이메일 ZIP은 11월4일 수정 전 스냅샷이므로 그 ZIP 안의 START_HERE 안내를 우선한다. 모니터는 별도 터미널에서 `bash run_demo.sh monitor` 후 http://127.0.0.1:8765 를 연다.

이 문서는 현재 시연을 처음 받는 팀원을 위한 순서다. **Ubuntu 22.04 / Python 3.10 / CARLA 서버와 API 모두 0.9.15**가 실제 검증 환경이다. ROS 2, Autoware, Unreal 소스 빌드는 필요하지 않다.

## 1. 무엇을 받는가

- `scripts/`: 주행·센서·판단·검증 코드. 과거 개발 파일도 함께 보존했다.
- `configs/yongam/complete-signal-v19.json`: 11월4일 최신 LiDAR 모니터·T자 차로 변경·보행자 전체 설정.
- `configs/yongam/complete-none-v14.json`: 이전11월1일 비출현 비교 설정. 최신 설정으로 재검증한 조건은 아니다.
- `maps/`: OpenDRIVE 도로, 간판 문자, 배경 배치 설정. 현재는 parking-v3를 쓴다.
- `evidence/`: 원래 PC의 최신11월2일 시험과 배경 검사 및 이전 시험 사본. 팀원 PC의 성공 결과는 아니다.
- `CHANGELOG.md`, `docs/history/`: 날짜별로 한 일과 성공·실패·미검증 기록.
- `run_demo.sh`: 실행 명령을 짧게 묶은 파일.

**CARLA 본체 약19GB, 다운로드 파일, 개인 `.venv-carla`, SSH 키는 포함하지 않는다.** 각 PC에서 준비한다. 프로젝트 코드는 일반 파일로 받고, 프로그램은 아래에서 따로 준비한다.

## 2. PC 환경부터 확인

터미널에서 한 줄씩 실행한다.

```bash
lsb_release -ds
python3 --version
uname -m
free -h
df -h .
```

Python은3.10.x, CPU 구조는x86_64가 검증 조합이다. Ubuntu24.04 기본 Python3.12 등 다른 조합이면 아래 설치를 그대로 진행하기 전에 Python3.10 환경을 별도로 확인해야 한다. 운영체제나 기본 Python을 무작정 바꾸지 않는다.

원래 노트북은 Ryzen7 8845HS/Radeon780M 내장그래픽/장착RAM16GB에서 Low·800×600으로 시험했다. 다른 PC의 실행·프레임은 별도 확인이 필요하다. CARLA 압축본과 해제본을 함께 보관할 여유를 생각해 수십GB 공간을 확보한다. 공식 안내는 [CARLA0.9.15 설치 문서](https://carla.readthedocs.io/en/0.9.15/start_quickstart/)를 참고한다.

## 3. GitHub에서 코드 받기

비공개 저장소이므로 먼저 저장소 소유자가 팀원을 Collaborator로 초대하고, 팀원이 초대 메일을 수락해야 한다. 다른 사람의 GitHub 계정이나 SSH 개인키를 함께 쓰지 않는다.

```bash
git clone https://github.com/gugguqp-sketch/gugguqp.git
cd gugguqp/2-중간/2026-11-05/simulation
```

위 명령은 GitHub의 `2-중간/2026-11-05/simulation/`에 게시한 경우의 경로다. 배포 ZIP을 받았다면 압축을 풀고 `README.md`, `run_demo.sh`가 있는 폴더로 들어온다. 웹의 초록색 **Code → Download ZIP**으로 받아도 된다. GitHub가 인증을 요구하면 자기 계정으로 로그인한다.

Git/Python 가상환경 기능이 없다면 팀원 PC에서 필요한 항목만 준비한다. 아래는 팀원 본인이 실행하는 설치 명령이며, 원래 PC에서 자동 실행한 명령이 아니다.

```bash
sudo apt update
sudo apt install git python3-venv python3-pip
```

이미 있으면 다시 설치할 필요 없다.

## 4. CARLA 서버 준비

[공식0.9.15 릴리스](https://github.com/carla-simulator/carla/releases/tag/0.9.15)에서 **Linux 미리 빌드된 패키지**를 받는다. 소스코드 ZIP만 받아서는 실행되지 않는다. `CarlaUE4.sh`가 들어 있는 폴더까지 압축을 푼다.

예를 들어 설치 폴더가 `~/carla-0.9.15`라면 다음처럼 지정한다. 경로는 자기 PC에 맞춘다.

```bash
export CARLA_ROOT="$HOME/carla-0.9.15"
ls "$CARLA_ROOT/CarlaUE4.sh"
```

`No such file`이면 압축이 한 단계 더 중첩됐는지 확인한다. 다른 서버 버전으로 대체하지 않는다. CARLA 본체의 건물·차량 자산을 프로젝트가 참조하므로 Python API만 설치해서는 화면이 생기지 않는다.

## 5. 프로젝트 Python 환경 만들기

`run_demo.sh`가 보이는 프로젝트 폴더에서 실행한다.

```bash
python3.10 -m venv .venv-carla
.venv-carla/bin/python -m pip install -r requirements.txt
bash run_demo.sh check
```

정상이라면 Python3.10.x, CARLA Python API0.9.15와 `검사 결과: 통과`가 나온다. 설치한 Python API의 실제 배포본은cp310 Linux wheel을 사용했다. CARLA 패키지 안의cp37 wheel은 Python3.7용이므로3.10에 억지로 설치하지 않는다.

`No matching distribution`이면 Python 버전·x86_64 여부·인터넷부터 확인한다. `requirements.txt`의 버전을 최신으로 바꿔서 해결했다고 간주하지 않는다. `No module named carla`면 시스템 Python 대신 `.venv-carla/bin/python`을 사용했는지 확인한다.

## 6. 터미널 두 개로 실행

### 터미널 A: 서버

프로젝트 폴더에서 실행한다. `CARLA_ROOT`는 이 터미널에도 지정돼 있어야 한다.

```bash
export CARLA_ROOT="$HOME/carla-0.9.15"
bash run_demo.sh server
```

CARLA 창이 열릴 때까지 기다린다. 이 터미널은 켜둔다. 서버가 이미 실행 중이면 또 실행하지 않는다. 이 스크립트는800×600/Low/창 모드/무음으로 시작한다.

### 터미널 B: 맵과 시연

프로젝트 폴더로 이동한 뒤 한 줄씩 실행한다.

```bash
bash run_demo.sh check-server
bash run_demo.sh prepare-signal
bash run_demo.sh signal
```

`prepare-signal`은 현재 월드를 용암 모티브 맵으로 교체하고 상가·보도·간판을 배치한다. 다른 시험이 실행 중일 때는 실행하지 않는다. 배경 준비에는 시간이 걸릴 수 있다. 콘솔에 완료가 나오기 전에 `signal`을 동시에 실행하지 않는다.

`signal`은 출발부터 어린이 대응·T자 신호·내리막·주차까지 실행한다. 같은 맵이 유지됐다면 다음 시연부터는 `prepare-signal`을 반복하지 않아도 된다. 서버를 껐다 켰다면 다시 준비한다.

이전11월1일 시연을 재생하려면 먼저 `bash run_demo.sh prepare`로 신호 없는 맵을 준비한다. 아래 명령은 이전 설정용이며 최신 신호 맵에서 바로 실행하지 않는다.

```bash
# 출발/첫 좌회전만 한 번. 교차로 직전 정리하고 종료한다.
bash run_demo.sh intro

# 어린이가 나오지 않는 비교 조건
bash run_demo.sh empty
```

매번 `results/team-...`라는 새 결과 폴더가 생긴다. 실행 중인 시험을 중단할 때는 터미널 B에서 Ctrl+C를 누르고 객체 정리 완료를 기다린다. 그다음 서버를 종료한다. 터미널 A를 먼저 강제 종료하면 복원이 끝나지 않을 수 있다.

## 7. 팀원 PC의 결과 검증

콘솔 마지막 줄에 나온 결과 폴더로 검사한다. 아래의 폴더 이름은 예시이므로 실제 생성된 이름으로 바꾼다.

```bash
bash run_demo.sh verify-arrival results/team-signal-실제이름
```

`verified-entry-arrival.json`의 `all_criteria_passed: true`와 `summary.json`의 오류·충돌·정리 상태를 함께 확인한다. 화면상 멈춰 있다고 전체 성공이 아니다. 어린이 대응 후 재출발하고 마지막 주차 정지 유지까지 완료해야 한다.

코드 회귀 검사는 CARLA 서버를 켜지 않고 실행한다. Python API는 설치돼 있어야 한다.

```bash
.venv-carla/bin/python -B -m unittest discover -s scripts -p 'test_yongam*.py'
.venv-carla/bin/python -B -m unittest discover -s scripts -p 'test_path_tracking_offline.py'
```

## 8. 자주 막히는 곳

| 증상 | 먼저 확인할 것 |
|---|---|
| 저장소가404/권한 없음 | 비공개 저장소 초대 수락과 로그인 계정 |
| `Connection refused`/timeout | 터미널 A의 CARLA가 켜졌는지, 포트2000, 서버 오류 |
| 맵 SHA 확인 실패 | `prepare-signal`을 끝까지 실행했는지 |
| 다른 동기식 작업/객체 존재 | 기존 시험이 끝났는지. 함부로 남의 객체를 지우지 않기 |
| 배경 누락/파란 빈 공간 | 공식0.9.15 패키지 자산과 prepare 완료 여부 |
| 프레임 끊김 | Low/800×600, 다른 무거운 프로그램, GPU·메모리 상황. 이 프로젝트는 항상30FPS를 보장하지 않음 |
| 과거 스크립트가 results를 못 찾음 | 과거 개발 자료는 일부 원본 결과에 의존. 현재 실행은 위 wrapper를 사용 |

원래 PC의 고정 조건 성공은 팀원 PC의 실행 성공이나 임의 도로에서의 안전 보증이 아니다. 팀원도 새 결과를 저장해 비교한다.

## 기존 clone을 최신으로 받기

이전에 받은 폴더가 있다면 프로젝트의 최상위 `gugguqp/`에서 `git status`로 본인이 수정한 파일부터 확인한다. 수정한 내용이 없다면 `git pull --ff-only origin main`을 실행하고 `cd simulation`으로 들어온다. 수정한 파일이 있으면 강제 초기화하지 말고 먼저 별도로 보관하거나 팀과 변경 내용을 합친다.

서버를 켜기 전에 `bash run_demo.sh check`로 새 맵·설정이 모두 있는지 확인한다. [11월2일 요약](history/2026-11-02.md)과 [최신 시연 설명](latest-demo.md)을 읽고 신호 맵을 새로 준비한다.

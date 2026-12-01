# 날짜가 명시되지 않은 기록

날짜를 추정해서 붙이지 않고 원문을 보존했다.

# 진행 기록

단계 번호는 이번 사용자 요청에 따라 프로젝트 구조 생성을 1단계로 기록합니다. 최초에 제안한 전체 단계표와 번호가 달라졌으며, 최소 목표 확정과 버전 호환 조사는 아직 남아 있습니다.


## 0단계 — 읽기 전용 환경 진단

### 완료한 것

- Ubuntu, CPU, RAM, swap, Ubuntu 저장 공간, GPU 장치와 커널 드라이버, 커널 버전, 화면 세션을 확인했습니다.
- OpenGL·Vulkan은 확인 도구 미설치로 실제 작동 확인을 보류했습니다.
- 공식 문서와 측정값을 비교해 최소 실행 후보와 RAM·GPU 제약을 설명했습니다.

### 확인된 버전과 설정

- Ubuntu 22.04.5 LTS (`jammy`), 커널 `6.8.0-138-generic`
- Ryzen 7 8845HS, 8코어·16스레드, Radeon 780M 사양 대조
- `amdgpu`, Wayland
- RAM 전체 약 13GiB·사용 가능 약 10GiB, swap 2GiB·사용 0B
- Ubuntu 저장 공간 전체 196GiB·남음 174GiB

사용량은 진단 당시 값입니다. 자세한 확인 근거는 [환경 기록](environment.md)에 있습니다.

### 파일 및 주요 명령

- 진단 중 생성·수정한 프로젝트 파일: 없음
- 주요 명령: `cat /etc/os-release`, `lscpu`, `free -h`, `df -hT / /home/jm8973`, `command -v lspci glxinfo vulkaninfo`, `lspci -nnk`, `uname -r`, 지정한 화면 세션 변수 확인용 `printf`

### 문제와 처리

- `glxinfo`, `vulkaninfo`가 없었습니다. 설치하지 않고 미확인으로 남겼습니다.
- `lspci`에서 일부 내부 장치 이름표의 읽기 권한 오류가 있었습니다. GPU와 드라이버 출력은 확인됐으며 권한을 변경하지 않았습니다.
- CARLA·Autoware의 실제 실행 가능성과 호환 버전은 아직 검증하지 않았습니다.


## 1단계 — 프로젝트 구조 생성

사용자는 생성 구조와 명령을 확인한 뒤 전용 프로젝트 폴더, Git 초기화, 문서 네 개와 하위 폴더 생성을 승인했습니다.

### 완료한 것

- `/home/jm8973/autonomous-driving-sim` 전용 폴더 생성
- 기본 브랜치 `main`으로 빈 Git 저장소 초기화
- `README.md`, `AGENTS.md`, `docs/environment.md`, `docs/progress.md` 생성
- `docs`, `scripts`, `scenarios`, `results` 폴더 생성

### 확인된 설정과 파일

- Git 관리 폴더: 프로젝트 내부 `.git/`
- 최초 커밋·GitHub 연결·업로드: 하지 않음
- `scripts`, `scenarios`, `results`: 빈 폴더. Git은 빈 폴더 자체를 기록하지 않음
- 생성 문서: 위 네 파일만 생성. 추가 실행 코드·시나리오·결과 데이터 없음
- CARLA, ROS 2, Autoware 및 추가 패키지: 이번 작업에서 설치하지 않음

### 주요 명령과 작업

아래 명령은 각각 개별 실행하는 작업 기록입니다.

```bash
mkdir /home/jm8973/autonomous-driving-sim
mkdir /home/jm8973/autonomous-driving-sim/{docs,scripts,scenarios,results}
git -C /home/jm8973/autonomous-driving-sim init --initial-branch=main
```

문서 네 개는 파일 편집 도구 `apply_patch`로 생성했습니다. 최종 확인 결과는 다음과 같습니다.

- `git -C /home/jm8973/autonomous-driving-sim status --short --branch`: 종료 코드 0. `No commits yet on main`과 미등록 문서 목록을 확인했습니다.
- `ls -la /home/jm8973/autonomous-driving-sim /home/jm8973/autonomous-driving-sim/{docs,scripts,scenarios,results}`: 종료 코드 0. 문서 네 개, `.git`과 하위 폴더 네 개를 확인했습니다. `scripts`, `scenarios`, `results`는 비어 있습니다.

### 문제와 처리

- 사전 조회에서 상위 `AGENTS.md`와 프로젝트 폴더가 없다는 메시지가 나왔습니다. 기존 경로 유무를 확인하는 과정이며 기존 파일을 덮어쓰지 않았습니다.
- 폴더 생성 명령과 Git 초기화는 종료 코드 0으로 완료됐습니다.

### 다음에 할 일

- 최소 성공 시나리오와 평가 기준 확정
- Ubuntu 22.04 유지 조건에서 ROS 2, Autoware, CARLA, bridge, ScenarioRunner, OpenSCENARIO, Python 호환 조합 조사
- native 설치와 Docker 방식의 난이도·용량·메모리·AMD 호환성·복구·버전 관리·환경 공유 비교
- 미확인 Vulkan 상태의 검증 방법과 설치 전 용량 계획 수립

현재 단계에서는 추가 설치, 다운로드 또는 실행 시험을 진행하지 않습니다.


## 회전 마주침 경로 사전 검사 — 실제 주행 보류

- 사용자 다음 단계 요청으로 서버 없는 기하 검사 실행. A 기본 우회전은 정차 차량과 겹침, B 기본 좌회전 차량 간격 표본검사는 통과. A 회피 후보는 대기 B와 겹치며361자세 중106자세에서 일부 꼭짓점의 주행 차로 포함 조회 미달.
- 결과 results/turn-geometry-sz8fo8ne/, 상세·Firefox 인계 docs/turn-encounter-geometry-check.md. 신규 scripts/check_turn_encounter_geometry.py. 서버·차량·PPT 변경 없음.
- 다음은 회전 경로와 B 대기 위치 동시 조정. 검사 실패를 실제 주행 충돌로 표현하지 않음.



## 회전 경로·대기 위치 조정 및 운동 모델 검사

- 정차 차량을 약6m 교차로 쪽으로 옮긴 기하 후보 확보. A 차로 이동 시점을 조정해 정적 확장 차체 격자 검사는 통과. 이후 운동 모델에서 A133/1063, B95/1003 자세가 도로 포함 조회 미달. 두 경로 끝점 도달/정차 차량 간격 확보만으로 실제 실행하지 않음.
- 상세·인계 docs/turn-encounter-layout-revision.md, 결과 results/turn-layout-search-la5fnjdy/. 서버/맵/차량/PPT 변경 없음. 다음은 미달 위치 집중 분석. 사용자 사용 한도20% 중단 기준 기록.



## 회전 경로 수정 및 A실제 통과 성공, B출발 전 중단

- 모델 기준 유지한 A/B경로 수정 통과. A실제1회 종료0/CSV6724행/시뮬레이션157.206초/실제157.204초, 최소차량간격0.384529m, 뒤차축오차최대0.080949m. 정지유지1.007466초, 객체4개정리/설정보존/사용자화면확인 완료.
- 이후 B서버점검 실패 종료1, 생성객체0. 서버PID8714 종료139/Signal11, FPackedUniformBuffers::Init에서0x88 읽기오류. 과거DumpMemory/0xd8과 다름. 현재서버없음, 종료계기사용자답변대기.
- 결과 results/turn-live-riwdiqvh/, docs/turn-A-live-result.md에 상세·인계. 자동재시작하지 않음. 다음은종료계기확인후B개별시험. PPT변경없음.


### 사용자 종료 여부 확인 후 기록 보완
- 사용자가 CARLA 창을 직접 닫지 않았다고 답변함. 따라서 이번 서버 종료는 사용자 종료 조작 없는 비정상 종료로 분류. 앞선 답변 대기 문구는 이 확인으로 갱신한다.
- A주행·정지·정리 성공 유지, B실제시험 보류. 다음은 기존 종료 오류와 구분되는 FPackedUniformBuffers::Init/0x88 충돌 분석. 자동 재실행 없음.

# 멜론머스크 CARLA 자율주행 프로젝트

충북대학교 지능로봇공학과 멜론머스크 팀의 CARLA 0.9.15 자율주행 시뮬레이션입니다. LiDAR 점군에서 얻은 물체의 위치와 이동을 자기 차의 예정 경로와 비교해 감속·정지·재출발을 판단합니다. 무대는 용암동 교차로를 본뜬 지도이고, 좌회전 중 오토바이, 가려진 곳에서 나오는 보행자, 눈 속 LiDAR를 다룹니다.

> **12월 17일 발표 시연(12월 16일 기준 최신)** · [실행 묶음: 2026-12-16/신호연동_통합시연](3-최종/2026-12-16/신호연동_통합시연/README.md) · [발표 자료·검증](3-최종/2026-12-16/README.md) · [폴더 상태와 날짜별 목록](3-최종/README.md#폴더-상태)

> `2026-12-15_오토바이늦은출발` 코드부터(12/16 합본과 신호 연동 시연 포함) 0.5 m 근접은 기록만 하고 충돌일 때만 중단합니다. 그 전 코드 기록의 "근접 중단"과 기준이 다릅니다([자세히](3-최종/README.md#결과를-읽을-때-주의)).

> **12월 1일 최종발표** (12월 2일 추적 강화 추가) · [그때 시연 실행본](3-최종/2026-12-01/lidar-final-demo/README.md) · [발표 PPT](3-최종/2026-12-01/lidar-final-demo/presentation/용암_LiDAR_최종발표_그래프통계수정본.pptx) · [그때 남은 이슈](ISSUES.md#아직-남은-이슈-12월-4일-기준)

## 한눈에 보기

| 단계 | 기간 | 한 일 | 코드 | 실행 기록 | 이슈 |
|---|---|---|---|---|---|
| [**1-초기**](1-초기/README.md) | 9월 ~ 10월 8일 | 기본 맵 주행·정지선 → T자·십자 교차로 → 비신호 교차로 두 차량 양보 | [코드](CODE.md#초기) | [실행 기록](RUN_LOGS.md#초기) | [이슈](ISSUES.md#초기) |
| [**2-중간**](2-중간/README.md) | 10월 8일 ~ 11월 12일 | 실제 LiDAR 판단·용암동 맵 → 전체 구간 연결 → 11/5 중간발표 준비본 → v29·flow, 사람이 모는 오토바이, 무단횡단, 카메라 차선 → 11/12 발표 시연 | [코드](CODE.md#중간) | [실행 기록](RUN_LOGS.md#중간) | [이슈](ISSUES.md#중간) |
| [**3-최종**](3-최종/README.md) | 11월 12일 이후 | 구간 검증 → 트럭 가림 시험 ①~⑬ → LiDAR 시연 화면·합성 눈 필터 → 최종발표(12/1) → 차선 인식·밴 앞 보행자(12/2~4) → 통합 시연·지하 후진주차(12/5~15) → 신호 연동 통합 시연(12/16) | [코드](CODE.md#최종) | [실행 기록](RUN_LOGS.md#최종) | [이슈](ISSUES.md#최종) |

- **단계 폴더** [1-초기](1-초기/README.md) · [2-중간](2-중간/README.md) · [3-최종](3-최종/README.md): 날짜 폴더가 들어 있고, 각 README에 날짜별 파일 목록이 있습니다.
- **코드** [CODE.md](CODE.md): 단계별 코드 위치, 내용, 대표 실행 명령
- CODE.md·RUN_LOGS.md는 12월 2일까지, ISSUES.md·CHANGELOG.md는 12월 4일까지 기준입니다. 그 뒤 자료는 [3-최종/README.md](3-최종/README.md)의 폴더 상태 표와 날짜별 목록을 봅니다.
- **실행 기록** [RUN_LOGS.md](RUN_LOGS.md): 실제로 돌린 회차의 요약·CSV·영상 위치와 결과, 실제 CARLA인지 코드 검사인지 구분
- **이슈** [ISSUES.md](ISSUES.md): 생긴 문제와 해결 상태(✅ ⚠️ ❌ 🔎), 맨 위에 남은 이슈 표
- 발표 자료: [초기 T자 계획 초안](2-중간/2026-11-05/simulation/docs/t-junction-presentation-20260929/t-junction-plan-draft.pptx) · [11/5 중간발표 준비 영상·그래프](2-중간/2026-11-05/simulation/presentation/2026-11-05/README.md) · [11/12 발표 시연](2-중간/2026-11-12/DEMO_20261112.md) · [최종발표 PPT](3-최종/2026-12-01/lidar-final-demo/presentation/용암_LiDAR_최종발표_그래프통계수정본.pptx)
- 날짜순으로 보기: [날짜별 개선사항(CHANGELOG)](CHANGELOG.md) · [개발 과정과 반복 시험](docs/DEVELOPMENT_HISTORY.md)

## 최종 시연 실행

Ubuntu 22.04, Python 3.10, CARLA 0.9.15 기준입니다. 처음 준비하는 PC는 [TEAM_UBUNTU_SETUP.md](3-최종/2026-12-01/lidar-final-demo/docs/TEAM_UBUNTU_SETUP.md)를 보세요. 12월 14일 코드부터 눈 필터 고속 경로에 `scipy`를 씁니다(없으면 느린 경로로 돌고 경고가 나옵니다).

12월 17일 발표 시연은 [2026-12-16/신호연동_통합시연](3-최종/2026-12-16/신호연동_통합시연/README.md)으로 실행 폴더를 만들어 돌립니다.

```bash
cd 3-최종/2026-12-16/신호연동_통합시연
bash prepare_bundle.sh /tmp/yongam-signal-integration
cd /tmp/yongam-signal-integration
export CARLA_ROOT=/path/to/CARLA_0.9.15 DEMO_PYTHON=/path/to/.venv-carla/bin/python
bash run_deck.sh server            # 터미널 1
bash run_deck.sh prepare-signal    # 터미널 2
bash run_deck.sh monitor           # 터미널 3, http://127.0.0.1:8765/demo
bash run_integrated.sh manual      # 보행자 창: Enter 출발, 방향키 보행자, Space 오토바이
```

GPU 설정, 재현 시험, 주의 사항은 [3-최종/README.md](3-최종/README.md#지금-실행할-것-12월-16일-기준)에 있습니다. 12월 1일 시연본은 [lidar-final-demo](3-최종/2026-12-01/lidar-final-demo/README.md)에서 실행합니다.

## 안전·라이선스

**시뮬레이션 전용입니다.** CARLA 0.9.15 안에서만 도는 과제 코드이고 실제 차량용 소프트웨어가 아닙니다. 기능안전(ISO 26262 등) 인증과 실차 비상 정지(E-stop)는 구현하지 않았습니다. 실차 시험을 하지 않았으므로 안전 운전자 절차도 없습니다.

**시험 감독과 자율차 판단은 따로 움직입니다.** 자율차는 LiDAR와 카메라로 본 것만으로 감속·정지·출발을 판단합니다. 시험 감독은 시뮬레이터의 정답(차체 위치, 충돌 센서)으로 결과를 채점하고 주행을 끝냅니다. `2026-12-15_오토바이늦은출발` 이후 코드는 충돌이나 차체 간격 0일 때 끝내고 0.5 m 근접은 기록만 합니다. 그 전 코드는 0.5 m 근접에서 중단합니다.

**비상 정지(시뮬레이터) 절차**

1. 시연을 돌린 터미널에서 `Ctrl+C`를 누릅니다. 프로그램이 자기가 만든 차량·센서를 지우고 서버 설정(동기 모드)을 되돌립니다. 정리 과정은 결과 폴더의 `cleanup.json`에 남습니다.
2. `bash run_deck.sh check-server`로 남은 차량·센서와 동기 모드가 없는지 확인합니다. 남아 있으면 CARLA 서버를 다시 켭니다.
3. 다음 판 전에 `bash run_deck.sh prepare-signal`로 장면을 다시 준비합니다. 중간에 끈 판은 닫힌 차단봉 같은 주차장 소품이 남을 수 있습니다.
4. CARLA가 세그폴트로 꺼지면(지도를 여러 번 다시 불러온 뒤 생긴 적이 있음) 서버부터 다시 켜고 2~3을 합니다.

**라이선스·출처**

- 설치한 CARLA 0.9.15의 `LICENSE`는 MIT(Copyright 2017 Computer Vision Center, UAB)입니다. CARLA 실행 본체, Unreal Engine, 차량·건물 자산은 각자의 이용 조건을 따르며 이 저장소에 넣지 않았습니다.
- Python 패키지는 `carla==0.9.15`, `numpy==1.26.4`, `scipy==1.15.3`입니다(numpy·scipy는 BSD 라이선스).
- 이 저장소의 팀 코드는 비공개 과제용이고 공개 라이선스를 정하지 않았습니다(LICENSE 파일 없음). 임의로 MIT 등으로 선언하지 않습니다.
- 발표 자료의 기사 화면, 논문 그림, 시험 규정(Euro NCAP 등)은 출처를 표기했고, 목록은 [최종 발표 16쪽 참고문헌](3-최종/2026-12-16/presentation/LiDAR_최종발표_나재민편집본.pptx)에 있습니다.
- 상점 간판 같은 장면 자산과 외부 코드의 출처·라이선스 전수 점검은 하지 않았습니다. 외부에 공개하기 전에 확인해야 합니다.
- 중간발표 때 정리한 같은 내용: [SAFETY_AND_LICENSE_NOTES.md](2-중간/2026-11-05/simulation/docs/SAFETY_AND_LICENSE_NOTES.md)

## 폴더 구조

```
1-초기/   9월 ~ 10월 8일     2026-10-04 (교차로 양보 시험 공유본), 2026-10-07
2-중간/   10월 8일 ~ 11월 12일  2026-10-30 … 2026-11-05 (simulation 포함) … 2026-11-12 (demo-20261112)
3-최종/   11월 12일 이후      2026-11-24 … 2026-12-16 (2026-12-16/신호연동_통합시연이 최신)
docs/     개발 과정과 반복 시험 (최종발표 PPT에 링크가 걸려 있어 그대로 둠)
README.md · CODE.md · RUN_LOGS.md · ISSUES.md · CHANGELOG.md · AGENTS.md
```

- 실행 묶음은 폴더째 옮겨서 안의 구조는 그대로입니다. 각 묶음 폴더로 들어가 전과 같은 명령으로 실행합니다.
- 새 자료는 `3-최종/날짜/`(같은 날 따로 만든 실험은 `3-최종/날짜_이름/`)에 올리고, [3-최종/README.md](3-최종/README.md)의 폴더 상태 표와 날짜별 목록에 한 줄씩 적습니다.

**12월 2일에 옮긴 경로**

| 예전 경로 | 지금 경로 |
|---|---|
| `by-date/날짜/` | 같은 날짜 폴더가 `1-초기/`·`2-중간/`·`3-최종/` 아래로 |
| `by-date/README.md` (날짜별 목록) | 각 단계 폴더의 `README.md` |
| `simulation/` | `2-중간/2026-11-05/simulation/` |
| `demo-20261112/`, `demo-20261112.zip`, `DEMO_20261112.md` | `2-중간/2026-11-12/` |
| `scripts/`, `configs/`, `evidence/`, `SHA256SUMS.txt`, `requirements.txt` | `1-초기/2026-10-04/` |
| `docs/STATUS.md`, `docs/PRESENTATION_FACTS.md` | `1-초기/2026-10-04/docs/` |
| `archive/2026-10-04/README.original.md` | `1-초기/2026-10-04/README.md` |

## 저장소에 없는 것

- CARLA 본체, Python 가상환경(`.venv-carla`), 인증 정보
- 실행 결과 원본(`results/`): 크기 때문에 올리지 않았고, 각 폴더에 골라 낸 요약만 있습니다.
- 10월 4일 계획 발표 PPT

## 참고

- 비공개 저장소용입니다. 발표 자료에 기사 화면 캡처, 논문 그림(출처 표기)이 들어 있습니다.
- 문서 담당 · 나재민(멜론머스크)

<details>
<summary>예전 첫 화면 (11월 5일 중간발표 준비본 기준으로 쓰고 날짜별 바로 가기를 위에 덧붙인 것)</summary>

> 글 속 경로는 12월 2일 폴더 정리 전 기준입니다. 링크는 새 위치로 고쳐 두었습니다. `simulation/` → `2-중간/2026-11-05/simulation/`, 맨 위 `scripts`·`configs`·`evidence` → `1-초기/2026-10-04/`

> [개발 과정과 반복 시험](docs/DEVELOPMENT_HISTORY.md) · 초기 양보 제어부터 보행자·오토바이와 눈 필터 검증까지의 기록

> **2026-12-01 최종발표 자료** · [최신 CARLA 시연 실행본과 검증 기록](3-최종/2026-12-01/lidar-final-demo/README.md) · [발표 PPT](3-최종/2026-12-01/lidar-final-demo/presentation/용암_LiDAR_최종발표_그래프통계수정본.pptx)

> **2026-11-30 트럭 가림 시험** · [팀 PC 실제 주행 16회와 충돌·반복 제동 분석](3-최종/2026-11-30/truck-13-real-runs/README.md)

> **2026-11-28 실시간 눈 필터 시연** · [CARLA 실행, LiDAR 필터 켜기·끄기, 주행 비교 기록](3-최종/2026-11-28/lidar-snow-demo/README.md)

> **2026-11-27 LiDAR 시연 실행본** · [수동 보행자, CARLA 경로와 위험 표시, 혼잡 교차로, 실측 결과](3-최종/2026-11-27/lidar-live-demo/README.md)

> **2026-11-27 트럭 가림·혼합 교통 시험** · [오토바이 높이 보정 버전](3-최종/2026-11-27/truck-13-C-moto-height/README.md) · [실행 방법](3-최종/2026-11-27/USAGE.md) · [변경 이력](CHANGELOG.md)

> **2026-11-25 개발 업데이트** · [개발 단계, 수동 보행자 실행, 교차로 구간 검증](3-최종/2026-11-25/README.md)

> **🎬 2026-11-12 발표 시연:** [2-중간/2026-11-12/DEMO_20261112.md](2-중간/2026-11-12/DEMO_20261112.md) · 코드 [2-중간/2026-11-12/demo-20261112/](2-중간/2026-11-12/demo-20261112/) · 받기 [demo-20261112.zip](2-중간/2026-11-12/demo-20261112.zip) · `bash run_demo.sh signal-fast-cross`
>
> **2026-11-11 추가:** 날짜별 전체 자료와 최신 코드는 [by-date/](README.md#폴더-구조)에 있습니다(12월 2일 단계 폴더로 옮김).
> - 최신 코드: [팀원 최신본 + 무단횡단·카메라 차선 유지](2-중간/2026-11-11/code_team-final), [우리 v29 + 키보드 오토바이 등](2-중간/2026-11-11/code_v29-main)
> - [날짜별 개선사항(CHANGELOG)](CHANGELOG.md) · [날짜별 이슈(ISSUES)](ISSUES.md)
> - 아래 내용은 2026-11-05 중간발표 기준입니다.

**2026-11-05 중간발표 준비본**은 [2-중간/2026-11-05/simulation/](2-중간/2026-11-05/simulation/README.md)에 있습니다. 주행 v20, 배경 v13, CARLA 0.9.15, Python 3.10, Ubuntu 22.04 기준입니다.

#### 지금까지 한 것

일반 LiDAR 관측을 이용해 교차로 맞은편 직진 차량과 추월 오토바이,정차 차량 뒤 보행자 돌발 진입에 대응하고 재출발합니다. 같은 차량으로 T자 우회전·내리막·갓길 주차까지 연결합니다. 브라우저에서 실제 후보·위험 판단·속도·제동·반응 시간표·지도·평가·저장 측정을 확인합니다.

최종 기본 주행126.53초/오류·충돌0/전체 검사 통과,코드 회귀132개 통과입니다. 고정 정상·비출현·단일 기능 제거8회는 모두 통과했고,보행자 거리 기준4회는 장시간 대기로 실패했습니다. 단일 기능 제거에서도 성공해 이번 조건에서 해당 기능의 우월성이 입증됐다고 주장하지 않습니다. 센서 점 누락30% 실패는 남아 있습니다.

#### 먼저 볼 자료

- [실행·설치 안내](2-중간/2026-11-05/simulation/docs/TEAM_UBUNTU_SETUP.md)
- [발표 영상3개와 그래프](2-중간/2026-11-05/simulation/presentation/2026-11-05/README.md)
- [선별 원본과 재검사 방법](2-중간/2026-11-05/simulation/evidence/2026-11-05/README.md)
- [고정12회 결과와 한계](2-중간/2026-11-05/simulation/docs/MIDTERM_FROZEN_RESULTS_20261104.md)
- [발표 구성과 계획 변경](2-중간/2026-11-05/simulation/docs/MIDTERM_PRESENTATION_PLAN.md)
- [날짜별 개발 정리](2-중간/2026-11-05/simulation/docs/history/2026-11-05.md)
- [남은 작업과 재개 절차](2-중간/2026-11-05/simulation/docs/next-session.md)

#### 실행

설명서대로 CARLA 서버와 Python환경을 준비한 뒤,simulation 폴더에서 실행합니다.

```bash
cd simulation
bash run_demo.sh check-server
bash run_demo.sh prepare-signal
```

별도 터미널에서 `bash run_demo.sh monitor` 실행 후 http://127.0.0.1:8765 를 열고,주행 터미널에서 `bash run_demo.sh signal`을 실행합니다. 결과는 `bash run_demo.sh verify-stopline results/실제결과폴더`로 검사합니다. 서버 재시작 후에는 맵/배경을 준비해야 합니다.

CARLA본체·가상환경·인증정보·대량 원본 기록은 포함하지 않습니다. 시나리오 객체는 설정된 규칙으로 움직이고,A는 일반 LiDAR 후보·자기 상태·지도 경로로 판단합니다. 물체 종류 분류·카메라AI·Radar·V2X·ROS2·Autoware는 현재 미사용입니다. 작은 지도는 시뮬레이터 자기 상태이며 LiDAR 위치 추정 성과가 아닙니다.

#### 다음 할 일

PPT 구성·발표 PC 영상 재생·팀원 PC 재현과 실제 기여 확인이 우선입니다. 이후 점 누락30% 추적/대기 정책,더 구분력 있는 조건과 반복 수,연구 사례 대응·라이선스 검토를 보완합니다. Autoware는 중간발표 이후 별도 검토합니다.

루트 scripts/configs/evidence는 예전 공유본입니다. 최신 실행은 simulation/에서 시작하세요. 원격 이력은 강제로 덮어쓰지 않았습니다.

</details>

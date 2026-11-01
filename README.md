# CARLA 자율주행 팀 프로젝트

## 최신 실행본 — 2026-11-02

**현재 코드는 [simulation/](simulation/)에 있습니다.** 처음 받는 팀원은 [Ubuntu 설치·실행 안내](simulation/docs/TEAM_UBUNTU_SETUP.md)부터 읽어주세요.

- [오늘 변경·실패·검증 정리](simulation/docs/history/2026-11-02.md)
- [날짜별 개발 요약](simulation/CHANGELOG.md)
- [날짜별 상세 작업 기록](simulation/docs/history/README.md)
- [현재 시연과 실행 명령](simulation/docs/latest-demo.md)
- [실제 검증 근거](simulation/evidence/2026-11-02/README.md)

첫 좌회전 전 출발 → 북쪽 직진차 관측 후 양보 → 오토바이 추월 대응 → 차로 변경 대응 → 가려진 어린이 대응·재출발 → T자 신호 대기·출발 → 내리막 → 차량 사이 전진 진입·짧은 후진 정렬 주차를 같은 A로 연결했습니다.

11월2일에는 주차 전 연결을 부드럽게 하고, 실제 T자 신호등3개·추월 후 가속·북쪽 차량의 관측 순서를 보완했습니다. 시작 보도 위에 겹치던 건물을 옮기고 내리막 주변 상가를 추가했으며 마지막 주차 구간 왼쪽 건물 사이 간격을 확보했습니다.

최신 원래 PC 시험은 **141.97초 / 오류·충돌0 / 전체 검사 통과**입니다. 북쪽 차 첫관측3.200초, A첫정지3.933초로 실제 관측이 먼저였습니다. 코드 회귀81개도 통과했습니다. 최신 설정의 어린이 비출현 비교와 팀원 PC 실제 실행은 아직 확인하지 않았습니다.

기존 환경을 준비했다면 터미널 A에서 CARLA 서버를 켜고, 터미널 B에서 아래 순서로 실행합니다.

```bash
cd simulation
bash run_demo.sh check-server
bash run_demo.sh prepare-signal
bash run_demo.sh signal
bash run_demo.sh verify-arrival results/실제생성된결과폴더
```

CARLA 서버/API0.9.15, Python3.10, Ubuntu22.04에서 검증했습니다. CARLA 본체·가상환경·다운로드·개인 인증키는 공유하지 않습니다. 팀원 PC에 맞춰 설명서대로 별도 준비합니다. 신호는 CARLA API 상태를 사용하며 카메라 인식이 아닙니다. 30Hz 설정은 모든 프레임에서30FPS나 일반적인 안전 성공률을 보장한다는 뜻이 아닙니다.

## 예전 기록 보존

루트의 기존 scripts/configs/evidence는10월4일 당시 자료입니다. 신규 실행은 반드시 `simulation/`에서 시작하세요. 이전11월1일 공유본과11월2일 수정본은 날짜별 기록과 Git 이력으로 구별합니다. v14의 주차 접근 점군 변수 오류는 수정했으며 과거 해당 판단을 최신 검증 근거로 쓰지 않습니다.

- [11월1일 공유본](https://github.com/gugguqp-sketch/gugguqp/tree/77819f2e075e724545966d032c83ce7aa7dc8ff1)
- [10월4일 버전](https://github.com/gugguqp-sketch/gugguqp/tree/2e026b1)
- [당시 README 원문](archive/2026-10-04/README.original.md)

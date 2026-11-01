# 현재 개발 상태 — 2026-11-02

CARLA0.9.15 실행 중. 사용자는 재개 후 T자 신호 시연을 승인했고, 이후 북쪽 차량 관측 순서·보도 침범·건물 간격까지 수정했고, 마지막 요청은 오늘 내용을 GitHub에 공유하는 것이다. 주차는 좋다고 확인했으므로 별도 요청 없이 경로/제어를 다시 바꾸지 않는다.

최신 로컬 시연: `configs/yongam/complete-signal-v7.json`, 맵 `maps/yongam-parking-v3/yongam_signal_map.xodr`, 배경 `maps/yongam-parking-v3/korean-shops-signal-v4.json`. 재생 `bash run_demo.sh signal`. 맵을 새로 준비할 때만 `bash run_demo.sh prepare-signal`. 전체 검증은 `bash run_demo.sh verify-arrival 결과폴더`. 설명은 `docs/T910_SIGNAL_DEMO.md`.

v7 실제 시험 `results/complete-signal-20261102-07`: 전체143.27초, 충돌/오류0, 기존 위험 대응·M 정상 북쪽 차로·T910 적색 정지/녹색 재출발·내리막·차량 사이 주차 및 관측순서 검사통과(`verified-entry-arrival.json`). 북쪽 차량 첫관측3.167초/A속도2.685m/s → 첫정지3.933초. 일반 라이다128,000points/s, C/B 출발3초 앞당김/시작 위치16m 전진. M측방 이동길이6.5m로정지A옆여유확보. M복귀구간 최고24.69km/h, 완전 통과 차체 간격2m 후에만 가속. 회귀81개통과. 최종 배경v4 전체 재주행 `results/complete-signal-20261102-08`도 141.97초/오류0/충돌0, `verified-entry-arrival.json` 전체통과. 이08이 최신 실제 성공 근거다.

배경 `results/scene-signal-20261102-06`:350개 객체, 차도 중첩 없음. 시작 보도 침범은 x이동만으로 안됐고 남쪽 상가y57→53/y40→35로 고쳐 실제 전체바닥0.3m여유 격자 중첩0. 동서 시작 보도 y64의 네 곳에서 실제15cm 표면 확인(`scene-signal-20261102-05/east-west-sidewalk-audit.json`). 내리막 외측2개/주차쪽 뒤 빈땅2개 새상가. 주차 왼쪽 상가 크기75%, 최단 건물간격3.485~5.622m(외곽7개 검사). `parking-left-gap-audit.json`/`parking-left-spacing.png` 확인. 코너최신`corner-signal-20261102-05`. 신호등은 실제3개 native 객체. A는 지도 정지선과CARLA 신호 API 상태를 사용하며 영상 인식/무선 통신은 아님. 기존 중앙 교차로는 비신호 유지. 상세 기록은 `docs/progress.md`.

## 직전 GitHub 공유 이력

실제 업로드: https://github.com/gugguqp-sketch/gugguqp
main 커밋: 77819f2e075e724545966d032c83ce7aa7dc8ff1
최신 폴더: simulation/
Git 작업 clone: /home/jm8973/autonomous-driving-sim/deliverables/github-publish-20261101
현재 소스 작업 루트와 Git clone은 별개다. 다음 수정 후 위 clone의 simulation과 동기화하여 커밋해야 한다. 원래 소스 루트에서 무심코 git add . 하지 않는다.

원격에 공유된 것은11월1일v14/배경v13 스냅샷이다. 이번11월2일 공유 대상으로 위 최신 설정·근거를 준비했다. 실제 게시 커밋은 원격 Git 기록으로 확인한다. 날짜별 기록과 팀원Ubuntu설명서가 원격에 있다. 로컬백업ZIP은deliverables/team-share-20261101-03. SSH키는이미NJM521595에등록되어있었고사용자가직접잠금을해제하여업로드했다. 개인키/암호변경이나공유는하지않았다.

팀원은자기Ubuntu/Python3.10환경과CARLA0.9.15를준비하고simulation/docs/TEAM_UBUNTU_SETUP.md대로진행한다. 팀원PC실주행은아직검증하지않았다.

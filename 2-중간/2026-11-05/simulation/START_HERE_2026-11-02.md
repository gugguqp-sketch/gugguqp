# 2026-11-02 팀 공유 시작 안내

GitHub의 `2-중간/2026-11-05/simulation/`이 최신 실행본이다. 날짜별 변경은 `CHANGELOG.md`와 `docs/history/2026-11-02.md`에 있다. ZIP으로 받았다면 `autonomous-driving-sim/` 폴더로 들어간다.

1. `docs/TEAM_UBUNTU_SETUP.md`에 따라 Ubuntu22.04/Python3.10/CARLA 서버·API0.9.15를 준비한다. CARLA 본체와 개인 가상환경은 공유 파일에 포함하지 않는다.
2. 프로젝트 폴더에서 `bash run_demo.sh check`로 필수 파일을 확인한다.
3. 터미널 A에서 `CARLA_ROOT`를 지정한 뒤 `bash run_demo.sh server`로 서버를 켠다.
4. 터미널 B에서 `bash run_demo.sh prepare-signal`로 최신 맵과 배경을 불러온다. 완료될 때까지 기다린다.
5. `bash run_demo.sh signal`로 전체 시연을 실행한다.
6. 실제 생성된 결과 폴더를 사용해 `bash run_demo.sh verify-arrival results/결과폴더`로 검사한다.

최신 시연은 북쪽 직진차 관측 후 양보 → 오토바이 추월 대응 → 주황차 차로 변경 대응 → 어린이 돌발 출현·보도 복귀 → T자 신호 대기·출발 → 내리막 → 전진 진입·짧은 후진 정렬 주차다. 실제 최신 원래 PC 시험은141.97초/충돌·오류0/전체 검사 통과였다. 팀원 PC 실행 성공을 미리 보장하는 수치는 아니다.

`prepare`, `demo`, `empty`, `intro`는 이전11월1일 재생용 명령이다. 최신 신호 시연에는 위 `prepare-signal`, `signal`을 사용한다. 이전 맵과 신호 맵을 혼용하면 맵 확인 오류가 난다.

저장소가 비공개라면 자기 GitHub 계정으로 접근 권한을 받아야 한다. 다른 사람의 SSH 개인키나 비밀번호를 전달받을 필요 없다.

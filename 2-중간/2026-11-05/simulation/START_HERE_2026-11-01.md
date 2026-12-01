# 2026-11-01 팀 공유 시작 안내

함께 올린 `carla-team-2026-11-01.zip`이 현재 실행 파일 묶음이다. 예전 GitHub 코드와 달리 최신 용암 맵·센서·오토바이·어린이·내리막·전진주차와 짧은 후진 정렬까지 들어 있다.

1. ZIP 파일을 내려받고 Ubuntu에서 압축을 푼다.
2. 압축 안 `autonomous-driving-sim/README.md`를 읽는다.
3. `autonomous-driving-sim/docs/TEAM_UBUNTU_SETUP.md` 순서대로 CARLA0.9.15와 전용 Python3.10 환경을 준비한다.
4. 같은 폴더에서 `bash run_demo.sh check`를 실행한다.
5. 설명서대로 서버를 켜고 `prepare`, `demo`를 실행한다.

날짜별 작업은 ZIP 안 `CHANGELOG.md`와 `docs/history/`에 있다. 실제 검증 기록은 `evidence/`에 있다. CARLA 본체19GB·다운로드·개인 가상환경·인증키는 포함하지 않는다.

출현138.03초/비출현133.43초의 실제 두 고정 조건 전체 통과 기록을 포함한다. 팀원 PC에서 돌린 결과는 별도로 저장하고 검증한다. 새 실행 결과가 evidence의 원래 성공과 같다고 미리 가정하지 않는다.

가능하면 다음에는 `simulation/` 아래의 개별 코드로도 게시해 Git 변경 비교를 한다. ZIP은 SSH 암호를 모르는 상태에서도 웹으로 공유할 수 있게 준비한 대안이다.

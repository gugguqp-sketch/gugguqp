# 1-초기 (9월 ~ 10월 8일)

CARLA 환경 준비, 기본 맵 주행·정지선, T자·십자 교차로, 비신호 교차로 두 차량 양보까지입니다.

- 이 단계 목차: [코드](../CODE.md#초기) · [실행 기록](../RUN_LOGS.md#초기) · [이슈](../ISSUES.md#초기)
- 다른 단계: [1-초기](../1-초기/README.md) · [2-중간](../2-중간/README.md) · [3-최종](../3-최종/README.md) · [첫 화면](../README.md)
- 9월 첫 주행 시험(단일 차량·정지선·T자) 코드와 기록은 중간 단계 [simulation](../2-중간/2026-11-05/simulation/README.md) 묶음 안의 `scripts/`, `docs/`, `docs/history/`에 함께 들어 있습니다.

## 날짜별 파일

날짜는 파일을 만든(전달한) 날입니다. `.zip`은 그날 팀원에게 전달한 바뀐 파일 묶음입니다. 크기는 처음 올릴 때 기준입니다.

### 2026-10-04 · 교차로 양보 시험 공유본

처음 GitHub에 올린 코드와 실행 기록입니다(예전에는 저장소 맨 위에 있던 `scripts/`·`configs/`·`evidence/`).

- [README.md](2026-10-04/README.md) · 당시 설명서: 파일별 역할, 실행 전제, 한계
- [scripts/](2026-10-04/scripts/) · [configs/cross_turn/](2026-10-04/configs/cross_turn/) · Town04 십자 교차로 A 좌회전·B 우회전 동시 접근, 상대 확인 후 정지, 양보 합의
- [evidence/](2026-10-04/evidence/) · encounter-01(성공), yield-01·02(실패), 서버 로그
- [docs/STATUS.md](2026-10-04/docs/STATUS.md) · [docs/PRESENTATION_FACTS.md](2026-10-04/docs/PRESENTATION_FACTS.md) · 검증 상태, 발표 참고
- [SHA256SUMS.txt](2026-10-04/SHA256SUMS.txt) · [requirements.txt](2026-10-04/requirements.txt) · 공유 당시 파일 확인값과 패키지. 이 폴더에서 `sha256sum -c SHA256SUMS.txt`로 확인하면 42개 중 39개가 맞습니다. `AGENTS.md`·`.gitignore`는 저장소 맨 위에 있고, `docs/PRESENTATION_FACTS.md`는 12월 1일에 고쳐서 값이 다릅니다.
- 실행은 이 폴더에서: `.venv-carla/bin/python -B scripts/cross_turn_encounter_trial.py --plan configs/cross_turn/plan.json --output results/encounter-001`
- 이날 계획 발표 PPT는 저장소에 없습니다.

### 2026-10-07

- [melon-musk-github-setup.zip](2026-10-07/melon-musk-github-setup.zip) · 0.0 MB · GitHub 이슈 양식·.gitignore

# CARLA 자율주행 팀 프로젝트

## 최신 실행본 — 2026-11-01

**현재 코드는 [simulation/](simulation/)에 있습니다.** 처음 받는 팀원은 [Ubuntu 설치·실행 안내](simulation/docs/TEAM_UBUNTU_SETUP.md)부터 읽어주세요.

- [날짜별 개발 요약](simulation/CHANGELOG.md)
- [날짜별 상세 작업 기록](simulation/docs/history/README.md)
- [현재 시연·범위](simulation/README.md)
- [검증 근거](simulation/evidence/README.md)
- [GitHub 공유 방법](simulation/docs/GITHUB_SHARING.md)

첫 좌회전 전 출발 → 교차로 양보 → 오토바이 추월 대응 → 차로 변경 대응 → 가려진 어린이 대응·재출발 → 내리막 → 전진 갓길 진입·약1m 후진 정렬을 같은 A로 연결했습니다.

| 실제 고정 조건 | 전체 시간 | 판정 |
|---|---:|---|
| 어린이 출현 | 138.03초 | 전체 기준 통과 |
| 어린이 비출현 | 133.43초 | 전체 기준 통과 |

CARLA 서버/API0.9.15, Python3.10, Ubuntu22.04에서 검증했습니다. CARLA 본체·가상환경·다운로드·개인 인증키는 공유하지 않습니다. 팀원 PC에 맞춰 설명서대로 별도 준비합니다. 30Hz 제어 설정은 모든 프레임에서30FPS나 일반적인 안전 성공률을 보장한다는 뜻이 아닙니다.

## 예전 기록 보존

루트의 기존 scripts/configs/evidence는10월4일 당시 자료이며 현재 실행 대상으로 혼동하지 마세요. 기존 파일은 삭제하지 않았습니다. 당시에는 전체 통과가 미완성이었습니다.

- [10월4일 버전 전체](https://github.com/gugguqp-sketch/gugguqp/tree/2e026b1)
- [당시 README 원문 사본](archive/2026-10-04/README.original.md)

신규 실행은 반드시 `cd simulation` 후 시작하세요.

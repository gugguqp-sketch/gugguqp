# 공유한 실제 검증 근거

최신 근거는 [2026-11-02](2026-11-02/README.md)다. 전체141.97초/관측 후 정지·신호·주차까지 검사 통과 원본을 포함한다.

## 이전11월1일 기록 보존

아래 두 조건은 당시의 사본이다. 이후 v14 주차 접근 점군 변수가 차체 표본으로 덮어써지는 오류를 발견·수정했다. 과거 해당 점군 판단의 완성 검증으로 쓰지 않는다. 최신 설정의 비출현 비교는 아직 재실행하지 않았다.

2026-11-01의 최신 출현/비출현 두 고정 조건 원본을 복사했다. CSV/추적/평가/실행 코드/설정/정리 기록을 포함한다. 원본은 로컬 results에 그대로 보존한다. 과거817MB 전체 원본은 포함하지 않는다. 과거 문서의 results 링크 중 일부는 원래 PC의 기록을 가리킨다.

- `2026-11-01/complete-20261101-18/verified-parallel.json`: 전체 true,138.03초
- `2026-11-01/complete-none-20261101-07/verified-parallel.json`: 전체 true,133.43초

CARLA를 켜지 않고 저장 기록을 다시 검증할 수 있다:

```bash
.venv-carla/bin/python -B scripts/verify_yongam_parallel.py evidence/2026-11-01/complete-20261101-18
.venv-carla/bin/python -B scripts/verify_yongam_parallel.py evidence/2026-11-01/complete-none-20261101-07
```

출현 조건의 알려진 보행 경사로 지지접촉2건은 support_contacts에 별도 기록한다. 차량/보행자 간 충돌과 구별했다. 같은 seed에서 여러 번 통과했다고 일반적인 통계 성공률로 보고하지 않는다.

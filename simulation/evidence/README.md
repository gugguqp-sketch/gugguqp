# 공유한 실제 검증 근거

2026-11-01의 최신 출현/비출현 두 고정 조건 원본을 복사했다. CSV/추적/평가/실행 코드/설정/정리 기록을 포함한다. 원본은 로컬 results에 그대로 보존한다. 과거817MB 전체 원본은 포함하지 않는다. 과거 문서의 results 링크 중 일부는 원래 PC의 기록을 가리킨다.

- `2026-11-01/complete-20261101-18/verified-parallel.json`: 전체 true,138.03초
- `2026-11-01/complete-none-20261101-07/verified-parallel.json`: 전체 true,133.43초

CARLA를 켜지 않고 저장 기록을 다시 검증할 수 있다:

```bash
.venv-carla/bin/python -B scripts/verify_yongam_parallel.py evidence/2026-11-01/complete-20261101-18
.venv-carla/bin/python -B scripts/verify_yongam_parallel.py evidence/2026-11-01/complete-none-20261101-07
```

출현 조건의 알려진 보행 경사로 지지접촉2건은 support_contacts에 별도 기록한다. 차량/보행자 간 충돌과 구별했다. 같은 seed에서 여러 번 통과했다고 일반적인 통계 성공률로 보고하지 않는다.

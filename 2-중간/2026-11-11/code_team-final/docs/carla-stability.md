# CARLA 반복 종료 원인 점검과 정리 순서 수정 — 2026-10-31

시험 종료 뒤 CARLA가 Signal11/종료139로 꺼지는 문제를 확인했다. 최근3개 네이티브 오류 주소를 설치 패키지의 debug 파일로 해석하면 `UTaggedComponent::CreateSceneProxy(USkeletalMeshComponent*)` 및 `FSkeletalMeshSceneProxy` 생성 경로다. 오류 위치는 확인했지만 그래픽 드라이버나 RAM 부족을 원인으로 확정하지 않는다.

기존 실행기는 센서와 오토바이/차량이 남아 있는 동안 먼저 동기식 모드를 해제했다. 그 뒤 객체를 하나씩 제거했다. 수정한 `scripts/carla_trial_cleanup.py`는 다음 순서다.

1. 소유 센서 수신 중지 후 동기식 프레임 완료.
2. 센서 배치 제거와 새 프레임에서 부재 확인.
3. 소유 차량·보행자 배치 제거와 부재 확인.
4. 남은 렌더 갱신 프레임을 진행하고 모든 소유 객체 부재 확인.
5. 마지막으로 원래 월드 설정 복원, 이후 서버 응답 확인.

배경 객체를 삭제하거나 충돌 검사를 생략하는 변경은 아니다. 시스템 설치·CARLA 바이너리 변경·드라이버 변경·업그레이드는 하지 않았다. 이는 기존 미리 빌드된0.9.15의 렌더 오류를 피하는 클라이언트 정리 순서 변경이며 엔진 소스 자체를 수정한 것은 아니다.

근거 파일은 `results/carla-crash-audit-20261031/native-crash-stacks.json`, `symbolized-diagnosis.txt`다. 내부 렌더 태그 코드의 역할은 [공식0.9.15 TaggedComponent.cpp](https://raw.githubusercontent.com/carla-simulator/carla/0.9.15/Unreal/CarlaUE4/Plugins/Carla/Source/Carla/Game/TaggedComponent.cpp)도 확인했다. 해당 버전 이슈를 다른 환경의 증상만으로 같은 원인이라고 단정하지 않았다.

실제 검증은 동일 서버에서 진행했다.

- `cleanup-repeat-01`: M/차량/라이다/충돌 센서 생성·주행·정리3회. 각 회차 설정/객체 목록 복원 및 복원 뒤3초의 새 프레임/서버 생존 확인.
- `full-trial-01`, `full-trial-02`: 동일한 전체 주행을 서버 재시작 없이 연속 실행, 둘 다 종료0·오류0·충돌0·23객체 정리·월드 설정/객체 목록 복원. 각 시험의 `cleanup-stages.json`에 전후 단계·프레임 저장.
- 각 전체 주행은 초입 센서 양보→M 센서 정지/통과 확인→B 연속 차로 변경 중 A의 센서 감속→종료 구간 도달까지 확인했다. M은 C가 지나가면 추월하며 B는 A를 기다리는 조건이 없다.
- 고정 조건에서 확인한 결과이며 모든 환경/무제한 시간의 무결함을 보장하지 않는다. 예전 실패 기록은 보존한다.

현재 검증된 전체 주행 명령:

```bash
.venv-carla/bin/python -B scripts/yongam_sensor_entry_trial.py --config configs/yongam/sensor-entry-v4.json --output results/새로운-시험-폴더
```

추가 RGB 촬영 센서는 최신 전체 시험에서는 제외했지만 기본 CARLA 창·뒤쪽 시점과 일반 라이다/충돌 센서는 유지했다. 이후 어린이 가림 평가에서는 RGB+Semantic LiDAR를 다시 사용해 정리 후 서버 생존을 별도로 확인하고 있다. 어린이 구현 결과는 별도 진행 기록을 따른다.

# 어린이 무단횡단 선택 시나리오 (2026-11-10, CARLA 미검증)

## 무엇이 바뀌나

| | 기존 `signal-fast` (v10-rear) | 새 `signal-fast-cross` (v11-cross) |
|---|---|---|
| 어린이 움직임 | 정차 밴 뒤에서 나와 A 차로 안(y −1.85)에서 멈춤 → 0.4 초 차를 봄 → 원래 보도(y −7.2)로 돌아감 | 정차 밴 뒤에서 뛰어나와 A 차로 안(y −1.85)에서 **당황해 1.2 초 멈칫하며 차(A) 쪽으로 몸을 돌려 쳐다봄**(약 0.3 초에 돌아봄) → 다시 같은 속도(3.5 m/s)로 중앙선을 넘어 **반대편(북쪽) 보도 y 7.2** 까지 건넘 |
| A 정지 | 라이다로 횡단 물체 관측 → 급정지 (같음) | 같음 |
| A 재출발 조건 | 그 물체가 **원래 보도로 돌아간 것**을 라이다로 확인 + 0.2 초 | 그 물체가 **A 차로를 완전히 벗어나 맞은편 차로(몸 아래쪽 끝 y > 0.45)로 계속 멀어지는 것**을 라이다로 확인 + 0.2 초 |
| 경사로(연석) | 남쪽 보도 1개 | 남쪽 + 북쪽 보도(180도 돌려 같은 경사로) |

- 기본 `signal`(v29)·`signal-fast`(v10-rear)는 바뀌지 않습니다. 설정 `walker.mode` 가 `"cross"` 일 때만 동작합니다.
- A 는 지금처럼 일반 라이다 후보만 봅니다. 어린이 정답 위치·출발 시각을 A 에 넘기지 않습니다.

## 실행

```bash
bash run_demo.sh prepare-signal
bash run_demo.sh signal-fast-cross
```

검사(주행 뒤): `bash run_demo.sh verify-stopline results/실제생성된결과폴더`

## 설정 값 (`configs/yongam/complete-signal-flow-fast-v11-cross.json`, walker 만 다름)

- `mode: "cross"` 무단횡단 선택
- `freeze_y: -1.85`, `freeze_s: 1.2` 차 앞에서 당황해 멈추는 위치와 시간. `freeze_s` 를 0 으로 하면 멈추지 않고 바로 건넘
- `freeze_look: true`, `look_turn_deg_s: 300` 멈칫하는 동안 차 쪽으로 몸을 돌림. 초당 300 도까지(사람이 고개·몸 돌리는 정도). false 면 앞만 보고 멈춤
- `cross_y: 7.2` 어린이가 서는 반대편 보도 위치(연석 y 6.6 너머, 원래 쪽 −7.2 와 대칭)
- `opposite_release_y: 0.45` A 해제 기준선. A 차로는 y −3.3~0, A 차체 왼쪽 끝 약 y −0.7 → 해제 순간 A 차체와 약 1.15 m 이상 떨어짐
- `look_s`·`return_*` 는 cross 모드에서 쓰지 않음

## 바뀐 파일

| 파일 | 내용 |
|---|---|
| `scripts/yongam_pedestrian_guard.py` | `RetreatGuard` 에 선택 인자 `opposite_release_y`. 지정 때만 "맞은편 차로로 멀어짐(vy>0.2)" 도 해제 근거, 맞은편 차로에 이미 있는 물체로 새 정지는 안 함. 기본 None → 기존 그대로 |
| `scripts/yongam_complete_trial.py` | cross 모드: 북쪽 경사로 생성, 어린이 차로 안 멈춤(FREEZE 단계)·다시 직진·y 7.2 에서 정지, 중앙선 넘은 시각 기록, 경사로 접촉 분류에 북쪽 경사로 포함 |
| `scripts/verify_yongam_retreat.py` | cross 모드일 때 "중앙선 안 넘음·원래 보도 복귀·복귀 관측·복귀 뒤 재출발" 4개 기준을 "반대편 보도 도착·건너감 관측·차로 벗어난 뒤 재출발" 3개로 바꿈. freeze_s>0 이면 "A 가 서 있는 동안 어린이가 차로 안에서 멈춤" 추가 |
| `configs/yongam/complete-signal-flow-fast-v11-cross.json` | 새 설정 (v10-rear 복사 + walker 3개 값) |
| `run_demo.sh` | `signal-fast-cross` 명령 추가 |
| `scripts/yongam_walker_look.py` | 새 파일. 차 쪽 방향 계산·돌리는 속도 제한(계산만) |
| `scripts/test_yongam_cross_walker.py` | CARLA 없는 검사 7개 |

## 확인한 것 / 못 한 것

**확인 (CARLA 없이)**
- 3.5 m/s 로 건너는 가상 라이다 궤적(y 3.3 밖 잘림 포함): 정지 → 어린이 중심 y 약 1.45 에서 재출발. 해제 확인→재출발 0.2 초 (팀 검사 범위 0.19~0.35 s 안).
- 차로 안에서 1.2 초 멈춤을 넣은 궤적: 멈춘 동안 A 정지 유지, 다시 건너가 중심 y 약 1.57 에서 재출발.
- 맞은편 차로에 멈춰 선 물체로는 해제하지 않음.
- 기본 가드는 여전히 맞은편 쪽으로 가도 해제하지 않음(기존 검사 포함 22개 통과).
- 검사 스크립트: 최신 결과(ped-rear-fast-20261110-04) 재검사 기준·결과 동일, cross 분기는 가짜 데이터로 동작 확인.

**못 함**
- 실제 CARLA 주행. 멈칫 때 몸 돌리기는 보행자 방향을 직접 바꾸는(set_transform) 방식이라, CARLA 에서 자연스러워 보이는지는 화면으로 확인 필요(고개만 돌리는 뼈대 제어는 쓰지 않음). 북쪽 경사로 위치·방향이 맞는지(180도 회전), 어린이가 북쪽 연석을 실제로 올라가는지, 어린이 최소 간격 0.3 m 기준을 지키는지.
- 같은 시각 서쪽 도로 북쪽 차로에 다른 차는 최신 결과 기록상 없었음(기록 확인). 다른 조건에서는 미확인.

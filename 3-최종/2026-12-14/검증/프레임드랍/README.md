# 교차로~보행자 구간 프레임 드랍 원인과 해결 (2026-12-14)

## 증상
수동 시연(`demo-cross-truck-parking`, 시뮬레이션 20 Hz)에서 출발부터 교차로를 지나 밴 앞 보행자 구간까지 화면이 끊김. 주차 구간은 정상.

## 원인 (측정으로 확인)
| 구간 | 틱 간격 중앙값 | 비고 |
|---|---|---|
| 출발~보행자 구간(합성 눈 필터 사용) | 86~99 ms (초당 약 10장) | 거의 모든 틱이 50 ms 초과 |
| 주차 구간(눈 필터 없음) | 50.1 ms | 실시간 |

1. **합성 눈 필터가 느린 순수 Python 경로로 돌고 있었음(틱당 약 70 ms).** `run_demo.sh`는 트럭 장면에서 numpy·scipy 고속 경로(`classic-fast`)를 자동으로 켜도록 되어 있으나, CARLA 가상환경에 **scipy가 없어** 경고 없이 느린 경로로 내려감(기록 `indexed_radius: false`). `requirements.txt`에도 scipy가 없었음.
2. 1을 해결한 뒤 남은 초과분(틱 약 58 ms)은 **CARLA 서버 대기**: `client.apply_batch_sync`가 틱당 약 20 ms 서버를 기다림(측정 `input_profile.csv`). 서버가 매 틱 관전 화면과 보행자 창 카메라(640×360, 발표 설정에서 매 틱 렌더링)를 함께 그림. 이 PC에는 NVIDIA GPU가 없음.

## 해결과 검증 (CARLA 실제 실행, 입력당 1회)
| 조치 | 틱 간격 중앙값 | 55 ms 초과 틱 | 눈 필터 | 판단 결과 |
|---|---|---|---|---|
| 기존(느린 필터) | 88.7~95.2 ms | 거의 전부 | 69~71 ms | – |
| ① scipy 설치 → 고속 필터 자동 사용 | 57.6~57.9 ms | 304/380 | 12.3 ms | **D14·D12 모두 기존과 소수점 끝자리까지 동일** |
| ① + ② 보행자 창 카메라 10 Hz(`WALKER_CAMERA_TICK=0.1`) | **50.1 ms** | **12/380** | 12 ms | D12 기존과 동일 |

- 오프라인 확인: 합성 패킷 12개(적응형 필터 포함)에서 느린 경로와 고속 경로의 남긴 점·버린 점·집계가 완전히 같음. 처리 시간 51.8 → 15.3 ms.
- ①은 코드 변경 없음(가상환경에 `scipy==1.15.3` 설치, numpy 1.26.4 그대로).
- ②는 보행자 창 화면만 초당 10장으로 줄어듦(관전 화면·LiDAR·판단은 20 Hz 그대로). **트럭 시연(`demo-cross-truck`, `demo-cross-truck-parking`)의 기본값으로 적용**(`WALKER_CAMERA_TICK=0`이면 예전처럼 매 틱).
- 기본값 적용 확인: 환경변수 없이 D14 실행 → 틱 중앙값 50.09 ms, 판단 결과 12/13과 끝자리까지 동일(0.4956269 m, 추적 ID 291/311).

## 12/14 복사본 변경
- `requirements.txt`: numpy, scipy 추가
- `run_demo.sh`: scipy가 없어 느린 경로로 떨어질 때 경고 출력(동작 동일)
- `scripts/yongam_walker_native.py`: `WALKER_CAMERA_TICK` 환경변수 지원
- `run_demo.sh`: 트럭 시연에서 `WALKER_CAMERA_TICK` 기본 0.1초(10 Hz)
- `scripts/yongam_busy_intersection.py`: `PROFILE_INPUT=1`일 때만 `input_profile.csv` 기록(측정 전용)

## 한계
- 이 PC 한 대에서 측정. 다른 PC(팀원·발표장)는 scipy 설치 여부와 GPU에 따라 다름.
- 직접 조작(GTK 창 입력) 시연에서 체감은 확인하지 않음(자동 입력 회차로 측정).

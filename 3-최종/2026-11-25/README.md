# 용암 교차로 · 수동 보행자와 구간 검증

<!-- 상태 카드: 3-최종/README.md 의 폴더 상태 표와 맞춘다 -->
> **2026-11-25** · 상태: 이전 판 · 작성: NJM · 실패 기준: README 본문 참고  
> 최신 시연: [2026-12-16/신호연동_통합시연](../2026-12-16/신호연동_통합시연/README.md) · 전체 목록: [3-최종/README.md](../README.md)

CARLA 0.9.15, Python 3.10, Ubuntu에서 개발한 실행 코드와 검증 자료입니다.

1. **교차로 위험 대응** — 일반 LiDAR 점군에서 후보를 추적하고, 자기 차량의 예정 경로와 겹치는 위험에 감속·정지·재출발로 대응했습니다.
2. **연속 주행 개선** — 추월 후 좌회전 재개와 직선 가속을 조정하고, 옆 차로의 선이 잘못 선택된 카메라 조향을 거르는 조건을 추가했습니다. 주차 후진 전환 대기도 줄였습니다. 11월 12일 고정 시연의 실제 주행 기록은 충돌과 실행 오류 없이 주차까지 완료했습니다.
3. **수동 보행자** — 정차 차량 뒤와 교차로 횡단보도에 각각 보행자를 배치했습니다. Firefox의 보행자 창에서 숫자 키로 대상을 선택하고 방향키로 현재 화면 기준 이동을 제어합니다. 마우스 왼쪽 드래그로 각 보행자의 추적 카메라를 회전합니다. 자율차의 위험 판단에는 보행자 조작 입력을 전달하지 않습니다.
4. **구간 단위 검증** — 외곽 출발과 주차를 생략한 교차로 시험과, 위치별 보행자 시험을 추가했습니다. 시험별 실측값을 CSV로 저장하고, 반복 주행의 각 점과 조건별 중앙값을 그래프로 표시합니다.

조향은 지도 경로를 기본으로 사용하며, 서쪽 도로 지정 구간에서는 유효한 카메라 차선 관측을 조향에 사용합니다. 위험 판단에는 일반 LiDAR를 사용합니다. LiDAR 차선 검출과 카메라 신호등 판독은 현재 실행 범위 밖입니다.

## 재현

이 폴더에서 CARLA 0.9.15 서버를 실행하고 용암 맵을 준비합니다. `DEMO_PYTHON`에는 `requirements.txt`의 CARLA API를 설치한 Python 실행 파일을 지정합니다.

```bash
export DEMO_PYTHON=/path/to/venv/bin/python
bash run_demo.sh check-server
bash run_demo.sh prepare-signal
```

수동 통합 시연 또는 짧은 후방 오토바이 시험 중 하나를 실행합니다. 출력은 매번 새 폴더를 사용합니다.

```bash
"$DEMO_PYTHON" -B scripts/yongam_complete_trial.py \
  --config configs/yongam/complete-signal-flow-manual-walker.json \
  --output "results/manual-$(date +%s)"

"$DEMO_PYTHON" -B scripts/yongam_complete_trial.py \
  --config configs/yongam/evaluation-intersection-rear-80.json \
  --output "results/section-rear-$(date +%s)"
```

수동 모드의 보행자 화면은 `http://127.0.0.1:8767/walker`입니다. 위치 하나만 검증하려면 아래 명령에서 `crosswalk` 또는 `west`를 선택합니다.

```bash
"$DEMO_PYTHON" -B scripts/random_pedestrian_trial.py \
  --manual crosswalk --output "results/manual-section-$(date +%s)"
```

별도 터미널에서 `bash run_demo.sh monitor`를 실행하면 `http://127.0.0.1:8765`에서 LiDAR 점군과 제동 판단을 확인할 수 있습니다. 짧은 오토바이 시험을 다시 그래프로 만들려면 `python3 scripts/plot_yongam_section.py results/graphs results/section-rear-*`를 실행합니다.

## 검증 자료

- [오토바이 실측 CSV](evidence/measurements.csv)와 [속도·간격 그래프](evidence/01-speed-gap.svg). 같은 출발 조건에서 후방 오토바이 1대를 사용하고, 목표 속도 60·70·80km/h를 각 2회 시험했습니다. 실측 최고 속도는 57.53·68.09·79.59km/h, A–M 최소 차체 간격은 0.455·0.434·0.297m였습니다. 6회 모두 충돌 이벤트 없이 0.5m 시험 기준에서 중단됐습니다.
- [수동 보행자 구간 검사](evidence/manual-pedestrian.json). 브라우저와 같은 입력 경로로 보행 명령을 넣었습니다. 교차로 시험은 간격 기준에서 중단됐습니다. 서쪽 시험은 자율차가 구간을 완료했고 보행자 횡단 완료 기준은 충족하지 못했습니다.
- 관측 공백 분석은 최초 가시 시점과 첫 반사점을 유효하게 짝지을 수 있어야 합니다. 이번 기록의 해당 값은 CSV에서 공란으로 표시했습니다. 북쪽 트럭 가림과 110km/h 조건은 이번 반복 결과의 범위에 포함되지 않습니다.

## 같은 날 추가: 교차로 혼합 교통 시험

- [④ 교차로 혼합 교통(오토바이 유형 무작위·차량 8~10대·신호 순서)](truck-4-mixed-traffic/README.md)

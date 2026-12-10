# 2026-12-10 LiDAR 발표 시연 보완

- [시연 코드](lidar-fusion/)와 [CARLA 검증 기록](lidar-fusion/evidence/2026-12-10/README.md)
- [발표 PPT · 상용 LiDAR 5종 설명 보강](presentation/LiDAR_최종발표_2026-12-07_상용제품_설명보강.pptx). 12월 7일의 제품별 설명 수정본입니다. 12월 10일 주행 비교 수치는 아래 검증 기록에 있습니다.

## 실행 순서

CARLA 0.9.15 서버를 실행한 뒤 이 폴더의 `lidar-fusion/`에서 용암 교차로를 준비합니다. 처음 설치하는 PC는 [Ubuntu 준비 안내](lidar-fusion/docs/TEAM_UBUNTU_SETUP.md)를 참고합니다. 기존 Python 환경을 쓸 경우 `DEMO_PYTHON`에 그 환경의 Python 경로를 설정합니다.

```bash
bash run_demo.sh prepare-signal
```

모니터는 별도 터미널에서 실행한 뒤 브라우저에서 `http://127.0.0.1:8765/demo`를 엽니다.

```bash
bash run_demo.sh monitor --port 8765
```

시연 터미널에서 아래 명령을 실행합니다. 물리는 20Hz, LiDAR는 64채널·10Hz 회전으로 동작합니다.

```bash
DEMO_SIM_HZ=20 ROAD_OCCUPANCY=1 bash run_demo.sh demo-cross-truck hybrid 72 7
```

보행자 창에서 **Enter**는 자율차 출발, **Space**는 오토바이 출발입니다. 좌회전 뒤 밴 앞에서 방향키로 보행자를 조작합니다.

## 바뀐 동작과 표시

- 트럭이 맞은편 도로를 가리면 교차 구간에 닿기 전부터 감속합니다. 저속 구간에서 관성으로 속도를 줄여 제동 명령을 넣을 때 생기던 급격한 속도 하락을 줄였습니다.
- 흩어진 추적 후보도 최근 관측 위치와 이동 방향을 이어 붙여 통과를 확인합니다. 경로 위험이 해소되면 좌회전 목표 속도를 회복합니다. 경로가 겹칠 것으로 판단되면 기존 제동이 동작합니다.
- CARLA의 **노란 경로선**은 가림 감속, **노란 박스**는 LiDAR로 관측한 접근 물체, **분홍 박스**는 위험 후보입니다. 브라우저 상단에도 같은 단계가 글자로 표시됩니다.
- 브라우저 그래프는 차 앞 2.6~12m의 경로 격자에서 최근 LiDAR 관측 근거가 없는 칸의 비율을 시간에 따라 보여줍니다. 통합 수동 화면에서 흐름 차선과 지도 정답 버튼은 숨겼습니다. 두 표시는 별도 `demo-paint-lanes` 시험에서 확인할 수 있습니다.

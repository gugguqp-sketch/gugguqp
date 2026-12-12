# 전체 시연 두 회차 다시 보기

CARLA 없이 저장된 LiDAR 관측과 제어 기록을 재생합니다. 실제 운전 영상이나 실물 센서 기록이 아닙니다. 두 회차는 자동 재현 입력으로 수집했습니다. 회차 폴더의 빨강·녹색 이미지는 신호 판독 순간의 시뮬레이터 카메라 화면입니다.

1. [lidar-fusion](../../lidar-fusion) 폴더에서 아래 명령을 실행합니다. 같은 이름의 로컬 결과가 있으면 기존 내용을 보존합니다.
2. 모니터가 이미 8778번 포트에 열려 있으면 마지막 명령은 생략합니다.
3. 표에서 원하는 회차를 열고 위쪽 구간 이름을 클릭하거나 시간 막대를 움직입니다.

```bash
python3 scripts/restore_timing_replay.py
python3 scripts/serve_yongam_monitor.py --port 8778
```

| 회차 | Space | 보행자 입력 | 다시 보기 |
|---|---:|---:|---|
| T01 | 1.70초 | 16.35초 | [전체](http://127.0.0.1:8778/demo?run=demo-cross-truck-parking-20261212-152020-89833&at=0) · [밴 앞](http://127.0.0.1:8778/demo?run=demo-cross-truck-parking-20261212-152020-89833&at=17.35) |
| T02 | 3.25초 | 17.05초 | [전체](http://127.0.0.1:8778/demo?run=demo-cross-truck-parking-20261212-152209-90620&at=0) · [밴 앞](http://127.0.0.1:8778/demo?run=demo-cross-truck-parking-20261212-152209-90620&at=17.95) |

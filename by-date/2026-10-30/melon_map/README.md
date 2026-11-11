# melon_intersection: 비신호 십자 교차로 시나리오 맵 (CARLA 0.9.15)

① 추월 오토바이 → ④ 불법 정차 차량 통과 → ⑤ 정차 차량 뒤 어린이 돌발, 이 흐름에 맞춰 만든 OpenDRIVE 맵입니다.
CARLA 의 OpenDRIVE 단독 모드(`generate_opendrive_world`)로 불러옵니다. 이 모드에서는 도로·보도·연석·벽만 생기기 때문에 내장 Town 맵보다 훨씬 가볍습니다.

![top view](map_topview.png)

## 파일

| 파일 | 내용 |
|---|---|
| `make_map.py` | 맵 생성기입니다. 표준 라이브러리만 쓰고, 치수와 위치는 파일 맨 위 파라미터에서 바꿉니다. |
| `melon_intersection.xodr` | 생성된 맵입니다. 직접 고치지 말고 생성기를 다시 돌리세요. |
| `scenario_points.json` | A·B·M·P1·P2·어린이 배치 위치(OpenDRIVE 좌표와 CARLA 좌표 둘 다)와 어린이 출발 트리거 예시가 들어 있습니다. |
| `load_map.py` | `--check`로 맵을 검사하고, CARLA 에 로드하며, `--spawn`으로 액터를 배치합니다. |
| `plot_map.py` | 평면도(`map_topview.png`)를 다시 그립니다. |

## 실행

```bash
source ~/.venv-carla/bin/activate
cd melon_map
python load_map.py --check      # 서버 없이 맵만 검사합니다. 전부 [OK] 여야 합니다.

# 다른 터미널에서 CARLA 서버 실행
cd ~/carla && ./CarlaUE4.sh -quality-level=Low -ResX=800 -ResY=600 -windowed -nosound

python load_map.py              # 맵 로드, 위에서 내려다보는 시점, 경로·기준점 표시(5분 유지)
python load_map.py --spawn      # 위 내용 + 차량·어린이 배치. Ctrl+C 를 누르면 정리됩니다.
```

## 맵 구성

- **남북 도로:** 편도 1차로 3.5 m, 보도 2.5 m, 30 km/h
- **동서 도로:** 편도 2차로 3.25 m, 보도 3.0 m, 50 km/h
- **교차로:** 신호와 정지 표지가 없습니다. 횡단보도는 4곳(폭 4 m, 교차로 경계에서 1~5 m 지점)이고, 연석 회전반경은 약 5.8 m 입니다.
- **도로 id:** 남 1(120 m), 동 2(80 m), 북 3(100 m), 서 4(150 m). 교차로는 900, 교차로 안 연결로는 101~116 입니다.
- **주요 연결로:** A 좌회전 102, B 우회전 107(2차로) / 108(1차로로 크게 도는 경우), M 직진 101
- **배치:** P1 은 서측 2차로, 횡단보도에서 8 m 떨어진 곳(도로교통법 32조 6호 위반 위치)입니다. P2 는 P1 에서 약 30 m 떨어져 있고, 어린이는 P2 앞범퍼 앞 보도에 있습니다.
- **좌표:** CARLA 는 y 부호가 반대입니다(`y_carla = -y_xodr`, `yaw_carla = -hdg`).

시나리오 스크립트에서는 `world.get_map().get_waypoint_xodr(road_id, lane_id, s)`로 위치를 구하면 됩니다.
예를 들어 서측 1차로에서 교차로로부터 30 m 지점은 `get_waypoint_xodr(4, -1, 30.0)` 입니다.

## 알아둘 점

- CARLA 단독 모드는 차선과 횡단보도 도색을 화면에 그리지 않습니다. 차선 정보 자체는 API(`waypoint.left_lane_marking`)와 차선 이탈 센서에 반영됩니다.
- 어린이는 보행자 AI 를 쓰지 말고 `carla.WalkerControl`로 직접 움직이세요. 보행자 내비게이션은 서버 쪽 RecastBuilder 에 의존해서 환경에 따라 생성되지 않을 수 있습니다.
- 치수나 위치를 바꾼 뒤에는 `python make_map.py && python plot_map.py && python load_map.py --check` 를 실행하세요.

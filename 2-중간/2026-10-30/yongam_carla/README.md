# yongam_map: 용암동 참조 맵 (CARLA 0.9.15)

평면도(`yongam_map_plan.png`)와 같은 치수로 만든 OpenDRIVE 맵입니다. 모든 차로 폭은 3.3 m입니다.
CARLA 의 OpenDRIVE 단독 모드(`generate_opendrive_world`)로 불러오며, 도로·보도·연석·벽만 생성되어 가볍습니다.

![preview](preview_carla.png)

## 파일

| 파일 | 내용 |
|---|---|
| `yongam_map.xodr` | 맵 파일 |
| `load_map.py` | 맵 검사(`--check`), CARLA 로드, 차선·횡단보도·정지선 도색 |
| `make_yongam_map.py` | 맵 생성기 (표준 라이브러리만 사용). 치수는 파일 맨 위에서 수정 |
| `map_info.json` | 도로·교차로 번호, 교차로 중심 좌표, 연결로 목록 |
| `preview_carla.png` | CARLA 맵 파서로 만든 도로 면 미리보기 |

## 실행

```bash
source ~/.venv-carla/bin/activate
cd yongam_carla
python load_map.py --check          # 서버 없이 맵 검사 (전부 [OK])

# 다른 터미널: CARLA 서버
cd ~/carla && ./CarlaUE4.sh -quality-level=Low -ResX=800 -ResY=600 -windowed -nosound

python load_map.py                  # 맵 로드 + 도색 + 전체를 위에서 보기
python load_map.py --view center    # 가운데 교차로를 위에서 보기
```

## 맵 구성

- **도로 번호:** 1 남북 남쪽, 2 동서 동쪽, 3 남북 북쪽, 4 동서 서쪽 (가운데 교차로에서 바깥으로 s 증가)
- **순환도로 번호:** 5 남서, 6 남동, 7 북동, 8 북서 (반시계 방향으로 s 증가)
- **교차로 번호:** 900 가운데 십자(횡단보도 4곳, 비신호), 910 서 T, 920 남 T, 930 동 T, 940 북 T(사선). 신호와 정지 표지는 없습니다.
- **차로:** 동서 편도 2차로(50 km/h), 남북과 순환도로 편도 1차로(30 km/h)
- **보도:** 동서 3.0 m, 나머지 2.5 m (15 cm 높게 생성)
- **좌표:** 원점 = 가운데 교차로 중심. CARLA 좌표는 y 부호가 반대입니다(`y_carla = -y`).

위치는 `world.get_map().get_waypoint_xodr(도로, 차로, s)` 로 구하면 됩니다.
예: 남쪽 접근로 북행 차로, 교차로에서 40 m 지점은 `get_waypoint_xodr(1, 1, 40.0)` 입니다.

## 알아둘 점

- **도색:** CARLA 단독 모드는 도색을 그리지 않습니다. `load_map.py` 가 맵 파일을 읽어 디버그 선으로 칠하며, 맵을 다시 불러오면 지워집니다. 시나리오 스크립트에서 맵을 직접 불러온다면 `from load_map import paint_markings` 후 `paint_markings(world, xodr_text)` 를 호출하세요.
- **도색 색:** CARLA 패키지 버전은 디버그 선 색을 매우 밝게 그려서 흰색과 노란색 같은 순색만 제대로 나옵니다. 그래서 그 두 색만 씁니다.
- **보도블럭:** 보도블럭 무늬(텍스처)는 Unreal Editor 없이는 넣을 수 없어서 보도 표면은 단색입니다.
- **가운데 교차로 넓게 회전:** 가운데 교차로에서는 북쪽에서 서쪽 1차로로, 남쪽에서 동쪽 1차로로 넓게 우회전할 수 있습니다.
- **동서 T자 안쪽 차로 우회전:** 동/서 T자 교차로에서는 안쪽 차로에서도 우회전할 수 있게 연결로를 두었습니다. 교차로 바닥에 빈틈이 생기지 않게 하려는 것입니다.
- **수정 후 재생성:** 치수를 바꾼 뒤에는 `python make_yongam_map.py && python load_map.py --check` 를 실행하세요.

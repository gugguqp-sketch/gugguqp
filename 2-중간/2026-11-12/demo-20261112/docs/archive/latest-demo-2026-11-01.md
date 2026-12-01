# 현재 시연 실행 안내 — 2026-11-01

현재 설정은 `complete-v14.json`, 맵/배경은 `yongam-parking-v3/korean-shops-v13.json`이다. CARLA/API0.9.15와 `.venv-carla`를 사용한다. 사용자 최신 요청으로 GitHub 팀 공유 준비 중이다.

## 현재 장면

첫 좌회전 약27m 전에서 A가 출발하고 M은10m 뒤에서 시작한다. 짧게 가속한 뒤 첫 좌회전(실측약12~13km/h)을 하고, 같은 A가중간강제정지없이 중앙교차로 초입까지 이어달린다. 카메라는12m뒤/6m높이/아래23도로같은설정을사용하며차량방향만따라간다.

중앙교차로에서C를관측해양보→M왼쪽추월에제동·재개→B차로변경중간격조절→가려진어린이출현에정지→원래보도복귀관측후재출발→실제3m내리막속도제어→더빠른마지막우회전→갓길전진진입후약1m후진정렬·주차브레이크정지까지진행한다. M은교차로안에서복귀를마치고북쪽3/-1정상차로로진입한다.

갓길은사각형없이50m흰실선으로표시한다. 주차구간에PF/PR/PR2/PR3이처음부터있고PR3은끝의폭에맞는소형AudiA2다. 공간자동탐색은아니며지도지정공간이다. 정면간판은용암약국/포커스독서실로오른쪽과구분했다. 출발상가겹침후보는제외하고실제배치에서건물간격을확인했다.

## 실행

서버가이미켜져있으면중복실행하지않는다. 다른시험이나동기식객체가있으면먼저상태를확인한다. 맵/배경교체는진행중인시험이없을때만한다.

```bash
.venv-carla/bin/python -B scripts/yongam_urban_scene.py --config maps/yongam-parking-v3/korean-shops-v13.json --output results/<새-배경>
.venv-carla/bin/python -B scripts/yongam_corner_finish.py --output results/<새-코너>
.venv-carla/bin/python -B scripts/yongam_complete_trial.py --config configs/yongam/complete-v14.json --output results/<새-시험>
.venv-carla/bin/python -B scripts/verify_yongam_parallel.py results/<새-시험>
```

현재맵을다시적용하지않았다면매번앞의두명령을반복하지않는다. `<...>`는새폴더이름으로바꾼다. 결과폴더를덮어쓰지않는다.

출발만한번재생하려면시험명령에`--intro-only`를추가한다. 이모드는교차로진입전에정상정지·정리하며전체완주결과와구별한다. 전체시연에서는그중간정지가없다. 비출현비교는`complete-none-v14.json`을쓴다.

## 실제 검증

`results/complete-20261101-18/verified-parallel.json`과`verified-complete.json`의전체기준이true다. 전체138.03초,같은A,실제후진0.959m,최소주차차체간격0.612m,어린이최소간격3.164m,실제하강2.981m/최고15.64km/h,차량간충돌0,객체정리/설정복원성공. M북쪽차체표본8418개중역방향0. 구간연결때도A가움직이는것을검사한다. 비출현 `results/complete-none-20261101-07`도133.43초/전체 기준 통과다.

`summary.json`은오류·원시충돌·정리상태,`vehicles.csv`는위험구간부터주차접근,`intro-vehicles.csv`는출발/첫좌회전,`parallel-trace.csv`는전진주차/짧은후진을기록한다. `executed_*.py`/`scenario-config.json`에실행당시코드·설정을보존한다.

## 판단 범위와 한계

A판단은일반라이다의반사점/군집/추적·자기상태·지도경로를사용한다. 완성된차량/어린이종류분류기는아니다. M/B/C/W의동작은시험코드가지정하고GT전체정보는시험관리/평가용으로분리한다. Semantic ID는어린이가림평가에만쓴다. 알려진보행경사로지지접촉2건은별도기록하며차량/보행자간충돌과구별한다.

30Hz고정시간간격,센서계산분산,출발관측영역제한,동일결과를유지하는거리계산최적화를적용했다. 그래도이노트북에서모든프레임이33ms안에처리된것은아니다. 최신출현시험본구간평균28.37ms/p9554.05ms,출발평균33.80ms/p9557.50ms다. 완전무끊김/60FPS를주장하지않는다. 사용자는초반단독재생에서끊김이없었다고관찰했다.

짧은새출발조건은긴직선가속시험과달라A15km/h초과·실제M가속·근접간격으로출발검사를분리했다. 기존v6긴후진및긴출발성공기록은보존한다. 임의교통/무작위조건/좁은주차자리일반성공률은아직검증하지않았다.

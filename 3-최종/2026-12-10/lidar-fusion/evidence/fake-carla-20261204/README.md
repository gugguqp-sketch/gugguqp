# 가짜 CARLA 흐름 시험 · 2026-12-04 (서쪽 도로 밴 앞 보행자 + 오토바이, v6)

CARLA가 없는 작업 환경에서 `yongam_busy_intersection.run()`을 가짜 `carla` 모듈로 끝까지 돌린 기록입니다. 실행 경로·기록·보행자 사각지대·트럭 멈춤 위치·Space 시각에 따른 장면 차이를 보려는 것이고, **가짜 LiDAR·단순 물리라 자율차 성능 수치로 쓰지 않습니다.**

## 조건

- 장면: `demo-rear-bike`(`--manual-crosswalk --west-walker --rolling --overtake-kmh 72`)와 `demo-cross-truck`(`--manual-crosswalk --truck-occlusion --west-walker --bike-now --truck-turn --rolling`, LiDAR 64채널·초당 256,000점), 눈 hybrid(시드 72), 자율차 3.5 m/s
- 입력: 보행자 창 대신 정해진 입력을 내는 대역. Enter는 처음부터 눌린 것으로 보고, Space는 `space_s` 초에 누름(빈칸 = 누르지 않음)
- 보행자(`walker_plan`): `move` = 우리 차 중심이 x < −24 m(보행자 9.6 m 앞)가 되면 남쪽(차도)으로 0.6초 걷고(약 2.8 m) 2.5초 서 있다가 같은 만큼 돌아감, `still` = 움직이지 않음
- 우리 차 경로: 실제 A 경로와 비슷한 가상 경로(반지름 12 m 좌회전, 서쪽 도로 y = −1.4). 밴 크기 5.91 m × 1.98 m, 트럭 크기는 팀 실측 european_hgv
- 가짜 LiDAR에 바닥 점을 넣었습니다(`fake_ground` = yes). 넣지 않으면(`no`) 우리 차가 '통과 공간 관측 대기'에서 거의 늘 서서, 실행 오류가 없는지만 봅니다.
- 오토바이 시드: 트럭 장면 3·7·11·19(목표 57·60·64·70 km/h), 우리 뒤 오토바이 7

## 결과

**Space 시각별(트럭 뒤 오토바이, 시드 4개):** 0.1초 완료 3·시간 제한 1, 0.5초 근접 중단 4, 1.0초 완료 1·근접 중단 3, 2.0초 근접 중단 4, 3.0초 완료 3·근접 중단 1, 5.0초 완료 1(시드 7만). 근접 중단은 간격 0.5 m 기준이고 모두 오토바이와 우리 차 사이였습니다.

**Space 시각별(우리 뒤 오토바이, 시드 7):** 1.0·2.0·2.5·3.0초 완료(옆 간격 1.01~1.13 m), 3.3초 근접 중단(0.32 m), 6.0초는 요청 구간을 지나 받지 않음.

**보행자:** 차도로 나온 판은 LiDAR가 보행자 앞 8.0~8.5 m(x 거리)에서 처음 잡고 약 0.3초 뒤(보행자가 움직이기 시작하고 약 0.7초 뒤) 제동, 보행자가 돌아온 칸에 다시 출발(`restart_after_return_s` 0), 최소 간격 3.06~3.52 m. 가만히 있는 판은 5.4~6.9 m에서 처음 잡혔고 우리 차는 서지 않았습니다. 움직이기 전에 멀리서(10 m 넘게) 잡힌 판은 없었습니다(`blind_spot_held`).

**트럭:** 표에서 우회전해 멈춘 9판 모두 앞범퍼 x ≈ −24.09 m(밴 뒤끝에서 약 2.95 m)에서 섰습니다(목표 −24.05 m). 보행자 때문에 속도를 줄인 판은 없었습니다(보행자가 트럭 길까지 나오지 않음). Space를 누르지 않은 판은 트럭이 정지선에 그대로 있었습니다.

**우리 뒤 오토바이 속도:** 실제 최고 이동 속도 72.0 km/h. 차로를 바꾸는 구간도 경로 길이로 따지기 전에는 80.1 km/h까지 나왔습니다(같은 시드 고치기 전 1판, 표에는 없음).

**그 밖:** 실행 오류·기록 오류·충돌 이벤트 0. 시간 제한은 눈 필터를 끈 `raw` 2판(출발 직후 눈 점 때문에 섬), 바닥 점 없는 1판, 오토바이를 보고 선 뒤 '통과 공간 관측 대기'에서 다시 출발하지 못한 1판(t-0.1-7, 12월 3일판에도 같은 종류가 있었음)입니다.

## 표

[회차별 표](runs.csv) — `outcome`(completed 완료, near 간격 기준 중단, timeout 시간 제한), `space_s`·`space_accepted`·`block_reason`, `bike_kmh`(목표)·`bike_peak_kmh`(실제 최고 이동 속도), `meet_offset_s`(트럭 장면: 오토바이 정지선 − 우리 차 중앙선, 초), `bike_brake_s`(오토바이를 보고 제동한 시각), `min_body_gap_m`, 보행자 항목(`walker_seen_dx_m` 처음 잡혔을 때 x 거리, `blind_spot_held`, `walker_brake_s`, `walker_resume_s`, `restart_after_return_s`, `min_walker_gap_m`), 트럭 항목(`truck_start_s`, `truck_stopped_s`, `truck_other_hold_frames`, `min_truck_gap_m`). 이름이 `g-`인 판 일부는 보행자 평가 항목을 더하기 전에 돌려 `walker_seen_dx_m`·`blind_spot_held`가 비어 있습니다.

## 기존 동작 보존

새 옵션 없이 12월 2일 장면(횡단보도 보행자 + 트럭 뒤 오토바이)을 Space 시작 2회(시드 1, 7)와 방향키 시작 1회(시드 7)로 12월 2일 코드와 이 코드로 각각 돌렸습니다. 요약 기록의 판단·시각·간격 항목과 `manual_input.csv`가 모두 같았고, 새 항목 5개(`ego_free_speed_m_s`, `walker_zone`, `truck_turn`, `bike_now`, `truck_bike.manual`)만 늘었습니다.

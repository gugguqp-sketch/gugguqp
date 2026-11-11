# 2026-11-10 최신: 가림 보행자·후반 속도 최종완료 / 팀원 알고리즘 전달본 준비

최신시연 `bash run_demo.sh signal-fast`는 **fast-v10-rear**. docs/PED_REAR_FINAL_20261110.md 우선. 실제 ped-rear-fast-20261110-04 전체100.3초/충돌오류0/전체정지선·신호검사통과/가림반환0/객체설정복원/SHA일치. W앞가림차SUV→밴,출현늦춤3.5m/s,약14.5km/h에서0.7초1.83m제동후1.12m남기고정지. A-W최소0.991m. 이전50.47초후반구간→33.57초, T우회전평균8.20→16.73km/h. 사용자속도감수용. 빠른T구간실패는조향풀림속도보완후통과. A주차동안B도독립경로/안전검사계속해완료확인.148회귀통과. 개발중7시행의실패장부보존.

사용자최신요청: 지금까지파일·쓴알고리즘·계산과정을팀원에게전달할새ZIP정리. team-handoff-20261110-02에준비. 기존21MB팀원ZIP/PPT/영상은수정전. 새녹화없음. 주행종료CARLA·모니터유지. 기존기본signal/v29보존. 아래이전기록보존.

---

# 2026-11-10 최신: 두 교차로 지연 개선·빠른 주행 최종 확인

다음 최신 시연은 준비된맵에서 `bash run_demo.sh signal-fast` (fast-v2). 기존 signal/v29는유지. docs/SPEED_PERFORMANCE_FINAL_20261110.md와 deliverables/speed-performance-20261110-02/완료정리.md 우선.

최종고정소스 실제flow-fast-20261110-03:116.6000초/충돌오류0/전체검사및T신호검사통과/주차9.13초/객체설정복원/실행소스SHA일치. 사용자두지점부드러워짐확인. 교차로5~8초최대225→44.9ms,8~16초100.9→47.8ms. 전체P95 52.8→37.2ms. 지정두구간100ms초과0이나전체112ms1표본과33ms초과여전:무지연보장아님. 실측회전최고20.93/주차전진11.38·후진3.25km/h. 기존flow/fast-v1보다빠름. 최소전체0.582/주차0.629/A-M1.100m/CW겹침0. 회귀146·관측재생330개동일·별도flow/900경로검사확인. 계산중복·거리하한·후보부분평가 최적화, 센서주기/안전기준유지. 원본/최종소스백업있음.

주행종료/CARLA·모니터켜짐. 이번새녹화없음. 녹화는사용자요청시fast-v2로실행하고녹화부하포함확인. 이미팀원에게보낸21MBZIP과4차PPT/기존영상은이번추가수정전이므로자동으로최신이라고주장하지말것. 다음공유요청시새전달본생성. 진단profile실행은실행중디스크소스가달라질수있어최종소스검증기준아님. 실제03이기준. 아래이전기록보존.

---

# 2026-11-10 최신: 속도 수정본 실제 검사 통과·팀원 전달본 준비

사용자 요청은 교차로 끊김 점검, 좌회전/주차 가속이며 이후 현재 파일 팀원 전달 요청을 추가했다. `configs/yongam/complete-signal-flow-fast-v1.json` 새 선택 설정으로 실제 `results/flow-fast-20261110-01` 전체118.8000초/충돌오류0/주차완료/verify-stopline 및 t-signal 전체통과/객체설정복원 확인. 기본signal/v29 및 기존flow 설정은 보존. 자세한 수치·범위는 docs/SPEED_PERFORMANCE_20261110.md.

실측 첫좌회전 지정영역 최고12.86→19.15km/h, 주차전진4.67→9.71/후진1.56→2.52km/h, 주차시간19.47→10.47초. 전체최소간격0.582/주차0.629/A-M1.108m, 초입CW위험정지겹침0. 속도설정 목표와 실측은 다름. 고정flow1회이며 랜덤단계 미재검증.

오토바이 출발 후보 계산의 정확한 다각형 거리 하한 가지치기 최적화. 수치/경로 동일성2검사, 전체145검사통과. 7~8초최고처리225→107ms로 줄었으나 전체P95는52.8→66.7ms/100ms초과6→15로 오히려 늘어 렉완전해결 아님. 다음은13초대 회전 제어 병목 프로파일. 직전team-show-flow-20261110-01은18:45:03커널OOM으로CARLA강제종료/exit137/주차도중timeout실패 보존. 사용자PPT/불필요창정리 후 서버재시작·맵준비하여이번실제완료. 새시스템설치없음.

팀원 공유는 deliverables/team-handoff-20261110-01/에서새ZIP생성. 현재코드·맵·문서·선별결과·4차PPT·변경전백업과이전검증소스포함. 영상/본체/가상환경/인증정보제외. 최신PPT와기존영상은속도수정전자료, fast-v1새녹화없음. 기본조건무단승격/원격게시/메일전송하지않음. CARLA/모니터켜짐,주행완료. 이전기록은아래보존.

---

# 2026-11-10 최신: 최종 시연 영상 준비 완료

Downloads/중간발표_시연영상_20261110의01연속시연126.9초 또는02핵심발췌77.37초를사용. 실제고정flow(level0출발계획,보수교차전대기꺼짐)시연이며기본v29/랜덤단계1~3영상으로부르지않음. 자세한내용deliverables/final-demo-check-20261110-01/최종시연_정리.md. 녹화실행final-demo-recorded-flow-20261110-01은127.63334시뮬초/충돌오류0/전체검사통과/초입CW위험정지겹침0. 기본v29재확인은통과했으나CW겹침63여전,기본소스안바꿈.

주행·녹화종료/객체복원완료,기존CARLA/모니터/전용Firefox창유지. 원본과실패·준비자료모두보존. 현재PPT수정은나중으로미룸. 다음은사용자가원할때웹GPT용자료와PPT시연모드·수치정합성을맞추고실제영상파일을삽입. 발표PC는LMS다운로드방식이라현장확인만가능,지금은로컬파일구조/Firefox디코딩만검증. LMS업로드요청없음.

---

# 2026-11-10 사용자 수업으로 작업 중단 — 다음 재개 안내

사용자가 “수업 들어가야 해서 여기까지 저장, 남은 것은 다음에”라고 요청했다. 새 주행·녹화·PPT수정을 시작하지 않고 중단한다.

## 현재 보존된 결과
- 팀원 통합·실제7회 검증과4차PPT는 완료되어 보존돼 있다. 완주6회/기존전체검사통과4회/충돌이벤트0,초기L2간격0.3058m실패보존. quick·L3는B감속기준미달. v29·고정flow·L1·수정L2 전체검사통과.
- 자료: deliverables/verify-team-ppt-20261110-01/ 및 Downloads/PPT_4차_주행검증반영_20261110/.
- 기본signal은v29유지. 선택flow-preentry는별도. 원본코드398파일백업,최종소스416파일묶음,실패/성공장부와기존PPT모두보존.
- 사용자요청으로PDF변환/슬라이드전체렌더링은생략. PPT내부구조·연결·원본미디어/논문/이름/빈영상칸보존만검사.

## 이번에 재개하려다 중단한 일
사용자가 기본시연재확인→횡단보도와겹치는위험정지위치점검→녹화→영상재생확인을 승인했다. PPT/웹GPT수정은나중으로미뤘다.
- 이번차례 실제확인: scripts/team_check.py --server에서localhost2000,5초timeout. 그시점서버응답없음.
- 이후기존서버를켜는명령(CARLA_ROOT=... bash run_demo.sh server)을요청하던도중사용자가중단했다. 도구실행완료응답이없으므로실제서버가켜졌는지는다음에재확인해야한다. 중복서버를띄우지말것.
- 이번차례새주행결과/녹화파일은생성하지않았다. 새코드수정/PPT편집도없다.
- 녹화스크립트위치: results/midterm-presentation-20261104-01/record_screen.py. 일반scripts/record_desktop.py나record_wayland_demo.py는없다. 이전기록/원본을덮지말고새출력폴더로사용.
- MP4변환: scripts/convert_demo_video.py (시스템python3/GI/GStreamer,venv아님). CARLA관련명령은.venv-carla/bin/python사용.

## 다음 순서
1. 기존서버/주행/모니터가살아있는지확인. 서버가없으면기존CARLA0.9.15만실행하고,준비되지않은월드이면객체없음을확인후prepare-signal. 새설치없음.
2. 현재기본v29를한번주행하고정지선/신호/완주검사와위험정지위치를확인. 기존v29/quick/보수옵션에서횡단보도XY영역과겹치는정지가있었다. 법적위반으로단정하지않되대기위치개선또는명확한한계설명이필요. 자동으로기본설정덮어쓰지말고수정필요시별도후보/원본보존.
3. 녹화전CARLA왼쪽/브라우저오른쪽창배치확인. 화면공유포털은사용자의Share선택이필요할수있다. 실제녹화시작확인후새주행,실패영상은성공으로사용하지않기.
4. 주요영상은기본v29:맞은편양보→오토바이→보행자→신호·주차. 약2분하이라이트의이동구간만잘라도위험관측부터재출발은연속으로보여주기. 발췌면표시하고원본보존. 시뮬레이션126초와영상재생시간은다름.
5. 기존설치된도구로H.264 MP4변환/브라우저디코딩/가독성확인. PPT영상삽입·웹GPT수정은사용자와나중에이어감.

## 발표PC 관련 사용자 제약
PPT를충북대LMS에업로드하면발표PC에서다운받아재생한다. 현재노트북에서는발표PC실제PowerPoint검사를할수없다. 지금은파일형식·로컬재생검사까지만하고,현장재생확인은미검증으로남긴다. 원본MP4도별도보관해현장재생확인에사용할수있게준비한다. LMS업로드는요청되지않았으므로자동업로드하지않는다.

---

# 2026-11-10 최신 — 팀원 통합·실제 주행 검증

기본signal은v29유지. 선택quick/flow/flow-preentry설정추가. 자세한성공/실패/미검증은docs/TEAM_FLOW_VERIFICATION_20261110.md와deliverables/verify-team-ppt-20261110-01/run-ledger.json을우선한다. 초기2단계간격위반실패보존,quick·L3완주하나B감속검사미달,기본/flow/L1/L2수정후는전체검사통과. 다음은위험대기위치(횡단보도겹침)·다른시드·30%누락·팀원PC재현. 마지막주행종료/객체복원확인,이번시작한CARLA와모니터는유지. 새PPT는4차별도파일,영상칸빈채유지,사용자요청으로PDF렌더생략.

---

# 2026-11-07 — 랜덤 보행자 고정12회 및 직선 공통 검사 선택 통합 완료

기본signal은v29/배경v14 유지. 실험옵션signal-common은v30, 앞12m 방향변화2도이내이고 주차접근을포함하지않는구간만새공통검사적용. 커브·주차는기존전용제어유지. 새랜덤W는단독시험으로만검증했고 기존혼합교통과동시에추가하는시험은아직안함.

results/random-fixed-20261107-01:seed1/5/7×출현/비출현×2=12회모두정의한검사통과·정리확인. 코드4개SHA고정확인. 출현6회W대응후보일치/제동중실제정지/재진행·완주, 평가사각형최소2.918m. 비출현6회위험제동요청0. 보행자static.unknown환경접촉은seed1출현각3건총6건별도보존하며정체미확정. 차량충돌0과혼동금지. n2/조건소수시험이며일반성공률아님.

전체선택통합common-route-integration-20261107-04:128.90초/오류·충돌0/verify-stopline과t-signal포함전체기존검사통과. 후보01/02정지유지관리중단,03실제시간제한실패. 디버그원본유지.

문제수정:벽/노면의반사범위변화를이동으로예측하는오제동품질조건보강. 새제동은현재관측요구,기존관측소실은보수적정지유지. 예상점유내부를지나1m이상뒤에닿는실제광선3개와0.5초연속해소를해제근거로추가. 이는부분관측에기반한실험용조건이며완전한점유격자/비존재증명아님. 센서원점은자기상태+2.2m높이근사,정지중/단순도로검증이며가림·급변동작일반보장없음.

소스:route_obstacle_guard.py(공통검사·적용범위·광선해제),random_pedestrian_trial.py,random_pedestrian_matrix.py,test_route_obstacle_guard.py(7개). world_points에표시/가시성용height_band선택추가,기존기본값동일. yongam_complete_trial에서featureflag선택연결·원본보존,새소스스냅샷포함. run_demo에signal-common추가. 기존회귀137+새단위7통과.

결과docs/RANDOM_PEDESTRIAN_FIXED_RESULTS_20261107.md. 원격게시·녹화없음. 현재모든주행완료/객체정리확인/CARLA·모니터·전용브라우저켜짐. 브라우저최근기록은random-fixed-20261107-01-s7-empty-r2. verified-random-route.json은단독검사범위·평가수치만포함,전체주행검사와구분하여표시하도록모니터수정.

다음:보도출발/보행접촉원인및연결정리,기존혼합교통에새랜덤보행자추가,커브·다중보행자·빠른자차·관측누락검증. 기존PPT/frozen12(v20)은이번랜덤12와별개.

---



## 2026-11-07 랜덤 보행자 공통 경로 검사 프로토타입

사용자 요청으로 route_obstacle_guard.py/random_pedestrian_trial.py/test_route_obstacle_guard.py 추가. docs/RANDOM_PEDESTRIAN_PROTOTYPE_20261107.md와 results/random-pedestrian-comparison-20261107.json에 성공·실패·보행 환경 접촉·범위 기록. 북쪽/서쪽 도로에서 시드1/5/7로 위치·속도·방향 변경 후 관측 기반 제동·재진행·완주3조건 확인; 시드5 비출현1조건 제동요청0. 초기사고주체미기록 정적접촉중단1건 별도 유지. 최신05에서 제동 후보58과 실제 W 위치 대응은 평가 전용 대조. 보행 환경 접촉은 차량충돌0에 섞어 지우지 않음.

일반화된 판단 입력은 자기 경로·자기 상태·일반LiDAR 후보이며 actor/seed/출현시점/예정W경로 전달 안 함. 기존v29 전체주행 코드는 변경하지 않았고 아직 통합 기능 아님. 기존 회귀137/새 위치·방향 불변성 등3검사 통과. 단일차량·단일보행자 지정도로 시험이며 임의맵 전역·가림·다수·경사·누락 미검증. 주행 종료 후 CARLA/모니터/전용브라우저 켜짐, 최근화면은random05.

---
# 2026-11-07 — 센서 브라우저 전후방 시점·가독성 개선 완료

최신 로컬 주행은v29/배경v14그대로. 변경은ui/lidar_scene.js(신규),ui/telemetry.html,serve_yongam_monitor.py의고정JS정적경로,yongam_telemetry.py의자기높이·관측품질표시사본이다. 새카메라·객체정답·종류분류·주행제어추가없음. 실제가상LiDAR관측상자/좌표를전후방1.6m높이시점으로투영한다. 기존저장기록높이누락시가까운점하단으로표시평면만추정.

사용자초기피드백은점군이복잡하고비가시적이라는것. 개선본은측정점기본숨김(버튼선택),예정경로참고띠·최대4개주요후보(위험후보우선),붉은큰거리카드,후보없음안내,자동후방전환/전방·후방고정버튼. 추적불안정시속도값숨김. 아래위에서보기의전체측정점과기존기록·평가카드유지. 표시필터는A판단입력을바꾸지않음.

실제신규주행:team-signal-20261107-074515-6789(127.0667초)와개선디자인재생team-signal-20261107-075555-12236(126.5667초). 둘다오류·충돌0/verify-stopline전체통과,후자는verify-t-signal도통과. 모니터후자586샘플/오류0/송신처리총2.196초. 주행/오토바이/교차로판단/보행자판단/경로제어소스5개와scenario-config는기준compact-surprise-20261105-12와해시/내용일치확인. 표시추가가FPS를향상했다는측정은아님.

검사:회귀137통과. Firefox headless실제기록에서보행자전방후보·오토바이후방후보·빨간강조·좌표변환·근접면자르기·후방버튼·측정점기본숨김/선택표시확인. results/monitor-clean-browser-20261107-01/02에화면과검사JSON,results/monitor-perspective-20261107-02/report.json에UI해시. 이전디자인/참고영상프레임은monitor-perspective-20261107-01/02에보존.

브라우저문제:xdg-open/기존Firefox새창은사용자에게보이지않음. 별도소유프로필results/monitor-visible-20261107-01/firefox-profile에MOZ_ENABLE_WAYLAND=1 firefox --no-remote --profile ... --new-window http://127.0.0.1:8765로띄워사용자가‘보여’확인. X11강제실행은cannot open display실패였음. 이후디자인갱신위해전용창만SIGTERM후같은Wayland방식재실행. 개인브라우저프로필/OS설정변경없음.

현재CARLA·로컬모니터8765·별도WaylandFirefox창켜짐/진행중주행없음/새모니터는마지막측정값유지. 재생은bash run_demo.sh signal. 브라우저변경갱신시사용자가F5를누르거나전용창만재시작하며개인창은종료하지말것. docs/MONITOR_GUIDE.md새시점사용법추가. 원격업로드·새녹화없음. 기존PPT/GitHub854216a/frozen12회는v20시점자료이며이UI·새주행성과와혼합하지않음.

---

# 2026-11-05 — 교차로 축소·고속 추월 v29 로컬 기본 반영

로컬 기본은 complete-signal-v29/배경signal-v14/compact_center_v1 지도다. run_demo prepare-signal/signal 연결. 원격854216a·PPT 전달 자료의 검증 기준은 v20/v13이며 기존 고정12회 결과에 새 결과를 합산하지 않는다.

실제 compact-surprise-20261105-12:126.13334초, 오류·충돌0, 전체 차량 최소차체간격.582357m, 최대경로오차.366714m. stopline/t-signal 및 하위 기존 전체 검사 통과. M최고71.946km/h, 정지판단8.200초/통과관측 후 재개10.900초. 회귀137개 통과. 출발 프러스텀 검사는 이전동일intro의11에서보수적반경2m/800x600·수평90도 가정의 잠재겹침0/499표본; 실제 영상 검토와구분.

원인: M 물리조향곡선은0/20/40/80kmh에서1/.5/.3/.2. 고속조향시 이를반영하지않아추종오차발생. M_surprise.speed_steering_scale 옵션에서 모델 곡선 보상; 기존v20은기존분기유지. 정상차로복귀7→-14.5m, 직진끝-75m로연장해중앙급감속방지. 안전간격·경로이탈기준완화없음. path_tracking_geometry.py도실행소스스냅샷포함.

후보08(v26감쇠.001)/09(v27앞보기6m)은M경로이탈실패. 10(v28속도조향보상)/11(사용자요청재생)은물리완주했으나북쪽차로복귀늦어M_correct_north_lane실패. 12(v29)는복귀시점을수정해전체검사통과. 실패원본보존. 새녹화/원격업로드없음.

사용자질문에대한실제판단근거:11에서는8.10초rear후보39의y37.91~38.85/vy-7.29, 실제M y38.277/A y16.204와대응. 위험예측으로목표0/제동1, M추월시작은8.433초. A고정정지시각이아님; NPC출발은C실제통과+A진행허가라는시험조건이며A센서판단에미래경로/출발시각안넣음.

현재주행없음/CARLA·모니터켜짐/월드는compact. 기본명령signal은새v29지도와일치. 기존v20을재현할때에는보존된signal-v13배경과기존지도를먼저준비. PPT6페이지사용자질문답변중이며PPT파일은읽기만했고수정하지않음.

---

# 최신 작업 — PPT 전달문 준비 / 교차로 연출 후보 검증 중

사용자가 새 연출 작업 도중 PPT 제작 팀원에게 넘길 프롬프트를 우선 요청했다. deliverables/ppt-handoff-20261105-01/PPT_AI_PROMPT.md/.txt(약9800자)와 팀원에게_보낼_메시지.txt 작성 완료.15장 구성/제목·개요/목표·설계의 계획대비변경/실제개발일정/고정12회·실제영상/문제점/향후아이디어20개/구현과미구현경계를포함. 과제필요성제외. 발표 근거는 원격854216a의 검증된v20이며 후보 신기능을 완료로포함하지않음.

## 신규 연출: 미완료, 기존 v20 유지

사용자요청: 중앙 교차로를줄이고 오토바이는처음에안보이다가 A좌회전무렵급접근추월후북쪽으로고속진행. 사전설명한치수는가로20.6유지/남북27.2→21.2m(깊이22%축소). build_yongam_compact_map.py가 새 yongam_compact_center_v1.xodr를 생성,도로1·3과중앙연결로만재생성하고동서/외곽/T자/주차/기존건물좌표유지. 배경korean-shops-signal-v14.json. 실제 compact-scene-20261105-01/compact-corner-20261105-01 준비완료. 정적4검사포함회귀136개통과.

후보configs21~23와actual compact-surprise-20261105-01~05는모두실패로보존.01은뒤M이아직외곽코너인데직선으로경로교체해오차,02는조향전환0초기화로코너오차,03은조향유지로해결후고속추월시과조향,04는lookahead4.5/ramp6에서초기과소조향,05는lookahead2.5/ramp8/length20에서반대방향오버슈트로rear경로오차.5초과. 안전간격/경로오차기준완화없음. 전구간성공아님/기본승격안함.

M은intro M_start_s110/standoff22/pressure false로먼뒤에서실제주행. 초반고정카메라의보수적프러스텀검사에서는03의M겹침표본0.후보초입상태A좌회전재개6.3s/센서M위험정지8.3s/M추월8.4s확인. A는x1.65/y14.05에멈춤. 고속M은03최대16.3m/s까지갔으나경로이탈로중단. 현재targetshift14/이후20~22,trackermax30/그룹폭6.5. cfg23lookahead2.5/length20/ramp8/throttle.8. 다음에는3~3.5앞보기절충 또는속도별조향/완화곡선조정을검토. 실제극한기준통과전완료로표시금지.

source변경은M_surprise가있을때만: 먼M의intro코너잔여경로를이어붙이고현재조향보존, A통과허가후C가M을지나야추월시작,고속추적상한/조향앞보기/스로틀cfg화. 기본v20변경없음. verify-stopline의18.6하드코딩을각맵횡단보도실제y로바꿈(기존맵동일값). 검증된지도원본/주행기록/기존GitHub커밋은보존. 현재주행중인작업없고CARLA/모니터켜짐,월드는compact후보라v20다시돌릴때는prepare-signal로기존맵을먼저복원해야함. 새후보는원격미게시.

---
아래는 이전 완료/공유 기록이다.

# 현재 실행 상태 — 2026-11-05 시연 재개

사용자 요청으로 CARLA0.9.15와 LiDAR 모니터8765/Firefox를 다시 켜고 최신 맵·배경v13 준비 후 v20 기본 전체 주행1회를 실행했다. 결과 team-signal-20261105-161858-6530은 오류·충돌0/전체검사 통과/객체·설정복원 확인. 현재 진행 중인 주행은 없고 CARLA/모니터는 켜져 있으며 모니터는 마지막 측정값/검사 통과를 보여준다. 다음 재생은 중복 주행 확인 후 signal만 실행하면 된다. 서버 로그 results/carla-20261105-01/server.log. 과거 종료 메모보다 이 상태를 우선한다. 새 코드 변경·녹화·GitHub 추가 업로드 없음.

---

# GitHub 공유 완료 — 2026-11-05

사용자 요청으로 최신 코드와 발표 자료를 기존 https://github.com/gugguqp-sketch/gugguqp 의 main에 공유했다. 커밋854216add8eca87fc3a4dd2ede4c3dfa54457cac. git ls-remote로원격일치/작업트리깨끗함확인. 게시checkout은 deliverables/github-publish-20261101, 최신실행은원격 simulation/ 아래다. 루트과거자료/이력/저장소공개범위는보존했다.

공유사본에서회귀132개/최종저장주행전체검사/991파일해시검사통과. source코드·설정·지도·설명서·고정12회선별요약과계획·최종주행재검사CSV·그래프·실제영상3개를공유했다. 전체영상은같은130초/1080p의약29MB공유사본이며고화질95MB와원본데스크톱녹화는로컬보존. 원격 presentation/2026-11-05/README와evidence/2026-11-05/README에서본다. CARLA본체/개인환경/인증정보/전체results는제외.

기록 results/github-share-20261105-01/publish-report.json. 원래프로젝트루트는여전히git무추적상태이므로루트git add . 금지. 이번문서갱신은업로드완료후로컬인계이며공유본스냅샷과구분한다. CARLA/모니터는재시작하지않았다. 다음은PPT구성·발표PC재생·팀원PC재현,누락30%문제/강한조건비교보완이다.

---

# 오늘 작업 종료 — 2026-11-05

사용자가 CARLA와 LiDAR 모니터를 끄고 오늘 작업을 마치겠다고 했다. 호스트 확인에서 CARLA·주행·녹화 프로세스가 없었고, 로컬 모니터 서버도 SIGTERM으로 종료했다. 최종 재확인에서 CARLA/모니터/주행/녹화 프로세스 모두 없음. 브라우저의 다른 창/탭은 종료하지 않았다. 코드·결과·영상·원본·소스 스냅샷은 보존했다.

다음에 요청하면 기존 CARLA0.9.15(프로젝트 안 carla-0.9.15) 서버 → prepare-signal로 v13 배경/좌회전 신호 지도 준비 → monitor 서버8765/브라우저 → signal v20 순으로 재개한다. 서버 재시작 후에는 월드가 사라졌으므로 맵/배경 준비가 필요하다. 두 창 배치는 사용자와 확인한다. 재개할 기본 자료와 남은 일은 아래 최신 완료 기록을 따른다.

---

# 최신 완료 기록 — 2026-11-05 자정, 중간발표 준비

사용자 승인 순서대로 고정 버전 시험·비교·그래프·실제 영상·문서 정리를 마쳤다. 다음은 PPT 구성/발표 PC 재생/팀원 PC 재현 확인이다. Autoware는 중간발표 이후. 과제 필요성 항목은 제외. 교차로 혼합 교통과 정차 차량 뒤 보행자 둘 다 핵심이다.

## 현재 실행

CARLA 기존 서버 유지, 모니터 PID52063/localhost8765 유지. 진행 중인 주행/비교/녹화 없음. 화면 배치는 사용자 CARLA왼쪽/Firefox오른쪽 유지. 마지막 주행은 team-signal-20261104-234759-75364: 기본 wrapper v20으로126.533초, 오류·충돌0, verified-stopline 전체 통과. UI는 마지막 값/사후 검사 통과를 표시하며 CARLA 시험 객체는 제거되고 카메라는 복원된다.

## 확정된 시험 결과

- frozen-validation-02: 정상/no-ped/no-occlusion/no-early-response 각2회=8회 모두 완주·전체 명세 통과.
- frozen-baseline-01: 교차로 제어 유지/보행자 판단만distance, nominal/no-ped 각2회=4회 모두15초 장시간 대기 중단. no-ped2/2 횡단 정지 요청, current no-ped0/2. 소규모 지정 기준방법 결과이며 일반적 우월성 아님.
- 두 배치 전체 Python 소스·지도·기본 설정 해시 일치. 녹화 주행의 제어 소스도 일치. source-consistency.json에 보존.
- 개별 기능 제거도 모두 통과했고 전체 A-보행자 최소 간격약4.315m로 비슷함. 이번 조건에서 해당 기능의 우월성을 입증했다고 말하지 않는다. 보조 지표는 진단 분석.
- 초기 개발 예비56회는 별도 MIDTERM_RESULTS_20261104.md. 고정12회는 MIDTERM_FROZEN_RESULTS_20261104.md. 중단한 1차 고정5회는 혼입 감사 근거로 별도 보존, 최종 버전12회에 합치지 않음.
- 점 누락30% 추적 손실/통과 미확인 실패는 미해결. 실험플래그 기본 비활성, 안전간격 기준 유지.
- 자동 회귀132개 통과, 최종 기본 wrapper 실제 주행 통과. 새 설치 없음.

## 실제 녹화와 발표 파일

results/midterm-presentation-20261104-01/README.md가 자료 목차. full-drive.mp4(130초), intersection.mp4(18초), pedestrian.mp4(13초):1920×1080 H.264 무음. 실제 시연+브라우저 동시 화면이다. raw원본은 midterm-recording-20261104-03/desktop.webm, 준비화면 제외한 실제 원본구간만 잘라 인코딩, 배속없음. 영상초와시뮬초혼동금지.

포털녹화01은 선택대기만료0프레임,02는 고정영상규격협상오류0프레임,03은 강제크기/프레임제거로 성공(226초,11042프레임). 사용자직접Share선택. 녹화는stop파일로EOS종료/세션정리완료. 원본 초반터미널이보여 프레임확인후사용자앞창안내, 실제중간60/100/115초에서두앱·LIVE값확인. 발표에는편집본만사용.

scripts/convert_demo_video.py: GStreamer 구간 디코딩→appsrc→H264 MP4, --start/--end 옵션. 합성 .5~2.5초→2초 검사와 실제영상변환 확인. 기존python3/GI사용, .venv아님. 브라우저 최종 actual MP4검사 results/monitor-recorded-video-20261104-01/verification.json true, duration130/1920x1080/errornull. 사용자창을조작하지않은별도headless프로필이다.

turn/crossing/whole PNG/PDF/SVG/CSV는 영상과 같은 최종주행으로 생성. ablation PNG/PDF/CSV는 고정02 개별2반복. 분석도구와 해시도 발표자료폴더에 있다. 원본데이터/실패파일/기존이메일ZIP보존. 원격게시없음.

## 문서와 남은 과제

README 기본v20으로상충구버전정리, run_demo signal도v20, team_check 최신파일검사추가. docs의 MIDTERM_PRESENTATION_PLAN(과제필요성제외/초기계획변경), MIDTERM_EXPERIMENT_PROTOCOL, MIDTERM_STATUS_20261104, MIDTERM_VIDEO_GUIDE, MIDTERM_QA, SAFETY_AND_LICENSE_NOTES를참고한다. 발표 PC PowerPoint 실제재생/팀원PC 재현/팀기여확인/자체라이선스팀결정/외부자산전수검토는미완료다. 통계·공식시험직접재현은성과로주장하지않음.

---
아래는 과거 진행 기록이다. 현재 실행 상태는 위 내용을 우선한다.

# 최신 진행 중 — 2026-11-04 23시 고정 버전 확인

사용자가 추천 순서(버전 고정→비교/기능 제거→그래프/영상→문서)를 승인했다. 중간발표는 PPT 삽입 녹화, 최종은 실시간 가능성 있음. 과제 필요성 항목은 제외. 두 핵심 상황은 교차로 차량/오토바이와 가림 보행자다.

현재 CARLA 주행 배치는 exec 세션84920, results/midterm-frozen-validation-20261104-02. cases nominal,no-ped,no-occlusion,no-early-response / methods current / 각2회 총8회. 실행 중 추가 주행/맵변경 금지. 모든 기존 scripts/*.py와 base config/map 해시를 시작에 저장하고 매 시험 전 확인하므로 제어 소스 편집 금지. 결과 comparison.json에서 실제 진행을 확인한다. 23시20분 무렵 첫 정상 완주, 두 번째 실행 중이었다.

고정2차 실행 직전 소스 스냅샷 deliverables/midterm-freeze-20261104-02/source.zip 및 manifest.json: 300파일 약1.37MB. verify 시 archive_intact/workspace_matches true였다. 해당 묶음에 CARLA 본체/개인가상환경/새 docs는 없다. 이메일 기존 ZIP은 그대로다. 원격 게시 없음.

1차 고정 배치 midterm-frozen-validation-20261104-01은 계획8 중5 실행/완주/전체명세 통과, 3 미실행. nominal2,no-ped2,no-occlusion1. early-response 제거 시 clear_hold도 .2→.6으로 달라질 혼입을 발견해 소스 변경, 배치가 다음 실행 전 해시 감지로 중단했다. 2차에서는 configured_crossing_guard가 responsive와 복귀확인시간을 독립 설정해 두 방식 .2초 공통. 회귀132 통과. 1차 5회와 2차를 같은버전으로 합치지 않는다.

초기 예비6배치 총56회 완료(범위완료30=전체28+빈교차로구간2, 실패26=거리기준12+누락30%14). docs/MIDTERM_RESULTS_20261104.md는 56회로 최신집계됨. 보행자비출현 검사에서 존재하지않는 복귀/재출발 기준만 N/A처리하고 실제 false-stop 없음 검사 추가하여 기존 current no-ped4회 전체검사 true로 재검증. 과거검사는 각 trial verification-before-noped-fix/에 보존.

누락30%는 아직 실패. 초기관측기억/묶음폭6m/초기associationbootstrap도 실제 반복에서 해결못함. 기본 설정에는 그 실험플래그 켜지않음. 안전간격.5m 기준 완화나 관측없이 통과허가 금지.

브라우저서버 PID52063/포트8765. 최근 actual Firefox검사 results/monitor-frozen-browser-20261104-01/verification.json true. 정상1차 nominal-r1 저장 관측의 후보73/9.7m/빨간강조/시간표/발표모드 확인. 사용자 최신 UI F5했고 화면 설명도 마침. 기존 창배치 건드리지말 것.

발표 준비: docs/MIDTERM_PRESENTATION_PLAN.md, MIDTERM_EXPERIMENT_PROTOCOL.md, MIDTERM_STATUS_20261104.md, MIDTERM_VIDEO_GUIDE.md, SAFETY_AND_LICENSE_NOTES.md. 과제필요성 제외/변경계획/실험가설/실패/협업미확인 구분. 라이선스 전수검사 미완료, 자체코드라이선스팀미정.

그래프 분석도구는 배치 소스변경을 피하려 results/midterm-presentation-20261104-01/build_figures.py, build_comparison.py에 있음. 기존 ReportLab(시스템 python3, 새설치없음)로 실제 저장측정 PDF/SVG/CSV 생성. 첫 도구 currently1차nominal-r1 대표기록; 2차완료후 이를2차로 바꾸고 재생성. 두 번째는 2차8회 모두끝나야실행하며 개별2반복+실패포함 간격막대생성. PDF→PNG pdftoppm으로내보내서확인/PPT사용가능. 첫crossing그래프눈검사완료, 누락된중간점글리프는문구교체함(최종PNG재생성필요).

남은 순서: 2차8회 끝/성적확인→같은소스로 보행자 distance 비교4회(nominal,no-ped×2, scopepedestrian) 권장→최종자료/그래프/기록집계→run_demo 기본v20승격/team_check최신파일확인/README상충정리→자동회귀+최종wrapper주행검사→소스최종스냅샷/기록. 배치실행중엔 docs/results분석만수정.

영상: scripts/convert_demo_video.py 기존GStreamer H264MP4변환기 합성영상/Firefox디코딩확인. 실제시연영상녹화아직안함. Ubuntu공식 기본녹화CtrlAltShiftR→영역선택→녹화시작/상태버튼중지 안내를검증해 문서화했다. 실제데스크톱녹화는 사용자가보여줄영역선택/시작 확인이필요. 아직 실제영상완료로표시금지. 임의비공개창녹화금지.

---
아래는 과거 인계이며 현재 실행 상태와 다르다.

# 진행 중 — 2026-11-04 중간발표 목표 개발

최우선 이어갈 작업은 docs/MIDTERM_TARGETS.md. 사용자요청1~4/6~13을구현·검증중이며Autoware/추가카메라개발은이번범위아님.

새모니터서버는exec세션18851/주소8765. 표시전용이며CARLA시간을진행하지않음. 새UI는브라우저F5필요. 기록재생슬라이더/후보8빨강/거리6.5m/실제예측도형/시간표를실제Firefox에서확인(results/monitor-risk-browser-20261104-01/live.png).

CARLA는기존carla-20261104-01실행유지. 현재예비16회배치가exec세션38320으로실행중. 부모명령: .venv-carla/bin/python -B scripts/yongam_experiments.py --output results/midterm-pilot-20261104-03 --repeats2 --execute. 로그results/monitor-upgrade-20261104-01/experiments-03.log. 이실험이끝나기전추가CARLA주행/맵변경금지. 비교JSON은midterm-pilot-20261104-03/comparison.json. 각개별주행결과는results직하midterm-pilot-20261104-03-조건-방법-r번호.

01/02계획폴더는상대경로버그로실행전실패. 03은 수정후 실행중이다. 기본/조기보행조건현재방법각2회완주·전체검사통과. 거리기준은오토바이구간안전간격0.5m미달중단(충돌0이지만실패). 현재fast-bike단계.

16회끝나면 algorithm_scope=pedestrian으로보행자판단만바꾸는별도비교를실행해야한다(기존03전체거리기준은교차로에서중단되어보행자까지못감). CLI --scope pedestrian --cases nominal,no-ped --repeats2 --execute --output results/midterm-ped-pilot-20261104-01 권장. 기존기본맵v13유지. baseline최초후재위험미반응버그수정으로초기폐루프기록과소스버전차이있음. 첫정지중실패라판정일치감사후개발예비시험으로설명.

소스스냅샷은main실행시작시캡처하도록수정했고source_sha256추가. methods와main시나리오관리는분리. 앞으로결과를계산할때yongam_experiments.metrics최신함수로재집계해야한다. 부모38320은이전metrics정의를로드했으므로비출현구간에도달하지못했는데오제동없음으로기록될수있음. 최신metrics는미도달시None이며재집계필수.

끝나면정확한전체보고서·목표체크리스트·회귀검사·현재기본설정v20승격·사용자브라우저F5안내·중요변경progress기록. 최신기본wrapper아직v19(현재소스동작은업그레이드됐음). complete-signal-v20새설정. 전체최신회귀log tests-validated.log확인필요. 이메일ZIP/GitHub변경없음.

---
이하 과거 기록

# 최신 재개 기록 — 2026-11-04 최종

현재 CARLA0.9.15는 carla-20261104-01/server.log로 실행 중. 최신 맵 yongam_t_leftonly_map.xodr / 배경 korean-shops-signal-v13 / 주행v19. run_demo.sh prepare-signal/signal 기본값을 이 쌍으로 승격했고 monitor 명령을 추가했다. 기존 이메일 ZIP은 변경하지 않았다. 사용자는 팀원에게 직접 발송했다고 확인했다.

완료: 우회전 전 순간 제동 원인은31m앞 A 도달시각 약12초를4초로 잘라 물체4초뒤 위치와 비교한 오류. 현재35m 점유검사는 유지하고 예측은 실제4초이내 도달지점만 비교하도록 수정. 가까운 진입물체·현재점유 차단 회귀검사 유지. actual01은 실패, 수정후 actual02와 최종 wrapper시험 team-signal-20261104-181125-21689는 전체 검증 통과. 최종125.733초/오류·충돌0/settings복구확인. 112개 회귀 통과.

표시 모니터 완료: scripts/yongam_telemetry.py / serve_yongam_monitor.py / ui/telemetry.html, localhost8765. 기존 LiDAR/검출후보/자기속도/제어 사본5Hz. 최종577샘플/송신오류0. 시험관리/평가의 객체 정답 제외, 센서판단 이벤트의 전체시각 맞춤/주차에서도유지, 최근30시뮬레이션초 속도그래프/후보라벨겹침방지. 브라우저 실제 저장값 캡처는 results/monitor-preview-20261104-03/live.png(저장기록임). 첫실시간창캡처는 종료측정값. 추가센서·설치·ROS2연결 없음.

사용자가 CARLA창만 보인다고 알려왔다. 이 화면은 CARLA내부HUD가 아니라 별도 브라우저이며 자동으로옆에붙는 방식이아님을 설명했다. xdg-open만으로 현재작업화면에안보여 전용Firefox프로필로 새 GUI창을 실행했다(results/monitor-desktop-20261104-01/browser-wayland.log, exec세션4480). X11강제Firefox는 display접근실패, 기본Wayland실행은정상유지. 데스크톱수동좌우배치가필요할수있다. 서버8765는기존17017 유지. 같은서버중복실행금지. 주행이끝나지금은마지막측정값이고 다음실행부터LIVE갱신된다.

연구문서는 docs/RESEARCH_SCOPE.md. 교차로맞은편·오토바이와 정차차량뒤보행자 모두핵심. 비교방법/지표/정답경계/남은근거를명시했다. TAAS/EuroNCAP공식목록만재확인했으며 특정사고수·공식시험직접재현·비교성공률은아직없음. 추가핵심작업은동일조건비교/비출현/반복시험/통계·사례대응/팀원PC재현. 현재로컬수정GitHub미게시, 이메일스냅샷과차이가있다. 모니터포함주행이항상30FPS라고주장하지말것.

---
이하 과거 재개 메모(최신 실행 안내로 사용하지 않음)

# 최신 재개 기록 — 2026-11-04

아래11월3일v17 메모는 과거 실험 기록이며 실행 안내가 아니다.



현재 맵 yongam_t_leftonly_map.xodr / 배경 korean-shops-signal-v13.json / 주행v18. 접근로 좌회전 신호 하나, 원형 적색·녹색 좌회전 표시, 우회전 차로에 별도 신호 없음. 우회전 추가 신호 실험은 폐기했다.

실제 complete-signal-20261103-15 완주126.87초/충돌0. 약52.77초 T자 전 센서 제동으로 무정차 기준 실패. outer_perception의 실제 blocker를 기록하도록 추가했고 v19에 표시 전용 telemetry를 켰다. v19 통합 실제 주행은 아직 하지 않았다. 단위 검사와 실제 주행을 구분할 것. 센서 안전 기준을 완화하지 말고 새 right_blockers 기록으로 원인을 확인해야 한다.

새 코드: yongam_telemetry.py / serve_yongam_monitor.py / ui/telemetry.html. localhost8765에서 기존 LiDAR·속도·제어 사본을 표시한다. 새 센서/설치 없음. 이전 모니터 단위검사에서 period0 보고값 나눗셈 오류를 고쳤다. 실제 브라우저/주행/성능은 검증 전.

발표는 실제 구현에 맞춘다. 교차로 맞은편 차량·오토바이와 정차 차량 뒤 보행자 모두 핵심 상황이다. 하나만 선택하지 않는다. 미완료는 docs/professor-feedback-audit-20261103.md를 참고한다. 비교실험·통계·사례 대응은 아직 성과로 주장하지 않는다.

이메일 공유 요청: START_HERE_2026-11-04.md, run_email_demo.sh, EMAIL_BODY_2026-11-04.txt와 최신 코드를 새 ZIP으로 정리한다. 기본 run_demo의 과거v15/v9는 승격하지 않고 이메일 wrapper에 최신v18/v13을 명시했다. 모니터는 선택 drive-monitor/v19로만 제공. 과거 evidence 전체 대신 최근 actual15 CSV/요약/검증 결과 포함. 원격 업로드/이메일 전송은 하지 않는다.

---

# 현재 작업 상태 — 2026-11-03 (T자 연출 작업 중)

사용자 최신 요청: T자 1차로 좌회전 전용/2차로 우회전 전용, 주황B는 1차로 좌회전 대기, A는 마지막 정차 차량과 B 사이에서 2차로로 변경 후 바로 우회전. 직좌는 출발/중앙 각각1개, T자 좌/우 표시도 각각1개. T자 횡단보도3개를 보도끼리 연결. 적색 무시가 아니라 우회전 전용 녹색 화살표를 추가하는 합법적 무정차 방식을 설명하고 구현 중이다. 기존 어린이/오토바이/내리막/주차 연출은 유지한다.

개발 중 설정: configs/yongam/complete-signal-v17.json, 배경 maps/yongam-parking-v3/korean-shops-signal-v12.json, 맵 yongam_t_lanes_map.xodr, 도색 direction-markings-v5.json. 아직 최신 성공으로 승격하지 않았으며 run_demo 기본은 주행v15/배경v9다. 최종 기본 승격은 새 전체 검증 통과 후 할 것.

구현: yongam_t_lane_scenario.py (B 좌회전202→5 s30 종료, A 우회전201), yongam_parking.outer_body_route의 t_lane_scenario 옵션 (A 차선변경s80~98), expand 새 옵션 및 main 두 경로 생성에 전달. 마지막 정차 P5/P6/P7 위치s63/70/77로 간격 조정. A가 바깥 차로로 변경한 뒤 고정 1차로 추종 제어를 적용하지 않으며 기존 라이다의 계획 경로 점유/예측 점유를 확인한다. 판단에 B 정답은 넘기지 않는다.

맵 builder build_yongam_t_lane_map.py는 기존 원본 yongam_signal_map.xodr를 보존하고 새 파일에만91001 유효차로-1/새91004 유효차로-2 및T자 crosswalk객체91011~13을 추가했다. yongam_t_crosswalks.py가 실제 보도6끝점 연결을 검사하고 그린다. 일반painter는 T910_crosswalk 이름 객체를 중복 도색하지 않고 clear_ranges로 횡단보도 주변 중앙선/차선도 지운다. 메타데이터 총crosswalk좌표35개. native흰/녹색 화살표 시각 overlay는 실제 신호상태와 같게 그리지만 A 판정은 native API다.

검사: 회귀103개 통과. 기존v15/실제10을 새 verifier로 재검증해 기존 전체 검사 통과했다. verify_yongam_t_signal.py/flow.py는 새 시나리오일 때에만 별도 기준(B 좌회전 대기/녹색, A 2차로 녹색 우회전·무정차)을 검사하고 구설정 기준은 유지한다.

실제 실패: complete-signal-20261103-11에서 CARLA Signal11 crash(서버로그 carla-20261103-01). 재시작 후12에서는 T자 A 2차로/적색1초정지 우회전까지 확인했으나 B가 좌회전 후 먼쪽 도로5 코너에서 차체 이탈로 중단됐다. B 종료를 도로5 s100→30으로 단축(현재 소스), 불필요한 먼쪽 코너 제거. 이후 사용자가 우회전 무정차를 요청하여 우회전 전용 녹색 신호 방식으로v17 변경했다.

complete-signal-20261103-13은 주행 시작 전 신호 매핑 검사에서 중단. native 새91004는 실제 생성됐으나 get_opendrive_id가 빈값이고 지도 get_traffic_light(landmark)도None이었다. 기둥t=-11이 보도 끝과 같아 builder에서t=-10.8(20cm안쪽)으로 수정했다. 이 수정이 native ID를 해결했는지는 아직 미확인. 다른3개 native ID는 정상. 필요하면 정확한 landmark위치/실제 actor위치로 한 개를 엄격히 대응시키는 방법 또는 신호 위치 추가 보정을 검토할 것. 임의 actor index로 매핑하지 말 것.

배경 scene-signal-20261103-07은 t=-11 초기4신호/횡단보도3 버전. 해당 xodr원문을 executed-map.xodr로 해시 일치 확인 후 보존했다. scene08은 t=-10.8로 재구성 중 한도중단되어 폴더만 있고 manifest없음. 그 뒤 CARLA 프로세스도 없음을 확인했다. 현재 서버를 results/carla-20261103-03/server.log에 새로 켰다. 다음은 새 배경09(08재사용말기) 로드→4신호 ID 확인→코너 마감→전체 actual14→검증→실제 화면→기본 승격/기록이다.

원격 공유 없음. 마지막 Github는11월2일 d0d38359a60b66ff0c77f00875da2c78c6c0458d. 게시clone deliverables/github-publish-20261101 별도. 원본루트 git add . 금지. 최신 성공한 주행은 v15 results/complete-signal-20261103-10 (북향 M추월/바닥 포함)이다. 실험 실패를 성공과 구분한다. 새 설치/드라이버 변경 없음. 사용자에게 60초 이상 업데이트 없이 두지 않는다.

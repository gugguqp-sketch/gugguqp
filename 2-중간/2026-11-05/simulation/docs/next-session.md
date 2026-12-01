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

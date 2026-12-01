# 차량 1대 주행·정지 시험을 3회 다시 실행하는 방법

이번 검증 결과는 `results/repeat-three-20260924-174219/`에 있습니다. 3회 모두 주행·정지·저장·정리 완료, 종료 코드 0입니다. 이는 절차 점검이며 통계적 성능이나 완전한 결정성의 증명이 아닙니다.

## 실행 전 조건

- Ubuntu에서 프로젝트의 기존 `.venv-carla`를 사용합니다. 설치/다운로드는 필요하지 않습니다.
- CARLA 서버는 한 개만 사용합니다. 실제 Ubuntu 터미널에서 다음 읽기 전용 명령으로 확인합니다.

```bash
pgrep -af '^/home/jm8973/autonomous-driving-sim/carla-0.9.15/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping '
```

- 서버가 없으면 이 반복 명령으로 새로 시작하지 않습니다. 기존 저사양 실행 방법으로 서버를 준비하는 단계가 먼저 필요합니다. 여러 개이면 중단합니다.
- Town01과 CARLA 서버/API 0.9.15가 필요합니다. 맵이 다르면 코드가 실패하며, 맵 변경은 사용자 확인 후 별도로 진행합니다.
- 비동기 모드가 필요합니다. 이번 기록의 fixed_delta_seconds는 None, substepping=True, max_substep_delta_time=0.01, max_substeps=10입니다. 코드가 설정을 변경하지 않습니다.
- 차량/보행자/센서가 남아 있으면 실행하지 않습니다. 시험 코드도 이를 확인하고 중단합니다.
- 이번 날씨는 강수량40/젖음80을 포함합니다. 전체 값은 run-01/conditions.json에 있습니다. 아래 재실행은 새 묶음 내부 조건을 서로 비교하며, 과거 묶음과 환경이 같다고 자동 보장하지 않습니다.
- 기록할 위치·날씨·차량 등 조건을 먼저 확인하고 실행합니다. 난수를 쓰지 않아 시드는 적용 대상 없음입니다. 서버의 절대 시간과 신호등 상태를 초기화하지 않습니다.

## 재실행 명령 (현재 작업에서 다시 실행하지 않음)

아래 명령은 새 결과 폴더를 만들고 기존 시험 코드를 순서대로 정확히 3회 호출합니다. 각 회차는 차량 1대만 생성하며, 제한 시간은 시뮬레이션15초/실제60초, 제거 확인 대기는 별도 최대5초입니다. 실패하면 그 자리에서 멈추므로 결과 폴더의 로그를 확인합니다. 성공한 경우에만 다음 회차로 넘어갑니다.

차량의 가속·제동은 자동으로 시작합니다. `--auto-start`는 사용자가 화면을 확인했다는 뜻이 아닙니다. CARLA 창을 닫거나 다른 클라이언트로 설정을 바꾸지 않습니다.

```bash
/home/jm8973/autonomous-driving-sim/.venv-carla/bin/python -B - <<'RUN'
from pathlib import Path
from datetime import datetime
import subprocess
import sys
root = Path('/home/jm8973/autonomous-driving-sim')
server = subprocess.run(['pgrep', '-af', '^/home/jm8973/autonomous-driving-sim/carla-0.9.15/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping '], capture_output=True, text=True)
if len(server.stdout.strip().splitlines()) != 1:
    raise SystemExit('CARLA 서버 한 개가 필요합니다. 서버를 새로 시작하지 않고 중단합니다.')
batch = root / 'results' / datetime.now().strftime('repeat-three-%Y%m%d-%H%M%S')
batch.mkdir(exist_ok=False)
print('결과 폴더:', batch, flush=True)
for number in range(1, 4):
    name = f'run-{number:02d}'
    command = [sys.executable, '-B', '-u', str(root/'scripts/minimal_drive_stop.py'), '--auto-start']
    if number > 1:
        command += ['--reference-conditions', str(batch/'run-01/conditions.json')]
    command += ['--output', str(batch/name)]
    with (batch/f'{name}.terminal.log').open('x') as log:
        completed = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    with (batch/f'{name}.exit-code.txt').open('x') as code:
        code.write(str(completed.returncode)+'\n')
    print(name, '종료 코드:', completed.returncode, flush=True)
    if completed.returncode != 0:
        raise SystemExit('실패: 다음 회차를 실행하지 않습니다. 해당 로그를 확인하세요.')
subprocess.run([sys.executable, '-B', str(root/'scripts/compare_drive_stop.py'), '--batch', str(batch)], check=True)
RUN
```

사용자 승인 범위 안에서 실행합니다. 서버는 마지막에도 켜진 상태로 남습니다. 종료 시 기존 Vulkan SIGSEGV가 다시 발생할 수 있으며 주행 실패와 별도로 기록해야 합니다.

## 조건과 지표 해석

- 차량: vehicle.tesla.model3, Town01 시작점0, 30m 직선 지도 구간 확인. steer=0으로 주행하며 경로 추종 알고리즘은 아닙니다.
- throttle=0.25, 주행 시뮬레이션 시간3초/시작점 거리5m/속도3m/s 중 먼저 도달하면 brake=1.
- 정지: 속도0.1m/s 이하를 1초 유지. 가속 전에도 0.1m/s 이하여야 합니다.
- `conditions.json`에는 생성 위치·회전, 경로 점, 제어 설정, 차량 blueprint 속성, 날씨, 월드 설정, 시드 적용 여부가 기록됩니다.
- 설정 일치와 실제 물리 상태의 동일성은 다릅니다. 이번 세 회차의 가속 직전 XY/회전은 일치했지만 Z는 최대 약0.000062m, 초기 속도는 약0.0036~0.0043m/s로 미세하게 달랐습니다.
- 동기 모드는 클라이언트가 진행 시점을 결정하는 방식이고, 고정 시간 간격은 매 물리 단계의 시뮬레이션 시간을 일정하게 하는 설정입니다. 기존 코드는 비동기 수신을 전제로 하므로 이번 절차 확인에서는 변경하지 않았습니다. 정밀한 제어 비교를 원하면 이후 별도 설계·검증이 필요합니다.
- `trial_sim_s`: 측정 구간의 시뮬레이션 시간. `trial_wall_s`: 같은 구간의 실제 경과 시간. `program_wall_s`: 연결·정리·마지막 화면 유지 등을 포함한 프로그램 전체 실제 시간.
- `brake_to_low_speed_sim_s`: 제동 명령 행부터 최종 지속 저속 구간 시작까지의 시뮬레이션 시간. `brake_to_confirmed_stop_sim_s`에는 1초 유지 판정이 추가됩니다.
- `sampled_stopping_distance_xy_m`: 위 제동→저속 구간 CSV 좌표의 XY 평면 거리를 합한 값. 반응거리나 장애물 인지 거리가 아니며, 표본 사이 이동과 명령 전달 지연의 한계가 있습니다.
- 위치/거리 m, 속도 m/s, 시간 s. throttle/brake/steer는 무차원 명령값입니다.
- 이번 제어는 팀 코드의 고정 입력/조건 제동입니다. autopilot/공식 에이전트/센서/장애물 인식은 사용하지 않았습니다. 충돌과 FPS는 미측정입니다.

## 결과 파일과 한계

각 run 폴더에 CSV·조건·설정·요약, 바깥에 실행 로그와 종료 코드가 있습니다. comparison.csv/json/md는 세 회차 지표와 일치 검증을 담습니다. 결과가 누락되거나 조건이 다르면 비교 코드는 오류를 냅니다.

이번 장비에서는 저사양 화면과 차량1대의 짧은 시험3회를 완료했습니다. 제동 시간과 거리에는 차이가 있었으며 가변 시간 간격/명령 적용 시점/미세한 물리 상태 등이 통제되지 않아 원인을 하나로 단정하지 않습니다. 센서 부하, 다수 차량, 장시간 안정성, 충돌, 높은 수준의 자율주행, 통계적 신뢰도는 검증하지 않았습니다.

시험 후 한 시점의 가용 RAM은 약5.64GiB, swap 사용은 약681MiB였습니다. 최대 사용량을 측정하지 않았고 swap 원인을 CARLA 하나로 단정할 수 없습니다. 기존 Vulkan 종료 문제는 여전히 미해결입니다.

"""근접 조건 15회 자동 실행 스크립트(서버 5회마다·오류 뒤 재시작). 사용: DEMO_PYTHON=... CARLA_ROOT=... python close15.py [시작 회차-1]"""
import json, os, signal, socket, subprocess, sys, time
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2] / "lidar-fusion"  # 2026-12-13/lidar-fusion
os.chdir(ROOT)
PY = os.environ['DEMO_PYTHON']  # CARLA Python API가 설치된 Python 실행 파일
base = dict(os.environ, DEMO_PYTHON=PY, CARLA_ROOT=os.environ['CARLA_ROOT'])  # CARLA_ROOT: CARLA 0.9.15 압축 해제 폴더
START = int(sys.argv[1]) if len(sys.argv) > 1 else 0
out = Path('results/close15-1213' if START == 0 else f'results/close15-1213-from{START+1:02d}'); out.mkdir(parents=True, exist_ok=False)
N = 15
frames = [round(70 + 16*i/(N-1)) for i in range(N)]
xs = [round(-26.0 - 0.2*i, 1) for i in range(N)]
cases = [dict(case_id=f'D{i+1:02d}', scope='full', space_frame=f, walker_x_trigger=x, run=False, bike_seed=7, snow_seed=72)
         for i,(f,x) in enumerate(zip(frames,xs))]
(out/'plan.json').write_text(json.dumps(cases[START:], indent=2))
procs = {}
def port_open(p):
    s = socket.socket(); s.settimeout(1)
    try: s.connect(('127.0.0.1', p)); return True
    except OSError: return False
    finally: s.close()
def stop(name):
    p = procs.pop(name, None)
    if p and p.poll() is None:
        try: os.killpg(p.pid, signal.SIGTERM)
        except ProcessLookupError: pass
        try: p.wait(30)
        except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL)
    if name == 'carla':
        for _ in range(60):
            if subprocess.run(['pgrep','-f','[/]CarlaUE4-Linux-Shipping'], capture_output=True).returncode != 0 and not port_open(2000): break
            time.sleep(1)
        else:
            subprocess.run(['pkill','-9','-f','[/]CarlaUE4-Linux-Shipping']); time.sleep(3)
def server_ok():
    r = subprocess.run(['bash','run_demo.sh','check-server'], env=base, capture_output=True, text=True, timeout=120)
    return '검사 결과: 통과' in r.stdout
def start_server():
    stop('carla')
    for _ in range(30):
        if not port_open(2000): break
        time.sleep(1)
    log = (out/'carla-server.log').open('a')
    procs['carla'] = subprocess.Popen(['bash','run_demo.sh','server'], env=base, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    for _ in range(40):
        time.sleep(5)
        try:
            if server_ok(): return True
        except subprocess.TimeoutExpired: pass
    return False
def start_monitor():
    stop('monitor')
    log = (out/'monitor.log').open('a')
    procs['monitor'] = subprocess.Popen(['bash','run_demo.sh','monitor','--port','8778'], env=base, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
try:
    if not start_server(): print('서버 시작 실패', flush=True); sys.exit(1)
    start_monitor(); time.sleep(3)
    need_restart = False
    for k, case in enumerate(cases[START:]):
        if k and (k % 5 == 0 or need_restart):
            print('서버 재시작', '(오류 뒤)' if need_restart else '(5회마다)', flush=True)
            if not start_server(): print('서버 재시작 실패', flush=True); break
            need_restart = False
        env = dict(base, DEMO_SIM_HZ='20', VALIDATION_PYTHON=sys.executable,
                   DEMO_PYTHON=str(ROOT/'scripts/validation_python.sh'), EGO_SPEED='2.45', VALIDATION_CASE=json.dumps(case))
        before = set(Path('results').glob('demo-cross-truck-parking-*'))
        print(case, flush=True)
        with (out/(case['case_id']+'.log')).open('w') as log:
            proc = subprocess.run(['bash','run_demo.sh','demo-cross-truck-parking','hybrid','72','7'], env=env, stdout=log, stderr=subprocess.STDOUT)
        new = set(Path('results').glob('demo-cross-truck-parking-*')) - before
        folder = new.pop() if len(new) == 1 else None
        outcome = 'error'
        if folder and (folder/'summary.json').exists():
            outcome = json.loads((folder/'summary.json').read_text())['outcome']
        rec = dict(case, folder=folder.name if folder else None, exit_code=proc.returncode, outcome=outcome, extra_folders=len(new))
        with (out/'runs.jsonl').open('a') as fh: print(json.dumps(rec), file=fh)
        print(rec['folder'], outcome, flush=True)
        if outcome == 'error': need_restart = True
finally:
    stop('monitor'); stop('carla')
    print('서버·모니터 종료', flush=True)

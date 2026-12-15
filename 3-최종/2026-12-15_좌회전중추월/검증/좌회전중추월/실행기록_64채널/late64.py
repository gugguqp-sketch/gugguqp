import json, os, signal, socket, subprocess, sys, time
from pathlib import Path
ROOT = Path("<경로>/gugguqp/3-최종/2026-12-15_좌회전중추월/lidar-fusion")
os.chdir(ROOT)
PY = os.path.expanduser('~/다운로드/team-final/autonomous-driving-sim/.venv-carla/bin/python')
base = dict(os.environ, DEMO_PYTHON=PY, CARLA_ROOT='<경로>/carla')
for k in ('YONGAM_SNOW_FILTER','LATE_OVERTAKE','LIDAR_CHANNELS','LIDAR_HZ','LIDAR_PPS','TRACKER_UPDATE_S','TRACKER_WINDOW_S','TRACKER_ALONG_GATE_SPEED','REAR_FOLLOW_FILTER','DEMO_SIM_HZ','EGO_SPEED'): base.pop(k, None)
out = Path('<경로>/gugguqp/3-최종/2026-12-15_좌회전중추월/검증/좌회전중추월/실행기록_64채널')
out.mkdir(parents=True, exist_ok=True)
CASES = {c['case_id']: c for f in ('근접15회','근접5회') for c in json.load(open(f'<경로>/gugguqp/3-최종/2026-12-13/검증/{f}/plan.json'))}
COND = {'L64': dict(LATE_OVERTAKE='1', LIDAR_CHANNELS='64', LIDAR_PPS='220000', YONGAM_SNOW_FILTER='classic-fast'), 'L': dict(LATE_OVERTAKE='1'), 'LF': dict(LATE_OVERTAKE='1', REAR_FOLLOW_FILTER='1'), '기준': {}, 'F': dict(REAR_FOLLOW_FILTER='1'), 'CF': dict(TRACKER_UPDATE_S='.049', REAR_FOLLOW_FILTER='1'), 'G2': dict(TRACKER_UPDATE_S='.049', TRACKER_ALONG_GATE_SPEED='28'), '기준재현': {}, 'C': dict(TRACKER_UPDATE_S='.049'),
        'B': dict(LIDAR_HZ='20', LIDAR_PPS='440000', TRACKER_UPDATE_S='.049', TRACKER_WINDOW_S='.051')}
plan = [(c, f'R{f}') for f in (120,135,150,165,180,195,210) for c in ('L64',)] or [('기준재현','D14')] + [('C',c) for c in ('D14','D15','C05','D13')] + [('B',c) for c in ('D14','D15','C05','D13')]
only = sys.argv[1:]  # 예: C:D14 B:D14
if only: plan = [tuple(a.split(':')) for a in only]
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
    queue = [(cond, cid, 1) for cond, cid in plan]
    k = -1
    while queue:
        cond, cid, attempt = queue.pop(0); k += 1
        if k and (k % 3 == 0 or need_restart):
            print('서버 재시작', flush=True)
            if not start_server(): print('서버 재시작 실패', flush=True); break
            need_restart = False
        rear = cid.startswith('R')
        case = dict(case_id=cid, scope='full', space_frame=int(cid[1:]), walker_x_trigger=-26.0, run=False, bike_seed=7, snow_seed=72) if rear else dict(CASES[cid])
        case['condition'] = cond
        extra = {} if rear else dict(DEMO_SIM_HZ='20', EGO_SPEED='2.45')
        env = dict(base, VALIDATION_PYTHON=sys.executable, DEMO_PYTHON=str(ROOT/'scripts/validation_python.sh'),
                   VALIDATION_CASE=json.dumps({k2:v for k2,v in case.items() if k2!='condition'}), **extra, **COND[cond])
        scen = ['demo-rear-bike','hybrid','72'] if rear else ['demo-cross-truck-parking','hybrid','72','7']
        prefix = scen[0] + '-'
        if rear:
            with (out/f'{cond}_{cid}_prepare.log').open('w') as plog:
                pr = subprocess.run(['bash','run_demo.sh','prepare-signal'], env=base, stdout=plog, stderr=subprocess.STDOUT)
            print('prepare 종료코드', pr.returncode, flush=True)
        before = set(Path('results').glob(prefix+'2*'))
        print(cond, cid, COND[cond], flush=True)
        with (out/f'{cond}_{cid}.log').open('w') as log:
            proc = subprocess.run(['bash','run_demo.sh',*scen], env=env, stdout=log, stderr=subprocess.STDOUT)
        new = set(Path('results').glob(prefix+'2*')) - before
        folder = new.pop() if len(new) == 1 else None
        outcome = 'error'
        if folder and (folder/'summary.json').exists():
            outcome = json.loads((folder/'summary.json').read_text())['outcome']
        rec = dict(condition=cond, case_id=cid, attempt=attempt, folder=folder.name if folder else None, exit_code=proc.returncode, outcome=outcome, extra_folders=len(new))
        with (out/'runs.jsonl').open('a') as fh: print(json.dumps(rec, ensure_ascii=False), file=fh)
        print(rec['folder'], outcome, flush=True)
        if outcome == 'error':
            need_restart = True
            if attempt == 1:
                (out/f'{cond}_{cid}.log').rename(out/f'{cond}_{cid}_오류1회차.log')
                queue.insert(0, (cond, cid, 2))
                print('오류 → 서버 재시작 후 같은 회차 재시도', flush=True)
finally:
    stop('monitor'); stop('carla')
    print('서버·모니터 종료', flush=True)

"""이 PC에서만 접근하는 LiDAR 모니터와 눈 필터 조작."""
import argparse
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
from pathlib import Path
import re
from tempfile import NamedTemporaryFile
import time
from uuid import uuid4
from urllib.parse import urlsplit,parse_qs

ROOT=Path(__file__).resolve().parents[1]
RESULTS=ROOT/'results'
SNOW_COMMAND = 'snow-filter-command.json'

def archive(run):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,150}',run):raise ValueError('기록 이름 오류')
    p=(RESULTS/run).resolve()
    if p.parent!=RESULTS.resolve() or not (p/'monitor-history.json').is_file():raise ValueError('완료된 모니터 기록 없음')
    return p

def verification(value):
    try:
        p=archive(value['run_id']);verification_file=p/'verified-stopline.json'
        if not verification_file.is_file():verification_file=p/'verified-empty-entry.json'
        if not verification_file.is_file():verification_file=p/'verified-random-route.json'
        v=json.loads(verification_file.read_text())
        value.setdefault('evaluation',{})['verified_all_passed']=v['all_criteria_passed']
        value['evaluation']['verified_scope']='빈 교차로 단독 검사' if verification_file.name=='verified-empty-entry.json' else '저장 기록 전체 검사'
        if verification_file.name=='verified-random-route.json':
            value['evaluation']['verified_scope']='랜덤 보행자 단독 구간 검사'
            value['evaluation'].update(v.get('metrics',{}))
    except (OSError,ValueError,KeyError):pass
    return value

def combined_recording(run, occupancy):
    results = RESULTS.resolve()
    run, occupancy = run.resolve(), occupancy.resolve()
    if not run.is_relative_to(results) or not occupancy.is_relative_to(results):
        raise ValueError('통합 재생 기록은 results 폴더 안에 있어야 합니다.')
    for name in ('telemetry.jsonl', 'monitor-history.json'):
        if not (run / name).is_file():
            raise ValueError(f'주행 기록 누락: {name}')
    source = (occupancy / 'index.html').read_bytes()
    marker = b'<script id="record" type="application/json">'
    _, found, tail = source.partition(marker)
    payload, closed, _ = tail.partition(b'</script>')
    if not found or not closed or not payload:
        raise ValueError('공간 관측 기록을 읽을 수 없습니다.')
    template = (ROOT / 'ui/occupancy_replay.html').read_bytes()
    return run, occupancy, template.replace(b'__OCCUPANCY_DATA__', payload, 1)


def handler(data_path, combined=None, log_requests=False):
    class Handler(BaseHTTPRequestHandler):
        def handle_one_request(self):
            try:
                super().handle_one_request()
            except (BrokenPipeError, ConnectionResetError):
                pass

        def send_json(self, code, data):
            body = json.dumps(data, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            if self.path != '/api/snow-filter':
                self.send_json(404, {'error': '지원하지 않는 요청입니다.'})
                return
            port = self.server.server_port
            if self.headers.get('Origin') not in (f'http://127.0.0.1:{port}', f'http://localhost:{port}'):
                self.send_json(403, {'error': '로컬 LiDAR 모니터에서 실행하세요.'})
                return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 512 or self.headers.get_content_type() != 'application/json':
                    raise ValueError
                request = json.loads(self.rfile.read(length))
                run = request.get('run_id')
                enabled = request.get('enabled')
                if not isinstance(run, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,150}', run):
                    raise ValueError
                if type(enabled) is not bool:
                    raise ValueError
            except (AttributeError, TypeError, ValueError):
                self.send_json(400, {'error': '필터 요청 형식이 잘못됐습니다.'})
                return
            try:
                live = json.loads(Path(data_path).read_bytes())
                scenario = live.get('metadata', {}).get('scenario', {})
                current = (live.get('run_id') == run and live.get('mode') == 'live' and not live.get('finished')
                           and time.time() - live.get('wall_epoch_s', 0) < 5 and scenario.get('snow_switch'))
                directory = (RESULTS / run).resolve()
                if not current or directory.parent != RESULTS.resolve() or not directory.is_dir():
                    raise ValueError
            except (OSError, TypeError, ValueError):
                self.send_json(409, {'error': '실시간 합성 눈 시연 중에만 바꿀 수 있어요.'})
                return
            command = dict(request_id=uuid4().hex, enabled=enabled)
            temporary = None
            try:
                with NamedTemporaryFile(mode='w', dir=directory, prefix='.snow-command-',
                                        encoding='utf-8', delete=False) as output:
                    temporary = Path(output.name)
                    json.dump(command, output)
                temporary.replace(directory / SNOW_COMMAND)
            except OSError:
                self.send_json(503, {'error': '필터 요청을 저장하지 못했어요.'})
                return
            finally:
                if temporary is not None:
                    temporary.unlink(missing_ok=True)
            self.send_json(202, command)

        def do_GET(self):
            parsed=urlsplit(self.path);path=parsed.path;args=parse_qs(parsed.query)
            if path=='/':body=(ROOT/'ui/telemetry.html').read_bytes();content='text/html; charset=utf-8'
            elif path=='/demo':body=(ROOT/'ui/drive_demo.html').read_bytes();content='text/html; charset=utf-8'
            elif path == '/clearance':
                body = (ROOT / 'ui/height_clearance.html').read_bytes()
                content = 'text/html; charset=utf-8'
            elif path == '/api/clearance':
                try:
                    body = (RESULTS / 'live-monitor' / 'clearance.json').read_bytes()
                except FileNotFoundError:
                    body = b'{"live":null,"cases":{}}'
                content = 'application/json; charset=utf-8'
            elif combined and path == '/combined':
                body = (ROOT / 'ui/combined_replay.html').read_bytes()
                content = 'text/html; charset=utf-8'
            elif combined and path == '/combined-space/index.html':
                body = combined[2]
                content = 'text/html; charset=utf-8'
            elif combined and path in ('/combined-space/path-evidence.csv', '/combined-space/summary.json'):
                file = combined[1] / Path(path).name
                if not file.is_file():
                    self.send_error(404)
                    return
                body = file.read_bytes()
                content = 'text/csv; charset=utf-8' if file.suffix == '.csv' else 'application/json; charset=utf-8'
            elif path=='/drive_demo.js':body=(ROOT/'ui/drive_demo.js').read_bytes();content='text/javascript; charset=utf-8'
            elif path=='/lidar_scene.js':body=(ROOT/'ui/lidar_scene.js').read_bytes();content='text/javascript; charset=utf-8'
            elif path=='/api/telemetry':
                try:body=json.dumps(verification(json.loads(Path(data_path).read_bytes())),ensure_ascii=False).encode()
                except (OSError,ValueError):body=json.dumps(dict(phase='시연 시작을 기다리고 있어요',finished=False,mode='waiting')).encode()
                content='application/json; charset=utf-8'
            elif path=='/api/runs':
                runs=sorted(RESULTS.glob('*/monitor-history.json'),key=lambda p:p.stat().st_mtime,reverse=True)[:250]
                body=json.dumps([p.parent.name for p in runs]).encode();content='application/json'
            elif path=='/api/comparisons':
                reports=[]
                for p in sorted(RESULTS.glob('midterm-*/comparison.json'),key=lambda p:p.stat().st_mtime,reverse=True)[:5]:
                    try:reports.append(dict(name=p.parent.name,**json.loads(p.read_text())))
                    except (OSError,ValueError):continue
                body=json.dumps(reports,ensure_ascii=False).encode();content='application/json; charset=utf-8'
            elif path in ('/api/history','/api/replay'):
                try:
                    run = args.get('run', [''])[0]
                    p = combined[0] if combined and run == '@combined' else archive(run)
                    if path=='/api/history':
                        value=json.loads((p/'monitor-history.json').read_text());verification(value['latest'])
                    else:
                        value=[]
                        with (p/'telemetry.jsonl').open() as f:
                            for line in f:
                                d=json.loads(line);d.update(mode='recorded',finished=False,wall_epoch_s=None);value.append(d)
                                if len(value)>4000:raise ValueError('표시 기록 범위 초과')
                    body=json.dumps(value,ensure_ascii=False).encode();content='application/json; charset=utf-8'
                except (OSError,ValueError):self.send_error(404,'기록 없음');return
            else:self.send_error(404);return
            self.send_response(200);self.send_header('Content-Type',content);self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)
        def log_message(self, *args):
            if log_requests:
                super().log_message(*args)
    return Handler

if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', type=int, default=8765)
    p.add_argument('--file', type=Path, default=RESULTS / 'live-monitor/telemetry.json')
    p.add_argument('--combined-run', type=Path)
    p.add_argument('--combined-occupancy', type=Path)
    p.add_argument('--log-requests', action='store_true')
    a = p.parse_args()
    if bool(a.combined_run) != bool(a.combined_occupancy):
        p.error('--combined-run과 --combined-occupancy를 함께 지정하세요.')
    combined = None
    if a.combined_run:
        try:
            combined = combined_recording(a.combined_run, a.combined_occupancy)
        except (OSError, ValueError) as error:
            p.error(str(error))
    server = ThreadingHTTPServer(('127.0.0.1', a.port), handler(a.file, combined, a.log_requests))
    print(f'LiDAR 시연 모니터: http://127.0.0.1:{a.port}' + ('/combined' if combined else ''), flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:server.server_close()

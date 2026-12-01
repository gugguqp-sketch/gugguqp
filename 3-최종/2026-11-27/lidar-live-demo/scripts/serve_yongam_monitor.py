"""이 PC에서만 접근하는 표시 전용 모니터. CARLA에 연결하거나 tick하지 않는다."""
import argparse
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
from pathlib import Path
import re
from urllib.parse import urlsplit,parse_qs

ROOT=Path(__file__).resolve().parents[1]
RESULTS=ROOT/'results'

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

def handler(data_path):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            parsed=urlsplit(self.path);path=parsed.path;args=parse_qs(parsed.query)
            if path=='/':body=(ROOT/'ui/telemetry.html').read_bytes();content='text/html; charset=utf-8'
            elif path=='/demo':body=(ROOT/'ui/drive_demo.html').read_bytes();content='text/html; charset=utf-8'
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
                    p=archive(args.get('run',[''])[0])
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
        def log_message(self,*args):pass
    return Handler

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--port',type=int,default=8765);p.add_argument('--file',type=Path,default=ROOT/'results/live-monitor/telemetry.json');a=p.parse_args()
    server=ThreadingHTTPServer(('127.0.0.1',a.port),handler(a.file))
    print(f'표시 전용 모니터: http://127.0.0.1:{a.port}',flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:server.server_close()

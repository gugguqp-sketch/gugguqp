"""기존 Firefox/표준 라이브러리로 저장 재생·실제 후보 강조를 검증한다.

전용 임시 프로필을 사용하고 사용자의 열린 브라우저와 CARLA에는 명령하지 않는다.
시간 순으로 주요 장면의 판단 문구와 화면 너비를 검사한다.
"""
import argparse
import base64
import json
from pathlib import Path
import shutil
import socket
import subprocess
import time

ROOT=Path(__file__).resolve().parents[1]


def run(out,record):
    out=out.resolve()
    if not out.is_relative_to(ROOT/'results'):raise ValueError('결과는 프로젝트 results 아래로 지정')
    out.mkdir(parents=True,exist_ok=False);profile=out/'firefox-profile';profile.mkdir()
    assert Path(record).name==record and (ROOT/'results'/record/'telemetry.jsonl').exists()
    with socket.socket() as reservation:reservation.bind(('127.0.0.1',0));port=reservation.getsockname()[1]
    (profile/'user.js').write_text(f'user_pref("marionette.port", {port});\nuser_pref("browser.shell.checkDefaultBrowser", false);\n')
    browser=shutil.which('firefox')
    if browser is None:raise RuntimeError('기존 Firefox 없음. 자동 설치하지 않음.')
    connection=None;result={}
    with (out/'browser.log').open('w') as log:
        process=subprocess.Popen([browser,'--headless','--no-remote','--marionette','--profile',str(profile)],stdout=log,stderr=log)
        try:
            deadline=time.monotonic()+25
            while connection is None:
                try:connection=socket.create_connection(('127.0.0.1',port),timeout=2)
                except OSError:
                    if time.monotonic()>deadline:raise
                    time.sleep(.2)
            connection.settimeout(20);stream=connection.makefile('rb')
            def receive():
                length=b''
                while True:
                    byte=stream.read(1)
                    if not byte:raise RuntimeError('브라우저 연결 종료')
                    if byte==b':':break
                    length+=byte
                return json.loads(stream.read(int(length)))
            receive();counter=0
            def command(name,params):
                nonlocal counter
                counter+=1;body=json.dumps([0,counter,name,params]).encode();connection.sendall(str(len(body)).encode()+b':'+body);answer=receive()
                if answer[2] is not None:raise RuntimeError(answer[2])
                data=answer[3];return data.get('value') if isinstance(data,dict) and 'value' in data else data
            def script(code):return command('WebDriver:ExecuteScript',dict(script=code,args=[],newSandbox=True,sandbox='default'))
            command('WebDriver:NewSession',{});command('WebDriver:SetWindowRect',dict(width=910,height=1060));command('WebDriver:Navigate',dict(url='http://127.0.0.1:8778/demo?run='+record+'&at=6'))
            time.sleep(2)
            for i in range(20):
                if script('return document.querySelectorAll("#highlights button").length'):break
                time.sleep(.25)
            count=script('return document.querySelectorAll("#highlights button").length')
            for i in range(count):
                name,content,fit,title=script(f'const b=document.querySelectorAll("#highlights button")[{i}]; b.click();return [b.innerText,document.querySelector("#observations").innerText,document.body.scrollWidth<=innerWidth,document.querySelector("#headline").innerText];')
                key=name.rsplit(' ',1)[0]
                assert fit, name
                result[key]=[content,title]
                if key in ('녹색 대기','녹색 확인','차선 보정','주차 결과'):
                    shot=command('WebDriver:TakeScreenshot',dict(id=None,full=True,highlights=[]))
                    (out/f'{i}.png').write_bytes(base64.b64decode(shot))
            assert '3 / 3' in result['녹색 확인'][0] and '출발 허용' in result['녹색 확인'][1]
            assert '뒤쪽' in result['주차 결과'][0] and '차선' in result['양쪽 차선'][0]
            summary=json.loads((ROOT/'results'/record/'summary.json').read_text())
            if summary['parking'].get('background_cross_delay_s'):
                assert '출발 보류' in result['녹색 대기'][0] and '통과 대기' in result['녹색 대기'][1]
            if summary['parking'].get('lane_assist',{}).get('peak_m',0)>.005:
                assert '차선 보정' in result
            command('Marionette:Quit',dict(flags=['eForceQuit']));result['all_checks_passed']=True
        except Exception as error:
            result.update(all_checks_passed=False,error=str(error))
            (out/'verification.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
            raise
        finally:
            if connection is not None:connection.close()
            if process.poll() is None:
                process.terminate()
                try:process.wait(5)
                except subprocess.TimeoutExpired:process.kill();process.wait()
    (out/'verification.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('record',nargs='?',default='demo-cross-truck-parking-20261213-050732-111972')
    run(ROOT/'results'/('monitor-check-'+str(time.time_ns())),ap.parse_args().record)

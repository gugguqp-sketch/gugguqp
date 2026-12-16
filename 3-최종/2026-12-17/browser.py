"""저장된 통합 시연을 전용 Firefox 프로필에서 열어 표시 상태를 비교한다."""
import json
from pathlib import Path
import shutil
import socket
import subprocess
import time

import os
ROOT=Path(os.environ["DEMO_ROOT"]).resolve()


def run(out,record,):
    out=out.resolve()
    if not out.is_relative_to(ROOT/'results'):raise ValueError('결과는 프로젝트 results 아래로 지정')
    out.mkdir(parents=True,exist_ok=False);profile=out/'firefox-profile';profile.mkdir()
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

            command('WebDriver:NewSession',{})
            command('WebDriver:Navigate',dict(url='http://127.0.0.1:18876/demo?run='+record+'&at=15.25'))
            for _ in range(100):
                if script('return +document.getElementById("archive").max')>0:break
                time.sleep(.2)
            def js(code):return script('const e=x=>document.getElementById(x);'+code)
            def read():
                return js('return [e("clock").textContent,!e("snow-compare").hidden,e("lane-show").textContent,e("lane-show").getAttribute("aria-pressed"),e("map").toDataURL().length]')
            print('초기',read())
            for k in ['snow-before','snow-after','lane-show','lane-show']:
                js('e("'+k+'").click()')
                print(k,read())
            for k in range(5):
                js('e("journey").children['+str(k)+'].click()')
                print(k,read())
        finally:
            if connection:connection.close()
            process.terminate()
            process.wait(10)
if __name__=='__main__':
    import sys
    run(ROOT/'results'/('qa-browser-'+str(time.time_ns())),sys.argv[1])

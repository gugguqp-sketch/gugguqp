"""기존 Firefox/표준 라이브러리로 저장 재생·실제 후보 강조를 검증한다.

전용 임시 프로필을 사용하고 사용자의 열린 브라우저와 CARLA에는 명령하지 않는다.
--video는 별도 MP4 디코딩 점검이며 실제 시연 녹화가 아니다.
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


def run(out,record,kind='crossing',video=None):
    out=out.resolve()
    if not out.is_relative_to(ROOT/'results'):raise ValueError('결과는 프로젝트 results 아래로 지정')
    out.mkdir(parents=True,exist_ok=False);profile=out/'firefox-profile';profile.mkdir()
    samples=[json.loads(x) for x in (ROOT/'results'/record/'telemetry.jsonl').read_text().splitlines()]
    index=next(i for i,d in enumerate(samples) if d.get('decision',{}).get('kind')==kind and d.get('decision',{}).get('active') and d['ego']['brake']>.9 and any(t['id'] in d['decision'].get('ids',[]) for t in d['tracks']))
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
            command('WebDriver:NewSession',{});command('WebDriver:SetWindowRect',dict(width=1080,height=1060));command('WebDriver:Navigate',dict(url='http://127.0.0.1:8765'))
            time.sleep(2)
            script('document.getElementById("runs").value='+json.dumps(record)+';document.getElementById("load").click();')
            deadline=time.monotonic()+20
            while not script('return Number(document.getElementById("scrubber").max)>0;'):
                if time.monotonic()>deadline:raise RuntimeError('저장 기록 조회 시간초과')
                time.sleep(.2)
            script('document.getElementById("scrubber").value='+str(index)+';document.getElementById("scrubber").dispatchEvent(new Event("input"));document.getElementById("present").click();')
            time.sleep(.5)
            result=script('const c=document.getElementById("lidar"),p=c.getContext("2d").getImageData(0,0,c.width,c.height).data;let red=0;for(let i=0;i<p.length;i+=4)if(p[i]>210&&p[i+1]>70&&p[i+1]<170&&p[i+2]>70&&p[i+2]<180)red++;return {badge:document.getElementById("connection").textContent,focus:document.getElementById("focus").textContent,tracker:document.getElementById("tracker").textContent,redPixels:red,timeline:document.getElementById("timeline").textContent,record:document.getElementById("run").textContent,presentation:document.body.classList.contains("presentation")};')
            if result['badge']!='저장 기록' or result['record']!=record or result['redPixels']<10 or '관심 후보 없음' in result['focus']:raise RuntimeError('실제 제동 후보 표시 불일치: '+json.dumps(result,ensure_ascii=False))
            # 실제 위험 후보가 재구성 시점에도 보이는지, 뒤쪽 위협은 후방으로
            # 전환되는지 확인한다. 차량 종류나 정답 좌표를 표시 입력에 넣지 않는다.
            result['perspective']=script('''const canvas=document.getElementById('frontview'),pixels=canvas.getContext('2d').getImageData(0,0,canvas.width,canvas.height).data;let red=0;for(let i=0;i<pixels.length;i+=4)if(pixels[i]>210&&pixels[i+1]>70&&pixels[i+1]<170&&pixels[i+2]>70&&pixels[i+2]<180)red++;return {redPixels:red,visibleIds:JSON.parse(canvas.dataset.visibleIds),direction:Number(canvas.dataset.direction),focusedIds:JSON.parse(canvas.dataset.focusedIds),caption:document.getElementById('viewcaption').textContent};''')
            view=result['perspective']
            if view['redPixels']<10 or not set(view['visibleIds']).intersection(view['focusedIds']):raise RuntimeError('시점 화면의 실제 제동 후보 누락')
            result['projection']=script('''const e={x:0,y:0,z:0,yaw:0},c=window.wrappedJSObject.LidarScene.camera(e,[],600,260),r=window.wrappedJSObject.LidarScene.camera(e,[],600,260,-1);return {front:c.project([10,0,1.6]),behind:c.project([-10,0,1.6]),right:c.project([10,2,1.6]),rear:r.project([-10,0,1.6]),near:c.segment([0,1,0],[10,1,0])};''')
            project=result['projection']
            if project['behind'] is not None or abs(project['front'][0]-300)>1e-6 or project['right'][0]<=300 or project['rear'] is None or project['near'] is None:raise RuntimeError('시점 좌표 변환/근접면 자르기 검사 실패')
            script("document.getElementById('viewrear').click();")
            result['manual_rear']=script("return document.getElementById('frontview').dataset.direction==='-1' && document.getElementById('viewrear').getAttribute('aria-pressed')==='true';")
            if not result['manual_rear']:raise RuntimeError('수동 후방 보기 전환 실패')
            script("document.getElementById('viewauto').click();")
            result['point_toggle']=script("const b=document.getElementById('viewpoints'),c=document.getElementById('frontview'),off=c.dataset.pointsVisible==='false';b.click();const on=c.dataset.pointsVisible==='true';b.click();return off&&on&&c.dataset.pointsVisible==='false';")
            if not result['point_toggle']:raise RuntimeError('측정점 기본 숨김·선택 표시 실패')
            shot=command('WebDriver:TakeScreenshot',dict(id=None,full=True,highlights=[]));(out/'monitor.png').write_bytes(base64.b64decode(shot))
            if video is not None:
                shutil.copy2(video,out/'decode-test.mp4')
                page=out/'video-test.html';page.write_text('<!doctype html><meta charset="utf-8"><h1>파일 디코딩 점검 · 주행 증거 영상 아님</h1><video id="v" controls autoplay muted loop src="decode-test.mp4"></video>')
                command('WebDriver:Navigate',dict(url=page.as_uri()));time.sleep(2)
                result['video']=script('const v=document.getElementById("v");return {readyState:v.readyState,duration:v.duration,width:v.videoWidth,height:v.videoHeight,error:v.error?.code||null};')
                if result['video']['readyState']<2 or result['video']['error']:raise RuntimeError('MP4 브라우저 디코딩 확인 실패')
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
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--record',required=True);p.add_argument('--kind',choices=('turn','crossing'),default='crossing');p.add_argument('--video',type=Path);a=p.parse_args();run(a.output,a.record,a.kind,a.video)

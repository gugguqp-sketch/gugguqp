"""사용자가 포털에서 선택한 화면만 녹화한다. 기본 시스템 GI/GStreamer 사용.

참고: https://flatpak.github.io/xdg-desktop-portal/docs/doc-org.freedesktop.portal.ScreenCast.html
사용자 선택 성공과 첫 프레임 뒤 ready.json을 만든다. stop 파일 또는 제한시간에
EOS로 종료한다. 주행을 실행하거나 CARLA 시간을 진행하지 않는다.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import time
import uuid
import gi
gi.require_version('Gst','1.0')
from gi.repository import Gio,GLib,Gst

BUS='org.freedesktop.portal.Desktop';PATH='/org/freedesktop/portal/desktop';IFACE='org.freedesktop.portal.ScreenCast'


def record(out,max_seconds):
    out=out.resolve()
    project=Path(__file__).resolve().parents[2]
    if not out.is_relative_to(project/'results'):raise ValueError('결과는 프로젝트 results 아래 새 폴더만 허용')
    out.mkdir(parents=True,exist_ok=False);Gst.init(None)
    for name in ('pipewiresrc','videoconvert','videoscale','videorate','vp8enc','webmmux'):
        if Gst.ElementFactory.find(name) is None:raise RuntimeError('설치된 녹화 요소 없음: '+name)
    bus=Gio.bus_get_sync(Gio.BusType.SESSION,None);context=GLib.MainContext.default()
    session=None;fd=None;pipeline=None;frames=[0];stop=[False];start=None;report={}
    def request(method,signature,values,options):
        token='melon_'+uuid.uuid4().hex;options=dict(options,handle_token=GLib.Variant('s',token))
        path=PATH+'/request/'+bus.get_unique_name()[1:].replace('.','_')+'/'+token;answer=[]
        def response(connection,sender,obj,interface,name,parameters):answer.append(parameters.unpack())
        sub=bus.signal_subscribe(BUS,'org.freedesktop.portal.Request','Response',path,None,Gio.DBusSignalFlags.NONE,response)
        try:
            returned=bus.call_sync(BUS,PATH,IFACE,method,GLib.Variant(signature,tuple(values)+(options,)),None,Gio.DBusCallFlags.NONE,10000,None).unpack()[0]
            if returned!=path:raise RuntimeError('포털 요청 경로 불일치')
            until=time.monotonic()+600
            while not answer:
                while context.pending():context.iteration(False)
                if time.monotonic()>until:
                    bus.call_sync(BUS,path,'org.freedesktop.portal.Request','Close',None,None,Gio.DBusCallFlags.NONE,3000,None)
                    raise TimeoutError('화면 선택 대기 시간 초과. 녹화하지 않음.')
                time.sleep(.03)
            code,result=answer[0]
            if code:raise RuntimeError('사용자 취소 또는 포털 거부. 녹화하지 않음: '+str(code))
            return result
        finally:bus.signal_unsubscribe(sub)
    try:
        session=request('CreateSession','(a{sv})',[],dict(session_handle_token=GLib.Variant('s','melon_'+uuid.uuid4().hex)))['session_handle']
        request('SelectSources','(oa{sv})',[session],dict(types=GLib.Variant('u',1),multiple=GLib.Variant('b',False),cursor_mode=GLib.Variant('u',1)))
        print('화면 선택 창에서 두 시연 창이 있는 화면을 선택해 주세요. 선택 전에는 녹화하지 않습니다.',flush=True)
        streams=request('Start','(osa{sv})',[session,''],{})['streams']
        if len(streams)!=1:raise RuntimeError('하나의 사용자 선택 화면 필요')
        node,properties=streams[0]
        reply,fds=bus.call_with_unix_fd_list_sync(BUS,PATH,IFACE,'OpenPipeWireRemote',GLib.Variant('(oa{sv})',(session,{})),None,Gio.DBusCallFlags.NONE,10000,None,None)
        fd=fds.get(reply.unpack()[0])
        pipeline=Gst.parse_launch('pipewiresrc name=source do-timestamp=true ! queue ! videoconvert ! '
            'video/x-raw,format=I420 ! identity name=frames signal-handoffs=true ! '
            'vp8enc deadline=1 cpu-used=8 threads=2 target-bitrate=5000000 ! webmmux ! filesink name=output')
        pipeline.get_by_name('source').set_property('fd',fd);pipeline.get_by_name('source').set_property('path',str(node))
        pipeline.get_by_name('output').set_property('location',str(out/'desktop.webm'))
        def frame(element,buffer):
            frames[0]+=1
            if frames[0]==1:
                (out/'ready.json').write_text(json.dumps(dict(first_frame_wall_epoch_s=time.time(),selected_stream=properties),ensure_ascii=False))
                print('녹화 첫 프레임 확인. 주행 시작 가능.',flush=True)
        pipeline.get_by_name('frames').connect('handoff',frame)
        signal.signal(signal.SIGINT,lambda *args:stop.__setitem__(0,True))
        signal.signal(signal.SIGTERM,lambda *args:stop.__setitem__(0,True))
        pipeline.set_state(Gst.State.PLAYING);gstbus=pipeline.get_bus();start=time.monotonic()
        while not stop[0] and not (out/'stop').exists() and time.monotonic()-start<max_seconds:
            while context.pending():context.iteration(False)
            message=gstbus.timed_pop_filtered(100*Gst.MSECOND,Gst.MessageType.ERROR|Gst.MessageType.EOS)
            if message is not None:
                if message.type==Gst.MessageType.ERROR:raise RuntimeError(str(message.parse_error()))
                break
            if not frames[0] and time.monotonic()-start>20:raise RuntimeError('녹화 첫 프레임 미수신')
        pipeline.send_event(Gst.Event.new_eos())
        message=gstbus.timed_pop_filtered(15*Gst.SECOND,Gst.MessageType.ERROR|Gst.MessageType.EOS)
        if message is None or message.type!=Gst.MessageType.EOS:raise RuntimeError('녹화 종료 컨테이너 확인 실패')
        report=dict(completed=True,frames=frames[0],wall_duration_s=time.monotonic()-start,bytes=(out/'desktop.webm').stat().st_size,
            note='사용자 선택 화면의 실제 벽시계 영상. 화면 원래 크기/전달 주기로 녹화. 녹화 중 성능 검증은 주행 결과와 별도로 확인.')
        print(json.dumps(report,ensure_ascii=False),flush=True)
    except BaseException as error:
        report=dict(completed=False,error=str(error),frames=frames[0]);raise
    finally:
        if pipeline is not None:pipeline.set_state(Gst.State.NULL)
        if fd is not None:os.close(fd)
        if session is not None:
            try:bus.call_sync(BUS,session,'org.freedesktop.portal.Session','Close',None,None,Gio.DBusCallFlags.NONE,3000,None)
            except GLib.Error:pass
        (out/'recording.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--max-seconds',type=int,default=600);a=p.parse_args()
    if not 5<=a.max_seconds<=900:raise ValueError('녹화 제한은5~900초')
    record(a.output,a.max_seconds)

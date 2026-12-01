"""설치된 시스템 GStreamer로 무음 화면 녹화를 PowerPoint용 H.264 MP4로 변환.

시뮬레이션의 시간을 변경하지 않는다. 출력30fps는 저장 형식이며 실제 주행FPS가
아니다. 원본은 보존하고 새 출력만 만든다. 프로젝트 .venv가 아닌 python3 사용.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time
import gi
gi.require_version('Gst','1.0')
gi.require_version('GstPbutils','1.0')
from gi.repository import Gst,GstPbutils

ROOT=Path(__file__).resolve().parents[1]


def digest(path):
    value=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):value.update(block)
    return value.hexdigest()


def wait(pipeline):
    pipeline.set_state(Gst.State.PLAYING);bus=pipeline.get_bus()
    try:
        while True:
            msg=bus.timed_pop_filtered(Gst.SECOND,Gst.MessageType.ERROR|Gst.MessageType.EOS)
            if msg is None:continue
            if msg.type==Gst.MessageType.ERROR:
                error,debug=msg.parse_error();raise RuntimeError(str(error)+' / '+str(debug))
            break
    finally:pipeline.set_state(Gst.State.NULL)


def convert(source,output,width=1920,height=1080):
    Gst.init(None);source=source.resolve();output=output.resolve()
    if not source.is_file():raise ValueError('원본 영상이 없습니다.')
    if not output.is_relative_to(ROOT/'results') or output.suffix.lower()!='.mp4':raise ValueError('새 MP4는 프로젝트 results 아래로 지정하세요.')
    if width<2 or height<2 or width%2 or height%2:raise ValueError('영상 크기는 짝수 양수여야 합니다.')
    output.parent.mkdir(parents=True,exist_ok=True);temporary=output.with_suffix('.part.mp4')
    if output.exists() or temporary.exists():raise ValueError('기존 영상은 덮어쓰지 않습니다. 새 이름을 사용하세요.')
    for name in ('uridecodebin','videoconvert','videoscale','videorate','x264enc','mp4mux'):
        if Gst.ElementFactory.find(name) is None:raise RuntimeError('설치된 변환 요소 없음: '+name)
    # 경로는 파이프라인 문자열에 넣지 않고 속성으로 전달한다.
    pipeline=Gst.parse_launch('uridecodebin name=source source. ! queue ! videoconvert ! videoscale add-borders=true ! videorate ! '
        f'video/x-raw,format=I420,width={width},height={height},framerate=30/1,pixel-aspect-ratio=1/1 ! '
        'x264enc speed-preset=veryfast bitrate=6000 key-int-max=60 threads=2 byte-stream=false ! '
        'video/x-h264,profile=main,stream-format=avc,alignment=au ! mp4mux faststart=true ! filesink name=output')
    pipeline.get_by_name('source').set_property('uri',Gst.filename_to_uri(str(source)))
    pipeline.get_by_name('output').set_property('location',str(temporary));start=time.monotonic();wait(pipeline)
    discover=GstPbutils.Discoverer.new(10*Gst.SECOND);info=discover.discover_uri(Gst.filename_to_uri(str(temporary)));videos=info.get_video_streams()
    if not videos or info.get_duration()<=0:raise RuntimeError('출력 영상 스트림/재생시간 확인 실패')
    caps=videos[0].get_caps().to_string()
    if 'video/x-h264' not in caps:raise RuntimeError('H.264 출력 확인 실패: '+caps)
    temporary.rename(output)
    report=dict(source=str(source.relative_to(ROOT)) if source.is_relative_to(ROOT) else source.name,source_sha256=digest(source),output=str(output.relative_to(ROOT)),output_sha256=digest(output),
        bytes=output.stat().st_size,duration_s=info.get_duration()/Gst.SECOND,width=videos[0].get_width(),height=videos[0].get_height(),
        codec=caps,conversion_wall_s=time.monotonic()-start,audio='무음 영상: 오디오 제외',
        note='출력30fps는 인코딩 형식. 원래 측정/주행 속도를 바꾸거나 실제 렌더FPS를 의미하지 않음. 최종 PowerPoint 재생은 발표 PC에서 확인 필요.')
    output.with_suffix('.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n');print(json.dumps(report,ensure_ascii=False,indent=2));return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--input',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--width',type=int,default=1920);p.add_argument('--height',type=int,default=1080);a=p.parse_args();convert(a.input,a.output,a.width,a.height)

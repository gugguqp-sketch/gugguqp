"""로컬 브라우저 보행자 시점과 방향키 입력. CARLA tick은 주행 코드가 담당한다."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import struct
import threading
import time

import carla


class ManualWalker:
    def __init__(self, world, walkers, owned, port, *, initial_yaws=None):
        self.frames = {}
        self.input = (0., (0, 0, 0, 1, 0, 0))
        self.thread = None
        self.server = None
        self.walkers = walkers
        width, height = 960, 540
        self.cameras = []
        self.base_yaws = list(initial_yaws) if initial_yaws is not None else [actor.get_transform().rotation.yaw for actor in walkers]
        self.view_offsets = [(0., 27.) for _ in walkers]
        for name, actor in enumerate(walkers, start=1):
            bp = world.get_blueprint_library().find('sensor.camera.rgb')
            for key, value in {'image_size_x': width, 'image_size_y': height, 'sensor_tick': .12}.items():
                bp.set_attribute(key, str(value))
            camera = world.spawn_actor(bp, self.camera_pose(actor, self.base_yaws[name - 1], 27.))
            self.cameras.append(camera)
            owned.append((f'walker_{name}_manual_view', camera))
            camera.listen(lambda data, view=name: self.frames.__setitem__(view, bytes(data.raw_data)))

        owner = self
        size = width * height * 4
        header = struct.pack('<2sIHHIIiiHHIIiiII', b'BM',size+54,0,0,54,40,width,-height,1,32,0,size,0,0,0,0)

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def reply(self, status, kind, data=b''):
                self.send_response(status)
                self.send_header('Content-Type', kind)
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_GET(self):
                view = self.path.partition('?')[0].strip('/')
                if view.endswith('.bmp'):
                    frame = owner.frames.get(int(view[6:-4])) if view in ('walker1.bmp', 'walker2.bmp') else None
                    self.reply(200 if frame else 404, 'image/bmp', header+frame if frame else b'')
                elif view == 'walker':
                    title = '보행자 시점 · 방향키 이동 · Shift 달리기 · 마우스 드래그로 시점 회전'
                    page = PAGE.replace('TITLE', title).replace('WALKER_COUNT', str(len(owner.walkers)))
                    self.reply(200, 'text/html; charset=utf-8', page.encode())
                else:
                    self.reply(404, 'text/plain')

            def do_POST(self):
                try:
                    length = int(self.headers.get('Content-Length', '0'))
                    if self.path != '/keys' or self.headers.get('Origin') != f'http://127.0.0.1:{port}' or not 0 < length < 100:
                        raise ValueError
                    keys = json.loads(self.rfile.read(length))
                    if (not isinstance(keys, list) or len(keys) != 6
                            or any(type(key) is not int for key in keys)
                            or any(abs(key) > 1 for key in keys[:3])
                            or not 1 <= keys[3] <= len(owner.walkers)):
                        raise ValueError
                    if not (-18000 <= keys[4] <= 18000 and 1200 <= keys[5] <= 6500):
                        raise ValueError
                except (ValueError, TypeError):
                    self.reply(400, 'text/plain')
                    return
                owner.input = (time.monotonic(), tuple(keys))
                self.reply(204, 'text/plain')

        self.server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        print(f'보행자 http://127.0.0.1:{port}/walker', flush=True)

    @staticmethod
    def camera_pose(walker, yaw, elevation):
        target = walker.get_location() + carla.Location(z=1.)
        heading, tilt = math.radians(yaw), math.radians(elevation)
        distance = 4.5
        horizontal = distance * math.cos(tilt)
        location = target + carla.Location(
            x=-horizontal * math.cos(heading),
            y=-horizontal * math.sin(heading),
            z=distance * math.sin(tilt),
        )
        return carla.Transform(location, carla.Rotation(pitch=-elevation, yaw=yaw))

    def controls(self):
        updated, (right, forward, run, selected, yaw_offset, elevation) = self.input
        fresh = time.monotonic() - updated < .4
        norm = math.hypot(right, forward)
        for index, (walker, camera) in enumerate(zip(self.walkers, self.cameras), start=1):
            base_yaw = self.base_yaws[index - 1]
            if fresh and index == selected:
                self.view_offsets[index - 1] = (yaw_offset / 100., elevation / 100.)
            offset, pitch = self.view_offsets[index - 1]
            yaw = base_yaw + offset
            camera.set_transform(self.camera_pose(walker, yaw, pitch))
            command = carla.WalkerControl(speed=0.)
            if fresh and norm and index == selected:
                angle = math.radians(yaw)
                command.direction = carla.Vector3D(
                    (forward * math.cos(angle) - right * math.sin(angle)) / norm,
                    (forward * math.sin(angle) + right * math.cos(angle)) / norm,
                    0.,
                )
                command.speed = 3.5 if run else 1.6
            yield walker, command

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()


PAGE = """<!doctype html><meta charset=utf-8><title>TITLE</title>
<style>body{background:#111;color:#eee;font:18px sans-serif}img{width:100%;max-height:88vh;object-fit:contain;display:block;cursor:grab;user-select:none;touch-action:none}img:active{cursor:grabbing}</style>
<h3>TITLE</h3><button data-target="1">1 · 차량 뒤</button> <button data-target="2">2 · 교차로 횡단보도</button> <span id="selected"></span><img draggable="false" id="view" alt="CARLA 카메라 준비 중">
<script>
const held = new Set();
const count = WALKER_COUNT;
let selected = 1, pointer = null;
if(count===1) document.querySelectorAll('[data-target]').forEach(button=>button.hidden=true);
const views = {1:{yaw:0,pitch:27},2:{yaw:0,pitch:27}};
const image = document.getElementById('view');
function frame(){image.src = 'walker'+selected+'.bmp?'+Date.now();}
image.onload = image.onerror = () => setTimeout(frame, 120);
frame();
{
 const yawDegreesPerPixel = .175, pitchDegreesPerPixel = .125;
 const relevant = ['ArrowUp','ArrowDown','ArrowLeft','ArrowRight','Shift'];
 let busy = false;
 async function send(){
  if(busy)return;
  busy=true;
  const key = k => Number(held.has(k));
  const {yaw,pitch} = views[selected];
  const state=[key('ArrowRight')-key('ArrowLeft'),key('ArrowUp')-key('ArrowDown'),key('Shift'),selected,Math.round(yaw*100),Math.round(pitch*100)];
  try{await fetch('/keys',{method:'POST',body:JSON.stringify(state)});}catch{}finally{busy=false;}
 }
 image.addEventListener('pointerdown',event=>{
  if(event.button!==0 || pointer!==null)return;
  image.setPointerCapture(event.pointerId);
  pointer={id:event.pointerId,x:event.clientX,y:event.clientY};
 });
 image.addEventListener('pointermove',event=>{
  if(pointer?.id!==event.pointerId)return;
  const view=views[selected];
  view.yaw=((view.yaw+(event.clientX-pointer.x)*yawDegreesPerPixel+180)%360+360)%360-180;
  view.pitch=Math.max(12,Math.min(65,view.pitch-(event.clientY-pointer.y)*pitchDegreesPerPixel));
  pointer.x=event.clientX;
  pointer.y=event.clientY;
  send();
 });
 for(const event of ['pointerup','pointercancel','lostpointercapture'])
  image.addEventListener(event, e=>{if(pointer?.id===e.pointerId)pointer=null;});
 function select(number){
  if(pointer!==null){image.releasePointerCapture(pointer.id);pointer=null;}
  if(number>count)return;
  selected=number;
  held.clear();
  document.getElementById('selected').textContent=count===1?'보행자 조작 중':number===1?'조작 중 · 차량 뒤':'조작 중 · 교차로';
  send();
 }
 document.querySelectorAll('[data-target]').forEach(button=>button.onclick=()=>select(Number(button.dataset.target)));
 addEventListener('keydown',event=>{if(event.key==='1'||event.key==='2')select(Number(event.key));});
 select(1);
 for(const type of ['keydown','keyup'])addEventListener(type,e=>{
  if(!relevant.includes(e.key))return;
  e.preventDefault();
  if(type==='keydown')held.add(e.key);else held.delete(e.key);
  send();
 });
 addEventListener('blur',()=>{pointer=null;held.clear();send();});
 document.addEventListener('visibilitychange',()=>{if(document.hidden){held.clear();send();}});
 setInterval(send,100);
}
</script>"""

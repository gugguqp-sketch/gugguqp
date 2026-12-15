"""CARLA 보행자 카메라 한 대와 로컬 GTK 창을 공유 메모리로 연결한다."""
import math
import os
import mmap
from pathlib import Path
import socket
import struct
import subprocess
import tempfile
import time

import carla

from yongam_manual_walker import ManualWalker

WIDTH, HEIGHT = 640, 360
HEADER = struct.Struct('<Q')
INPUT = struct.Struct('<8i')
SIZE = HEADER.size + WIDTH * HEIGHT * 4


class NativeWalker:
    def __init__(self, world, walkers, owned, *, initial_yaws, overtake=False, smooth_camera=False, simulation_hz=30):
        self.walkers = walkers
        self.yaws = initial_yaws
        self.selected = 0
        self.view = [(0., 27.) for _ in walkers]
        self.latest = (0., (0, 0, 0))
        self.ready = False
        self.launch_count = self.handled_launch_count = 0
        self.camera_updates = 0
        self.simulation_hz = simulation_hz
        self.camera_hz = simulation_hz if smooth_camera else 15
        self.camera_start = None
        self.sequence = 0
        self.active = True
        self.camera = None
        self.child = None
        self.file = tempfile.TemporaryFile(dir=Path(__file__).resolve().parents[1] / 'results')
        self.file.truncate(SIZE)
        self.memory = mmap.mmap(self.file.fileno(), SIZE)
        self.sock, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        try:
            self.child = subprocess.Popen(
                ['/usr/bin/python3', '-B', str(Path(__file__).with_name('yongam_walker_gtk.py')),
                 str(self.file.fileno()), str(peer.fileno()), str(WIDTH), str(HEIGHT), str(len(walkers)),
                 str(int(overtake))],
                pass_fds=(self.file.fileno(), peer.fileno()),
            )
            bp = world.get_blueprint_library().find('sensor.camera.rgb')
            # 12/14 측정용: WALKER_CAMERA_TICK(초)을 주면 보행자 창 카메라 갱신 주기를 바꾼다(기본은 기존과 같음).
            camera_tick = os.environ.get('WALKER_CAMERA_TICK')
            camera_tick = float(camera_tick) if camera_tick else (0. if smooth_camera else 1/15)
            for key, value in dict(image_size_x=WIDTH, image_size_y=HEIGHT, sensor_tick=camera_tick).items():
                bp.set_attribute(key, str(value))
            self.camera_pose = ManualWalker.camera_pose(walkers[0], self.yaws[0], 27.)
            self.camera = world.spawn_actor(bp, self.camera_pose)
            owned.append(('native_walker_camera', self.camera))
            self.camera.listen(self.frame)
        except Exception:
            self.close()
            raise
        finally:
            peer.close()

    def frame(self, data):
        if self.active:
            raw = data.raw_data
            self.sequence += 2
            HEADER.pack_into(self.memory, 0, self.sequence - 1)
            self.memory[HEADER.size:] = raw
            HEADER.pack_into(self.memory, 0, self.sequence)

    def poll(self):
        if self.child.poll() is not None:
            raise RuntimeError('보행자 창이 닫혔습니다')
        while True:
            try:
                raw = self.sock.recv(INPUT.size)
            except BlockingIOError:
                break
            right, forward, run, selected, yaw, pitch, start, self.launch_count = INPUT.unpack(raw)
            self.selected = selected
            self.view[selected] = (yaw / 100., pitch / 100.)
            self.latest = (time.monotonic(), (right, forward, run))
            self.ready |= bool(start)

    def take_launch_request(self):
        requested = self.launch_count != self.handled_launch_count
        self.handled_launch_count = self.launch_count
        return requested

    def show_bike_status(self, state, message):
        try:
            self.sock.send(f'{state}\n{message}'.encode('utf-8'))
        except (BlockingIOError, ConnectionRefusedError):
            pass

    def start_camera_measurement(self):
        self.camera_start = self.sequence // 2

    def camera_summary(self, elapsed):
        frames = self.sequence // 2 - self.camera_start
        return dict(width=WIDTH, height=HEIGHT, target_sim_hz=self.camera_hz, received_frames=frames,
                    frames_per_wall_s=round(frames/max(elapsed, .001), 2))

    def controls(self):
        self.poll()
        stamp, (right, forward, run) = self.latest
        current = self.walkers[self.selected]
        offset, pitch = self.view[self.selected]
        yaw = self.yaws[self.selected] + offset
        self.camera_updates += 1
        if self.camera_hz == self.simulation_hz or self.camera_updates % 2:
            pose = ManualWalker.camera_pose(current, yaw, pitch)
            current_pose = self.camera_pose
            if (pose.location.distance(current_pose.location) >= .005
                    or pose.rotation.yaw != current_pose.rotation.yaw
                    or pose.rotation.pitch != current_pose.rotation.pitch):
                self.camera_pose = pose
                self.camera.set_transform(pose)
        norm = math.hypot(right, forward)
        for walker in self.walkers:
            cmd = carla.WalkerControl(speed=0.)
            if walker is current and norm and time.monotonic() - stamp < .25:
                angle = math.radians(yaw)
                cmd.direction = carla.Vector3D(
                    (forward * math.cos(angle) - right * math.sin(angle)) / norm,
                    (forward * math.sin(angle) + right * math.cos(angle)) / norm, 0.)
                cmd.speed = 9.6 if run else 4.6
            yield walker, cmd

    def close(self):
        self.active = False
        if self.child is not None and self.child.poll() is None:
            self.child.terminate()
            try:
                self.child.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()
        self.sock.close()
        # I/O 콜백에서 참조하는 mmap은 객체가 회수될 때 같이 해제한다.
        self.file.close()

"""브라우저 인코딩 없이 공유 BGRA 카메라 프레임을 그리는 GTK 창."""
import mmap
import socket
import struct
import sys

import cairo
import gi

gi.require_version('Gtk', '3.0')
gi.require_version('Gdk', '3.0')
gi.require_foreign('cairo')
from gi.repository import Gdk, GLib, Gtk

HEADER = struct.Struct('<Q')
INPUT = struct.Struct('<8i')
arrows = (Gdk.KEY_Left, Gdk.KEY_Right, Gdk.KEY_Up, Gdk.KEY_Down)
shifts = (Gdk.KEY_Shift_L, Gdk.KEY_Shift_R)


def main(fd, socket_fd, width, height, count, overtake=0):
    memory = mmap.mmap(fd, HEADER.size + width * height * 4, access=mmap.ACCESS_READ)
    sock = socket.socket(fileno=socket_fd)
    sock.setblocking(False)
    # overtake: 0 보행자만, 1 횡단 + 오토바이, 2 횡단 + 트럭 뒤 오토바이,
    #           4 서쪽 도로 밴 뒤 보행자 + 우리 뒤 오토바이, 5 서쪽 도로 밴 뒤 보행자 + 트럭 뒤 오토바이
    window = Gtk.Window(title=('CARLA 밴 뒤 보행자 · 우리 뒤 오토바이' if overtake == 4 else
                               'CARLA 밴 뒤 보행자 · 트럭 뒤 오토바이' if overtake == 5 else
                               'CARLA 횡단보도 · 트럭 뒤 오토바이' if overtake == 2 else
                               'CARLA 횡단보도 · 오토바이' if overtake else 'CARLA 보행자 조작'))
    window.set_default_size(width, height + 58)
    layout = Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
    window.add(layout)
    controls = Gtk.Box(spacing=8, margin=7)
    layout.pack_start(controls, False, False, 0)
    start = Gtk.Button(label='장면 준비 (Enter)' if overtake == 2 else '주행 시작 (Enter)')
    start.set_property('can-focus', False)
    controls.pack_start(start, False, False, 0)
    if overtake:
        launch_button = Gtk.Button(label='오토바이 출발 (Space)')
        launch_button.set_can_focus(False)
        launch_button.set_sensitive(False)
        controls.pack_start(launch_button, False, False, 0)
    hint = Gtk.Label(label='↑↓←→ 이동   Shift 달리기   드래그 시점 회전')
    hint.set_xalign(0.)
    layout.pack_start(hint, False, False, 3)
    if overtake:
        status_label = Gtk.Label(label='Enter로 주행을 시작하면 오토바이를 출발시킬 수 있어요.')
        status_label.set_xalign(0.)
        status_label.set_line_wrap(True)
        layout.pack_start(status_label, False, False, 3)
    canvas = Gtk.DrawingArea()
    canvas.add_events(Gdk.EventMask.BUTTON_PRESS_MASK | Gdk.EventMask.BUTTON_RELEASE_MASK |
                      Gdk.EventMask.POINTER_MOTION_MASK)
    layout.pack_start(canvas, True, True, 0)
    keys = set()
    selected = 0
    views = [[0., 27.] for _ in range(count)]
    dragging = None
    ready = False
    launch_count = 0
    launch_state = 'idle'
    space_release_timer = None
    surface = None
    last = 0

    def begin(*_):
        nonlocal ready
        ready = True
        start.set_sensitive(False)
        start.set_label('준비됨 · Space 또는 방향키로 출발' if overtake == 2 else '주행 시작됨')
        if overtake and launch_state == 'idle':
            launch_button.set_sensitive(True)
            status_label.set_text('오토바이 대기 중')
        send_input()

    def request_launch(*_):
        nonlocal launch_count, launch_state
        if ready and launch_state in ('idle', 'blocked'):
            launch_count += 1
            launch_state = 'queued'
            launch_button.set_sensitive(False)
            status_label.set_text('출발 요청 보냄')
            send_input()
        elif ready and launch_state in ('running', 'stopped'):
            launch_count += 1
            send_input()

    def receive_status(_fd, condition):
        nonlocal launch_state
        if condition & GLib.IO_HUP:
            return False
        while True:
            try:
                data = sock.recv(1024).decode('utf-8')
            except BlockingIOError:
                break
            state, _, message = data.partition('\n')
            launch_state = state
            status_label.set_text(message)
            button_labels = {'running': '오토바이 제동 (Space)', 'braking': '오토바이 제동 중',
                             'stopped': '오토바이 재출발 (Space)'}
            if overtake in (2, 5):
                launch_button.set_label(button_labels.get(state, '오토바이 출발 (Space)'))
                launch_button.set_sensitive(ready and state in ('blocked', 'running', 'stopped'))
            else:
                launch_button.set_sensitive(ready and state == 'blocked')
        return True

    def clear_space():
        nonlocal space_release_timer
        space_release_timer = None
        keys.discard(Gdk.KEY_space)
        return False

    def set_key(_, event, held):
        nonlocal selected, space_release_timer
        key = event.keyval
        if held and key in (Gdk.KEY_Return, Gdk.KEY_KP_Enter):
            begin()
            return True
        if held and key in (Gdk.KEY_1, Gdk.KEY_2) and key - Gdk.KEY_1 < count:
            selected = key - Gdk.KEY_1
            send_input()
            return True
        if overtake and key == Gdk.KEY_space:
            if space_release_timer is not None:
                GLib.source_remove(space_release_timer)
                space_release_timer = None
            if held:
                if key not in keys:
                    keys.add(key)
                    request_launch()
            else:
                # X11 키 반복은 release와 press를 연속으로 보낼 수 있다.
                space_release_timer = GLib.timeout_add(90, clear_space)
            return True
        if key not in arrows + shifts:
            return False
        if held:
            keys.add(key)
        else:
            keys.discard(key)
        send_input()
        return True

    def release_keys(*_):
        keys.clear()
        send_input()
        return False

    def pointer(_, event, active):
        nonlocal dragging
        if event.button == 1:
            dragging = (event.x, event.y) if active else None
            return True
        return False

    def rotate(_, event):
        nonlocal dragging
        if dragging is None or not event.state & Gdk.ModifierType.BUTTON1_MASK:
            return False
        yaw, pitch = views[selected]
        yaw = (yaw + .175 * (event.x - dragging[0]) + 180.) % 360. - 180.
        pitch = min(65., max(12., pitch + .125 * (event.y - dragging[1])))
        views[selected] = [yaw, pitch]
        dragging = (event.x, event.y)
        return True

    def draw(area, context):
        if surface is None:
            context.set_source_rgb(.08, .10, .13)
            context.paint()
            return
        scale = min(area.get_allocated_width() / width, area.get_allocated_height() / height)
        context.translate((area.get_allocated_width() - width * scale) / 2,
                          (area.get_allocated_height() - height * scale) / 2)
        context.scale(scale, scale)
        context.set_source_surface(surface)
        context.paint()

    def refresh():
        nonlocal surface, last
        seq, = HEADER.unpack_from(memory)
        if seq != last and seq % 2 == 0:
            pixels = bytearray(memory[HEADER.size:])
            if (seq,) == HEADER.unpack_from(memory):
                surface = cairo.ImageSurface.create_for_data(pixels, cairo.FORMAT_RGB24, width, height)
                last = seq
                canvas.queue_draw()
        return True

    def send_input():
        yaw, pitch = views[selected]
        payload = INPUT.pack(int(Gdk.KEY_Right in keys) - int(Gdk.KEY_Left in keys),
                             int(Gdk.KEY_Up in keys) - int(Gdk.KEY_Down in keys),
                             int(bool(keys.intersection(shifts))), selected,
                             round(yaw * 100), round(pitch * 100), int(ready), launch_count)
        try:
            sock.send(payload)
        except BlockingIOError:
            pass
        except OSError:
            Gtk.main_quit()
            return False
        return True

    start.connect('clicked', begin)
    if overtake:
        launch_button.connect('clicked', request_launch)
        GLib.io_add_watch(sock.fileno(), GLib.PRIORITY_DEFAULT, GLib.IO_IN | GLib.IO_HUP, receive_status)
    window.connect('key-press-event', set_key, True)
    window.connect('key-release-event', set_key, False)
    window.connect('focus-out-event', release_keys)
    window.connect('destroy', Gtk.main_quit)
    canvas.connect('button-press-event', pointer, True)
    canvas.connect('button-release-event', pointer, False)
    canvas.connect('motion-notify-event', rotate)
    canvas.connect('draw', draw)
    if count > 1:
        hint.set_text('1·2 보행자 선택   방향키 이동   Shift 달리기   드래그 시점')
    if overtake == 4:
        hint.set_text('방향키 보행(밴 앞에서 차도로) · Shift 달리기 · Space 우리 뒤 오토바이')
    elif overtake == 5:
        hint.set_text('방향키 보행(밴 앞에서 차도로) · Shift 달리기 · Space 트럭 뒤 오토바이')
    elif overtake == 2:
        hint.set_text('방향키 보행 · Shift 달리기 · Space 트럭 뒤 오토바이(횡단은 선택)')
    elif overtake:
        hint.set_text('방향키 보행 · Shift 달리기 · 횡단 후 Space 오토바이')
    window.show_all()
    print('GTK 보행자 창 표시 완료', flush=True)
    GLib.timeout_add(16, refresh)
    GLib.timeout_add(40, send_input)
    Gtk.main()


if __name__ == '__main__':
    main(*map(int, sys.argv[1:]))

"""CARLA 화면에 실제 조향 참조 경로와 현재 진행 상태를 표시한다."""
import math

import carla


def display_shift(track, timestamp):
    if timestamp is None or 'display_time_s' not in track:
        return 0., 0.
    vx, vy = track['display_velocity']
    age = max(0., min(.17, timestamp - track['display_time_s']))
    scale = min(age, 1.4 / max(.01, math.hypot(vx, vy)))
    return vx * scale, vy * scale


class RoutePreview:
    def __init__(self, world):
        self.debug = world.debug
        self.last_draw_at = -math.inf
        self.last_box_draw_at = -math.inf
        # CARLA 0.9.15가 디버그 색을 크게 증폭한다. 용암 맵 노면 표시와 같은 밝기다.
        self.colors = {
            'drive': carla.Color(0, 1, 0),
            'slow': carla.Color(1, 1, 0),
            'stop': carla.Color(1, 0, 0),
        }

    def draw(self, now, route, index, position, state, *, tracks=(), focus_ids=(), show_context=False,
             context_min_hits=2, compact_context=False, projection_time=None):
        if now - self.last_draw_at >= .15:
            self.last_draw_at = now
            self.draw_route(route, index, position, state)
        box_period = .15 if projection_time is None else 1 / 15
        if now - self.last_box_draw_at + 1e-8 < box_period:
            return
        self.last_box_draw_at = now
        self.draw_boxes(tracks, focus_ids, position, show_context, context_min_hits, compact_context, projection_time)

    def draw_route(self, route, index, position, state):
        end = min(len(route), index + 10)
        start = min(range(index, end), key=lambda i: math.hypot(
            route[i]['x'] - position['x'], route[i]['y'] - position['y']))
        points = [route[start]]
        distance = since_last = 0.
        previous = route[start]
        for i in range(start + 1, len(route)):
            point = route[i]
            step = math.hypot(point['x'] - previous['x'], point['y'] - previous['y'])
            previous = point
            distance += step
            if distance > 15.:
                break
            since_last += step
            if since_last >= 1.3 or i == len(route) - 1:
                points.append(point)
                since_last = 0.

        def location(point):
            return carla.Location(x=point['x'], y=point['y'], z=point['z'] + .22)

        locations = [location(p) for p in points]
        segments = list(zip(locations, locations[1:]))
        if state == 'stop':
            segments = segments[::2]
        for begin, end in segments:
            self.debug.draw_line(begin, end, .15, self.colors[state], .19, False)
    def draw_boxes(self, tracks, focus_ids, position, show_context, context_min_hits,
                   compact_context, projection_time):
        lifetime = .19 if projection_time is None else .070
        seen = [t for t in tracks if t['observed']]
        focused = [t for t in seen if t['id'] in focus_ids]
        context = []
        if show_context:
            nearby = [t for t in seen if t['id'] not in focus_ids and t['hits'] >= context_min_hits]
            if compact_context:
                nearby = [t for t in nearby if max(t['hi'][k] - t['lo'][k] for k in (0, 1)) <= 5.
                          and t['hi'][2] - t['lo'][2] >= .18]
            context = sorted(nearby,
                             key=lambda t: math.hypot((t['lo'][0]+t['hi'][0])/2-position['x'],
                                                      (t['lo'][1]+t['hi'][1])/2-position['y']))[:6]
        for track in focused + context:
            dx, dy = display_shift(track, projection_time)
            lo = track.get('display_lo', track['lo'])
            hi = track.get('display_hi', track['hi'])
            risk = track['id'] in focus_ids
            color = carla.Color(1,0,1) if risk else carla.Color(0,1,1)
            if compact_context and risk and max(hi[k]-lo[k] for k in (0,1)) > 5.:
                cells = sorted(track['support_cells'], key=lambda cell: -cell[2])[:8]
                for x, y, _, height, floor_z in cells:
                    center = carla.Location(x + dx, y + dy, floor_z + height/2)
                    extent = carla.Vector3D(.19, .19, max(.1, height/2))
                    self.debug.draw_box(carla.BoundingBox(center, extent), carla.Rotation(), .06, color, lifetime, False)
                continue
            center = carla.Location((lo[0]+hi[0])/2 + dx, (lo[1]+hi[1])/2 + dy,
                                    (lo[2]+hi[2])/2)
            extent = carla.Vector3D(*[max(.10,(b-a)/2) for a,b in zip(lo,hi)])
            self.debug.draw_box(carla.BoundingBox(center, extent), carla.Rotation(),
                                .11 if risk else .06, color, lifetime, False)

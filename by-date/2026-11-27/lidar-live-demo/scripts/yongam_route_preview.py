"""CARLA 화면에 실제 조향 참조 경로와 현재 진행 상태를 표시한다."""
import math

import carla


class RoutePreview:
    def __init__(self, world):
        self.debug = world.debug
        self.last_draw_at = -math.inf
        # CARLA 0.9.15가 디버그 색을 크게 증폭한다. 용암 맵 노면 표시와 같은 밝기다.
        self.colors = {
            'drive': carla.Color(0, 1, 0),
            'slow': carla.Color(1, 1, 0),
            'stop': carla.Color(1, 0, 0),
        }

    def draw(self, now, route, index, position, state, *, tracks=(), focus_ids=(), show_context=False):
        if now - self.last_draw_at < .15:
            return
        self.last_draw_at = now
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
        seen = [t for t in tracks if t['observed']]
        focused = [t for t in seen if t['id'] in focus_ids]
        context = []
        if show_context:
            context = sorted((t for t in seen if t['id'] not in focus_ids and t['hits'] >= 2),
                             key=lambda t: math.hypot((t['lo'][0]+t['hi'][0])/2-position['x'],
                                                      (t['lo'][1]+t['hi'][1])/2-position['y']))[:6]
        for track in focused + context:
            lo, hi = track['lo'], track['hi']
            center = carla.Location(*[(a+b)/2 for a,b in zip(lo,hi)])
            extent = carla.Vector3D(*[max(.10,(b-a)/2) for a,b in zip(lo,hi)])
            risk = track['id'] in focus_ids
            self.debug.draw_box(carla.BoundingBox(center, extent), carla.Rotation(),
                                .11 if risk else .06,
                                carla.Color(1,0,1) if risk else carla.Color(0,1,1), .19, False)

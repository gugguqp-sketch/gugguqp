"""CARLA 화면에 실제 조향 참조 경로와 현재 진행 상태를 표시한다."""
import math

import carla

from lidar_display_box import fit_road_vehicle, fit_vehicle, observed_boxes, project_box


POST_HOLD_S = 1.5
POST_DRAW_S = .11
TRAFFIC_DRAW_S = .10
PARKED_DRAW_S = .16
VEHICLE_HOLD_S = .23
PEDESTRIAN_HOLD_S = .23
PEDESTRIAN_DRAW_S = .085


def pedestrian_fit(track, box, ground_z, *, strict=False):
    height = 2 * box['extent'][2]
    width, length = sorted(box['extent'][:2])
    if strict and (width < .12 or length > .55):
        return None
    if (.78 <= height <= 2.15 and length <= .75
            and .72 <= box['center'][2] - ground_z <= 1.65):
        return track.get('display_box')
    return None


class RoutePreview:
    def __init__(self, world):
        self.debug = world.debug
        self.last_draw_at = -math.inf
        self.last_box_draw_at = -math.inf
        self.post_boxes = {}
        self.vehicle_boxes = {}
        self.stabilize_traffic = False
        self.fit_full_vehicles = False
        self.road_contains = None
        self.road_axis = None
        self.pedestrian_boxes = {}
        self.risk_pedestrian_boxes = {}
        # CARLA 0.9.15가 디버그 색을 크게 증폭한다. 용암 맵 노면 표시와 같은 밝기다.
        self.colors = {
            'drive': carla.Color(0, 1, 0),
            'slow': carla.Color(1, 1, 0),
            'stop': carla.Color(1, 0, 0),
        }

    def draw(self, now, route, index, position, state, *, tracks=(), focus_ids=(), show_context=False,
             context_min_hits=2, compact_context=False, projection_time=None, approach_box=None):
        if now - self.last_draw_at + 1e-8 >= .15:
            self.last_draw_at = now
            self.draw_route(route, index, position, state)
        box_period = .15 if projection_time is None else 1 / 15
        if now - self.last_box_draw_at + 1e-8 < box_period:
            return
        self.last_box_draw_at = now
        self.draw_boxes(tracks, focus_ids, position, show_context, context_min_hits, compact_context, projection_time)
        if approach_box is not None and approach_box['id'] not in focus_ids:
            lo, hi = approach_box['lo'], approach_box['hi']
            center = carla.Location(*((a + b) / 2 for a, b in zip(lo, hi)))
            extent = carla.Vector3D(*(max(.14, (b - a) / 2) for a, b in zip(lo, hi)))
            self.debug.draw_box(carla.BoundingBox(center, extent), carla.Rotation(),
                                .07, self.colors['slow'], .13, False)

    def draw_route(self, route, index, position, state, *, limit=None):
        end = min(len(route), index + 10)
        start = min(range(index, end), key=lambda i: math.hypot(
            route[i]['x'] - position['x'], route[i]['y'] - position['y']))
        points = [route[start]]
        distance = since_last = 0.
        previous = route[start]
        end = len(route) if limit is None else min(len(route),limit+1)
        for i in range(start + 1, end):
            point = route[i]
            step = math.hypot(point['x'] - previous['x'], point['y'] - previous['y'])
            previous = point
            distance += step
            if distance > 15.:
                break
            since_last += step
            if since_last >= 1.3 or i == end - 1:
                points.append(point)
                since_last = 0.

        def location(point):
            return carla.Location(x=point['x'], y=point['y'], z=point['z'] + .22)

        locations = [location(p) for p in points]
        segments = list(zip(locations, locations[1:]))
        if state == 'stop':
            segments = segments[::2]
        for begin, end in segments:
            self.debug.draw_line(begin, end, .15, self.colors[state], .21, False)
        return len(segments)

    def draw_boxes(self, tracks, focus_ids, position, show_context, context_min_hits,
                   compact_context, projection_time):
        lifetime = .19 if projection_time is None else .055
        stable_traffic = self.stabilize_traffic and projection_time is not None
        if stable_traffic:
            lifetime = TRAFFIC_DRAW_S
        context = []
        stabilize_pedestrians = (compact_context or stable_traffic) and projection_time is not None
        stabilize_context = show_context and stabilize_pedestrians
        if stabilize_pedestrians:
            self.risk_pedestrian_boxes = {
                i: fit for i, fit in self.risk_pedestrian_boxes.items()
                if i in focus_ids and projection_time - fit['measured_s'] <= PEDESTRIAN_HOLD_S}
        else:
            self.risk_pedestrian_boxes.clear()
        if stabilize_context:
            self.post_boxes = {i: (stamp, box) for i, (stamp, box) in self.post_boxes.items()
                               if i not in focus_ids and projection_time - stamp <= POST_HOLD_S}
            self.pedestrian_boxes = {i: fit for i, fit in self.pedestrian_boxes.items()
                                     if i not in focus_ids and projection_time - fit['measured_s'] <= PEDESTRIAN_HOLD_S}
        else:
            self.post_boxes.clear()
            self.pedestrian_boxes.clear()

        observed_ids = {track['id'] for track in tracks if track['observed']} if stabilize_context or stable_traffic else set()
        previous_vehicles = self.vehicle_boxes
        if stable_traffic:
            self.vehicle_boxes = {i: fit for i, fit in previous_vehicles.items()
                                  if i not in observed_ids and projection_time - fit['measured_s'] <= fit.get('hold_s', VEHICLE_HOLD_S)}
        for track in tracks:
            if not track['observed']:
                continue
            track_id = track['id']
            if (stable_traffic and self.fit_full_vehicles and (show_context or track_id in focus_ids)
                    and (track['hits'] >= 2 or track_id in focus_ids)):
                prior = previous_vehicles.get(track_id)
                candidate = fit_road_vehicle(track, position, prior, road_axis=self.road_axis)
                if candidate and self.road_contains and not self.road_contains(*candidate['center'][:2]):
                    candidate = None
                if candidate:
                    for old_id, old in list(self.vehicle_boxes.items()):
                        if old_id in observed_ids or candidate['road_kind'] != old.get('road_kind'):
                            continue
                        old_center = project_box(old, candidate['measured_s'])['center']
                        if math.dist(old_center[:2], candidate['center'][:2]) <= .85:
                            del self.vehicle_boxes[old_id]
                            if prior is None and candidate.get('parked') and old.get('parked'):
                                candidate = fit_road_vehicle(track, position, old, road_axis=self.road_axis) or candidate
                    self.vehicle_boxes[track_id] = candidate
                    self.post_boxes.pop(track_id, None)
                    self.pedestrian_boxes.pop(track_id, None)
                    self.risk_pedestrian_boxes.pop(track_id, None)
                    continue
                if prior and projection_time - prior['measured_s'] <= prior['hold_s']:
                    self.vehicle_boxes[track_id] = prior
                    continue
            if track_id in focus_ids:
                boxes = observed_boxes(track, projection_time, True, compact_context)
                if stable_traffic and not self.fit_full_vehicles and len(boxes) == 1 and self.remember_vehicle(track, boxes[0], projection_time, observed_ids, position, previous_vehicles):
                    continue
                fit = pedestrian_fit(track, boxes[0], position['z']) if stabilize_pedestrians and len(boxes) == 1 else None
                if fit is not None:
                    self.risk_pedestrian_boxes[track_id] = fit
                    continue
                self.risk_pedestrian_boxes.pop(track_id, None)
                for box in boxes:
                    self.draw_box(box, risk=True, lifetime=lifetime)
            elif show_context and track['hits'] >= context_min_hits:
                for box in observed_boxes(track, projection_time, False, compact_context):
                    if stable_traffic and not self.fit_full_vehicles and self.remember_vehicle(track, box, projection_time, observed_ids, position, previous_vehicles):
                        self.post_boxes.pop(track_id, None)
                        self.pedestrian_boxes.pop(track_id, None)
                        continue
                    if stabilize_context:
                        if self.remember_post(track, box, position['z']):
                            self.pedestrian_boxes.pop(track_id, None)
                            continue
                        if self.remember_pedestrian(track, box, position['z'], projection_time, observed_ids):
                            continue
                    if not self.fit_full_vehicles:
                        context.append((box, lifetime))

        for fit in self.risk_pedestrian_boxes.values():
            self.draw_box(project_box(fit, projection_time), risk=True, lifetime=PEDESTRIAN_DRAW_S)
        posts = [(box, POST_DRAW_S) for _, box in self.post_boxes.values()]
        if stable_traffic:
            parked = []
            for track_id, box in self.vehicle_overlays(projection_time).items():
                if track_id in focus_ids:
                    self.draw_box(box, risk=True, lifetime=TRAFFIC_DRAW_S)
                elif show_context:
                    if self.vehicle_boxes[track_id].get('parked'):
                        parked.append(box)
                    else:
                        context.append((box, TRAFFIC_DRAW_S))
            # 차량과 볼라드가 가까운 순위에서 서로 밀어내지 않도록 따로 배정한다.
            posts.sort(key=lambda item: self.box_distance(item[0], position))
            for box, duration in posts[:6]:
                self.draw_box(box, risk=False, lifetime=duration)
            # 밴 박스는 움직이는 후보와 표시 슬롯을 공유하지 않는다.
            parked.sort(key=lambda box: self.box_distance(box, position))
            for box in parked[:2]:
                self.draw_box(box, risk=False, lifetime=PARKED_DRAW_S)
        else:
            context.extend(posts)
        if stabilize_context:
            context.extend((project_box(fit, projection_time), PEDESTRIAN_DRAW_S)
                           for fit in self.pedestrian_boxes.values())
        # 같은 거리의 후보들이 자리를 바꿀 때 고정 박스가 반복해서 꺼지지 않게 한다.
        context.sort(key=lambda item: self.box_distance(item[0], position)
                     - (.65 if item[1] == POST_DRAW_S else 0.))
        for box, duration in context[:6]:
            self.draw_box(box, risk=False, lifetime=duration)

    def vehicle_overlays(self, timestamp, *, moving_only=False):
        visible = [(track_id, fit) for track_id, fit in self.vehicle_boxes.items()
                   if timestamp - fit['measured_s'] <= fit.get('hold_s', VEHICLE_HOLD_S)
                   and (not moving_only or math.hypot(*fit['velocity']) >= 1.)]
        if self.fit_full_vehicles:
            visible.sort(key=lambda item: (item[1]['support'], item[1]['measured_s']), reverse=True)
        output = {}
        for track_id, fit in visible:
            box = project_box(fit, timestamp, max_age=fit.get('hold_s', VEHICLE_HOLD_S))
            if self.fit_full_vehicles and any(self.same_vehicle(box, old) for old in output.values()):
                continue
            output[track_id] = box
        return output

    @staticmethod
    def same_vehicle(box, other):
        angle = abs((box['yaw'] - other['yaw'] + 90.) % 180. - 90.)
        if angle > 24. or min(box['extent'][0], other['extent'][0]) < 1.6:
            return False
        dx, dy = (box['center'][i] - other['center'][i] for i in (0, 1))
        yaw = math.radians(other['yaw'])
        along, across = dx*math.cos(yaw)+dy*math.sin(yaw), -dx*math.sin(yaw)+dy*math.cos(yaw)
        return (abs(along) < .67*(box['extent'][0]+other['extent'][0])
                and abs(across) < .50*(box['extent'][1]+other['extent'][1]))

    @staticmethod
    def box_distance(box, position):
        x, y, _ = box['center']
        return math.hypot(x - position['x'], y - position['y'])

    def remember_vehicle(self, track, box, timestamp, observed_ids, position, previous_vehicles):
        fit = track.get('display_box')
        if fit is None:
            return False
        width, length = sorted(2 * axis for axis in fit['extent'][:2])
        track_id = track['id']
        previous = previous_vehicles.get(track_id)
        if previous is None and not (.60 <= width <= 3. and 1.35 <= length <= 6.5 and fit['extent'][2] >= .30):
            return False
        # 가까운 차량에 새 ID가 붙으면 직전 ID의 잔상을 지운다.
        for old_id, old in list(self.vehicle_boxes.items()):
            if old_id in observed_ids or old['measured_s'] >= fit['measured_s']:
                continue
            predicted = project_box(old, timestamp, max_age=VEHICLE_HOLD_S)
            if math.dist(predicted['center'][:2], box['center'][:2]) <= .8:
                del self.vehicle_boxes[old_id]
                if previous is None:
                    previous = old
        self.vehicle_boxes[track_id] = fit_vehicle(track, position, previous) or fit
        return True

    def remember_post(self, track, box, ground_z):
        """낮고 좁은 고정 시설물의 마지막 관측을 잠시 유지한다."""
        fit = track.get('display_box')
        if fit is None:
            return False
        track_speed = math.hypot(track['vx'], track['vy'])
        speed = max(track_speed, math.hypot(*fit['velocity']))
        track_id = track['id']
        previous = self.post_boxes.get(track_id)
        is_post = (speed <= .30 and max(box['extent'][:2]) <= .36 and
                   box['extent'][2] <= .43 and .20 <= box['center'][2] - ground_z <= 1.05)
        if is_post and previous is None:
            # 추적이 잠깐 끊겨 ID가 바뀌어도 같은 자리에 박스를 중복해서 그리지 않는다.
            replaced = next((i for i, (_, old_box) in self.post_boxes.items()
                             if math.dist(old_box['center'][:2], fit['center'][:2]) <= .32), None)
            if replaced is not None:
                previous = self.post_boxes.pop(replaced)
        nearby = previous is not None and math.dist(box['center'][:2], previous[1]['center'][:2]) <= .40
        if not is_post:
            if nearby and track_speed <= .65:
                return True
            self.post_boxes.pop(track_id, None)
            return False

        stamp = fit['measured_s']
        if nearby:
            last_stamp, last = previous
            if stamp <= last_stamp:
                self.post_boxes[track_id] = previous
                return True
            # 추정된 움직임 대신 실제 측정 위치를 평균해 반사점 변화에 따른 떨림을 줄인다.
            box = {key: [a + .25*(b-a) for a, b in zip(last[key], fit[key])]
                   for key in ('center', 'extent')}
        else:
            box = {key: list(fit[key]) for key in ('center', 'extent')}
        box['yaw'] = 0.
        self.post_boxes[track_id] = (stamp, box)
        return True

    def remember_pedestrian(self, track, box, ground_z, timestamp, observed_ids):
        """보행자 크기의 관측 박스만 짧은 누락을 이어서 표시한다."""
        track_id = track['id']
        fit = pedestrian_fit(track, box, ground_z, strict=self.fit_full_vehicles)
        if fit is None:
            self.pedestrian_boxes.pop(track_id, None)
            return False
        # 새 ID가 현재 같은 위치를 관측하면 직전 ID의 추정 박스를 지운다.
        for old_id, old_fit in list(self.pedestrian_boxes.items()):
            if old_id != track_id and old_id not in observed_ids:
                old_center = project_box(old_fit, timestamp)['center']
                if math.dist(old_center[:2], box['center'][:2]) <= .45:
                    del self.pedestrian_boxes[old_id]
        self.pedestrian_boxes[track_id] = fit
        return True

    def draw_box(self, box, *, risk, lifetime):
        center = carla.Location(*box['center'])
        extent = carla.Vector3D(*box['extent'])
        color = carla.Color(1, 0, 1) if risk else carla.Color(0, 1, 1)
        self.debug.draw_box(carla.BoundingBox(center, extent), carla.Rotation(yaw=box['yaw']),
                            .085 if risk else .05, color, lifetime, False)

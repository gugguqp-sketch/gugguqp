"""입구에 접근하면 올라가는 CARLA 차단봉. 자율차에 개방 신호를 보내지 않는다."""

import math

import carla

from yongam_parking_gate_scene import cube_blueprint, spawn_cube

PIVOT_Y = 1.58
PIVOT_Z = 1.04
SEGMENT_M = .21
SEGMENTS = 15
LENGTH_M = SEGMENT_M*SEGMENTS
LIFT_SECONDS = 1.75
OPEN_WAIT_S = 1.0
POSE_INTERVAL_S = .10


class ParkingBarrier:
    def __init__(self, world, owned, placement):
        self.world = world
        self.owned = owned
        self.placement = placement
        self.request_time = None
        self.last_pose_time = None
        self.angle = 0.0
        self.blueprint = cube_blueprint(world, SEGMENT_M)
        self.segments = [
            spawn_cube(world, owned, f'boom-{i}', self.transform((i+.5)*SEGMENT_M, 0),
                       SEGMENT_M)
            for i in range(SEGMENTS)
        ]
        for i in range(3):
            spawn_cube(world, owned, f'cabinet-{i}', placement(0, PIVOT_Y+.11, (i+.5)*.38), .39)

    def transform(self, distance, angle, offset=0.0):
        transform = self.placement(offset, PIVOT_Y-distance*math.cos(angle),
                                   PIVOT_Z+distance*math.sin(angle))
        transform.rotation.roll = math.degrees(angle)
        return transform

    def update(self, client, now, nose_distance, speed):
        if self.request_time is None and 1.4 < nose_distance < 3.6 and speed < .10:
            self.request_time = now
        if self.request_time is None:
            return
        t = min(1.0, max(0.0, (now-self.request_time-OPEN_WAIT_S)/LIFT_SECONDS))
        raised = math.pi/2 * (t*t*(3-2*t))
        if abs(self.angle-raised) < 1e-7:
            return
        if t < 1 and self.last_pose_time is not None and now-self.last_pose_time < POSE_INTERVAL_S-1e-6:
            return
        self.replace_pose(client, raised)
        self.angle = raised
        self.last_pose_time = now

    def replace_pose(self, client, raised):
        # CARLA 0.9.15의 이동 메시에서는 주차장 센서 반사가 빠졌다.
        # 다음 물리 틱 전에 고정 충돌 메시를 새 봉 자세로 함께 교체한다.
        old_ids = [actor.id for actor in self.segments]
        commands = [carla.command.DestroyActor(actor_id) for actor_id in old_ids]
        commands += [
            carla.command.SpawnActor(self.blueprint, self.transform((i+.5)*SEGMENT_M, raised))
            for i in range(SEGMENTS)
        ]
        responses = client.apply_batch_sync(commands, False)
        removed = {actor_id for actor_id, response in zip(old_ids, responses) if not response.has_error()}
        self.owned[:] = [(name, actor) for name, actor in self.owned if actor.id not in removed]
        new_ids = [r.actor_id for r in responses[len(old_ids):] if not r.has_error()]
        self.segments = list(self.world.get_actors(new_ids)) if new_ids else []
        self.owned.extend((f'boom-{actor.id}', actor) for actor in self.segments)
        unresolved = set(new_ids) - {actor.id for actor in self.segments}
        if unresolved:
            client.apply_batch_sync([carla.command.DestroyActor(actor_id) for actor_id in unresolved], False)
            raise RuntimeError('새 차단봉 메시를 확인하지 못했습니다.')
        if any(r.has_error() for r in responses):
            raise RuntimeError('차단봉 메시의 위치를 갱신하지 못했습니다.')

    def draw(self):
        colors = [(66,62,54),(83,10,15)]
        for i in range(9):
            a = self.transform(LENGTH_M*i/9, self.angle, -.112).location
            b = self.transform(LENGTH_M*(i+1)/9, self.angle, -.112).location
            self.world.debug.draw_line(a, b, thickness=.097, color=carla.Color(*colors[i%2]), life_time=.17)
        for i in range(7):
            z = .17+i*.13
            a = self.placement(-.204, PIVOT_Y-.08, z).location
            b = self.placement(-.204, PIVOT_Y+.28, z).location
            self.world.debug.draw_line(a, b, thickness=.092, color=carla.Color(82,53,12), life_time=.17)

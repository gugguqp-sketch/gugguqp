"""화면 전용: 새 물리 프레임 수신 직후 차량과 같은 자세로 시점을 갱신."""
import math
import carla


def follow_pose(transform):
    yaw = math.radians(transform.rotation.yaw)
    return carla.Transform(
        carla.Location(x=transform.location.x-12*math.cos(yaw),
                       y=transform.location.y-12*math.sin(yaw),
                       z=transform.location.z+6),
        carla.Rotation(pitch=-23, yaw=transform.rotation.yaw))


def fixed_follow(spectator, transform):
    camera = follow_pose(transform)
    spectator.set_transform(camera)
    return camera


class FramePacer:
    """긴 프레임 직후 밀린 시간을 한꺼번에 따라잡지 않는다."""
    def __init__(self, dt, enabled=True):
        self.dt = dt
        self.enabled = enabled
        self.last = None
        self.samples = []

    def wait(self):
        import time
        if self.last is not None:
            if self.enabled:
                time.sleep(max(0., self.last+self.dt-time.monotonic()))
            now = time.monotonic()
            self.samples.append((now-self.last)*1000)
            self.last = now
        else:
            self.last = time.monotonic()

    def report(self):
        ordered = sorted(self.samples)
        if not ordered:
            return {}
        return dict(count=len(ordered), median_ms=round(ordered[len(ordered)//2],2),
                    p95_ms=round(ordered[int(len(ordered)*.95)],2), max_ms=round(ordered[-1],2),
                    over_75_ms=sum(x>75 for x in ordered))

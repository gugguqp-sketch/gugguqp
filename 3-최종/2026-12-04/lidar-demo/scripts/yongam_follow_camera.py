"""화면 전용: 새 물리 프레임 수신 직후 차량과 같은 자세로 시점을 갱신."""
import math
import carla


def fixed_follow(spectator, transform):
    yaw = math.radians(transform.rotation.yaw)
    camera = carla.Transform(
        carla.Location(x=transform.location.x-12*math.cos(yaw),
                       y=transform.location.y-12*math.sin(yaw),
                       z=transform.location.z+6),
        carla.Rotation(pitch=-23, yaw=transform.rotation.yaw))
    spectator.set_transform(camera)
    return camera

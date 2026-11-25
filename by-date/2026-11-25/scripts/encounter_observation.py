"""차량별 합성 관측과 상대 발견 제동. 수동 행동 설정을 입력받지 않는다."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Observation:
    observed_at: float
    visible: bool
    distance_m: float | None
    speed_m_s: float | None


def observe(own, peer, now, max_range=45., half_fov_deg=70.):
    """거리·시야각 제한만 적용. 건물/정차 차량 가림과 측정 오차는 미구현."""
    dx,dy=peer['x']-own['x'],peer['y']-own['y']
    d=math.hypot(dx,dy)
    angle=abs((math.degrees(math.atan2(dy,dx))-own['yaw']+180)%360-180)
    visible=d<=max_range and angle<=half_fov_deg
    return Observation(now,visible,d if visible else None,peer['speed'] if visible else None)


class EncounterStop:
    """각 차량이 독립적으로 발견 시점을 기록하고 제동을 유지하는 첫 단계."""
    def __init__(self):
        self.phase='APPROACH'
        self.detected_at=None
        self.approach_speed=None
        self.stop_since=None

    def step(self, now, own_speed, observation):
        if observation.observed_at>now or now-observation.observed_at>.2:
            self.phase='STALE_STOP'
        elif self.phase=='APPROACH' and observation.visible:
            self.phase='BRAKE'
            self.detected_at=now
            self.approach_speed=own_speed
        if self.phase!='APPROACH':
            if own_speed<=.1:
                if self.stop_since is None:self.stop_since=now
                if now-self.stop_since>=1 and self.phase!='STALE_STOP':self.phase='WAIT'
            else:self.stop_since=None
        return self.phase

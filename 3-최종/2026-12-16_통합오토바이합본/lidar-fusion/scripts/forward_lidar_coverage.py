"""CARLA 직선 보행자 시험의 전방 반사점 갱신을 구간별로 확인한다."""
from dataclasses import dataclass
import math
import struct


POINT = struct.Struct('<ffff')
SIDE = math.tan(math.radians(15))
ZONES = ('left', 'center', 'right')


def remove_forward_returns(raw):
    """검증 시나리오에서만 앞쪽 ±45도 반사점을 입력에서 제거한다."""
    return b''.join(POINT.pack(x, y, z, strength) for x, y, z, strength in POINT.iter_unpack(raw)
                    if not (x > 0 and abs(y) <= x))


@dataclass(frozen=True)
class Evidence:
    stamp: float
    travel_m: float


class ForwardLidarCoverage:
    def __init__(self, *, age_limit_s=.16, travel_limit_m=.65, recovery_s=.10, minimum_returns=8):
        self.age_limit_s = age_limit_s
        self.travel_limit_m = travel_limit_m
        self.recovery_s = recovery_s
        self.minimum_returns = minimum_returns
        self.last = {}
        self.healthy_since = None

    def observe(self, stamp, travel_m, raw):
        counts = dict.fromkeys(ZONES, 0)
        for x, y, z, strength in POINT.iter_unpack(raw):
            if (x < 2.7 or abs(y) > x or x*x + y*y > 900. or
                    not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z) and
                         math.isfinite(strength) and strength > 0.)):
                continue
            zone = 'left' if y < -SIDE*x else 'right' if y > SIDE*x else 'center'
            counts[zone] += 1
        for zone, count in counts.items():
            if count >= self.minimum_returns and (zone not in self.last or stamp > self.last[zone].stamp):
                self.last[zone] = Evidence(stamp, travel_m)

    def evaluate(self, stamp, travel_m):
        ages = {zone: max(0., stamp - self.last[zone].stamp) if zone in self.last else None for zone in ZONES}
        distances = {zone: max(0., travel_m - self.last[zone].travel_m) if zone in self.last else None for zone in ZONES}
        missing = [zone for zone in ZONES if ages[zone] is None or ages[zone] > self.age_limit_s
                   or distances[zone] > self.travel_limit_m]
        if missing:
            self.healthy_since = None
        elif self.healthy_since is None:
            self.healthy_since = stamp
        recovering = not missing and stamp - self.healthy_since < self.recovery_s - 1e-6
        return dict(ages_s=ages, distances_m=distances, missing=missing, recovering=recovering,
                    ready=not missing and not recovering)

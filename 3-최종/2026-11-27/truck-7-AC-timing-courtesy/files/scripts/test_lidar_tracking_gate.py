"""빠른 물체 이어 붙이기(도로 방향 허용 거리) 시험. CARLA 없이 실행."""
import unittest

from lidar_tracking import Tracker


def det(x, y):
    return dict(centroid_m=[x, y, 1.0], bounds_min_m=[x-.4, y-1., .3], bounds_max_m=[x+.4, y+1., 1.6],
                point_count=20, nearest_return_m=10.)


class GateTest(unittest.TestCase):
    def run_fast(self, tracker, speed=27.8, steps=6, dt=.1):
        ids = []
        for k in range(steps):
            tracks = tracker.update(k*dt + .1, [det(-1.65, -60 + speed*dt*k)])
            ids.append([t['id'] for t in tracks if t['observed']][0])
        return ids

    def test_default_gate_breaks_fast_object(self):
        # 100 km/h(27.8 m/s)는 0.1초에 2.78 m 이동: 기본 1.5 m 허용 거리로는 첫 연결이 끊긴다.
        ids = self.run_fast(Tracker(expiry=1., gate=1.5))
        self.assertGreater(len(set(ids)), 1)

    def test_along_gate_keeps_one_id(self):
        ids = self.run_fast(Tracker(expiry=1., gate=1.5, along_gate_speed=32.))
        self.assertEqual(len(set(ids)), 1)

    def test_along_gate_does_not_widen_sideways(self):
        tr = Tracker(expiry=1., gate=1.5, along_gate_speed=32.)
        tr.update(.1, [det(-1.65, -40)])
        tracks = tr.update(.2, [det(-1.65 + 2.5, -40)])          # 옆으로 2.5 m: 다른 물체여야 함
        self.assertEqual(len({t['id'] for t in tracks}), 2)

    def test_default_behavior_unchanged_for_slow(self):
        for gate_speed in (None, 32.):
            tr = Tracker(expiry=1., gate=1.5, along_gate_speed=gate_speed)
            ids = [[t['id'] for t in tr.update(.1*k + .1, [det(0, -20 + .5*k)])][0] for k in range(5)]
            self.assertEqual(len(set(ids)), 1)


    def test_widen_only_in_region(self):
        t = Tracker(along_gate_speed=32.)
        t.along_gate_skip = (-15., 15.)                             # 교차로 안(-15~15)만 기본 문, 양쪽 진입로는 넓힘
        self.assertIsNotNone(t._gate_distance((0., -30.), (0., -27.5), .1))   # 맞은편 진입로: 2.5 m 도 같은 물체
        self.assertIsNotNone(t._gate_distance((0., 30.), (0., 27.5), .1))     # 우리 뒤(칼치기 오토바이): 넓힘
        self.assertIsNone(t._gate_distance((0., 5.), (0., 7.5), .1))          # 교차로 안: 기본 1.5 m 그대로


if __name__ == '__main__':
    unittest.main()

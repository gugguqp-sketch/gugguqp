"""주행 전후에 실행하는 입력 재현 및 속도 경계 검사."""
import json
import os
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from collect_timing_trials import plan, random_full
from validation_input import ScenarioInput
from yongam_walker_native import NativeWalker
from yongam_height_clearance_trial import ramp_target, MAX_MPS, RAMP_MPS


class TimingTest(unittest.TestCase):
    def test_ramp(self):
        ys = [ramp_target(i/10) for i in range(190, 541)]
        self.assertEqual(ys[0], 2.65)
        self.assertEqual(max(ys), RAMP_MPS)
        self.assertEqual(min(ys), MAX_MPS)
        self.assertEqual(ys[-1], MAX_MPS)
        self.assertLess(max(abs(x-y) for x,y in zip(ys,ys[1:])), .03)

    def test_random_full(self):
        a = random_full(12, 3)
        self.assertEqual(a, random_full(12, 3))
        for key,lo,hi in [('space_frame',1,100),('walker_x_trigger',-26,-18)]:
            values=[r[key] for r in a]
            self.assertEqual(len(set(values)),12)
            self.assertTrue(all(lo<=v<=hi for v in values))
            self.assertNotEqual(values,[r[key] for r in random_full(12,4)])

    def test_inputs(self):
        for c in plan()+random_full(3, 4):
            with self.subTest(c=c['case_id']), patch.dict(os.environ,VALIDATION_CASE=json.dumps(c)), \
                    patch.object(NativeWalker, '__init__', return_value=None), patch.object(NativeWalker, 'poll'):
                ego = SimpleNamespace(get_location=lambda: SimpleNamespace(x=-30))
                w = ScenarioInput(None, [], [('A',ego)])
                w.view = [None]
                w.handled_launch_count = 0
                for i in range(40):
                    w.poll()
                    self.assertEqual(w.ready, i==39)
                    self.assertFalse(w.take_launch_request())
                requests, walk = [], []
                for step in range(1,121):
                    w.poll()
                    if w.take_launch_request():
                        requests.append(step)
                    walk.append(w.latest[1][1])
                self.assertEqual(requests, [c['space_frame']] if c['space_frame'] else [])
                steps = (9 if c['run'] else 18) if c['walker_x_trigger'] is not None else 0
                self.assertEqual(walk.count(1),steps)
                self.assertEqual(walk.count(-1),steps)
                self.assertEqual(walk[-1],0)


if __name__ == '__main__':
    unittest.main()

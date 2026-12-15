"""같은 차로의 출발과 교차 방향 이동을 분리해 확인한다."""
from types import SimpleNamespace
import unittest

from yongam_journey import TrafficFlow


class FlowTests(unittest.TestCase):
    def setUp(self):
        self.flow = TrafficFlow(SimpleNamespace(x=0, y=0))

    @staticmethod
    def cloud(x, y, cross=False):
        return [(x+(j if cross else i)*.4, y+(i if cross else j)*.4, .7)
                for i in range(-4,5) for j in range(-1,2)]

    def test_empty(self):
        for i in range(10):
            self.assertEqual(self.flow.update(i*.15,[])['estimate'],'unknown')

    def test_cross_and_loss(self):
        for i in range(5):
            state=self.flow.update(i*.15,self.cloud(-17,-4+i,True))
        self.assertEqual(state['estimate'],'red')
        self.assertEqual(self.flow.update(.75,[])['estimate'],'unknown')

    def test_lead_must_first_stop(self):
        for i in range(5):
            state=self.flow.update(i*.15,self.cloud(-3-i,0))
        self.assertEqual(state['estimate'],'unknown')
        for i in range(6):
            state=self.flow.update(1+i*.15,self.cloud(-7,0))
        self.assertEqual(state['estimate'],'unknown')
        for i in range(3):
            state=self.flow.update(1.9+i*.15,self.cloud(-8-i,0))
        self.assertEqual(state['estimate'],'green')

    def test_departing_turn_clear_of_ego_lane(self):
        for i in range(4):
            state=self.flow.update(i*.15,self.cloud(-14-i*.5,2+i*.6,True))
        self.assertNotEqual(state['estimate'],'red')

    def test_diagonal_entry_remains_a_veto(self):
        for i in range(4):
            state=self.flow.update(i*.15,self.cloud(-14-i*.5,5-i*.6,True))
        self.assertEqual(state['estimate'],'red')

    def test_straight_crossing_still_blocks_on_far_side(self):
        for i in range(4):
            state=self.flow.update(i*.15,self.cloud(-16,2+i*.6,True))
        self.assertEqual(state['estimate'],'red')

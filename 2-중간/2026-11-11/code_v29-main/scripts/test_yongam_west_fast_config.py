"""CARLA 없이: 서쪽 도로 속도 상향 설정(complete-signal-v29-flow-west-fast) 검사."""
import json
import unittest
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
BASE=json.loads((ROOT/'configs/yongam/complete-signal-v29-flow.json').read_text())
FAST=json.loads((ROOT/'configs/yongam/complete-signal-v29-flow-west-fast.json').read_text())
TEAM=json.loads((ROOT/'configs/yongam/complete-signal-flow-fast-v10-rear.json').read_text())


class Tests(unittest.TestCase):
    def test_intersection_decision_unchanged(self):
        for k in ('flow_turn','vehicles','occlusion_speed_m_s','north_track_max_speed_m_s','responsive_walker_guard','walker_resume_clear_s'):
            if k=='vehicles':
                self.assertEqual(FAST[k]['A'],BASE[k]['A']);self.assertEqual(FAST[k]['C'],BASE[k]['C'])
            else:self.assertEqual(FAST[k],BASE[k],k)

    def test_speeds_within_vehicle_limits(self):
        self.assertLessEqual(FAST['west_cruise_m_s'],FAST['vehicles']['A']['max_speed_m_s'])
        self.assertLessEqual(FAST['west_cruise_m_s'],FAST['vehicles']['B']['max_speed_m_s'])     # B 도 서쪽 도로 순항
        self.assertLessEqual(FAST['outer_speed']['straight_m_s'],FAST['max_speed_m_s'])
        self.assertEqual(FAST['occlusion_speed_m_s'],4.5)                                         # 가림 구역 감속은 유지

    def test_latest_team_values(self):
        self.assertEqual(FAST['walker'],TEAM['walker']);self.assertEqual(FAST['outer_speed'],TEAM['outer_speed'])
        self.assertEqual(FAST['parked_vehicles'],TEAM['parked_vehicles'])
        self.assertNotIn('west_cruise_m_s',BASE)                                                  # 기본 v29-flow 는 그대로


if __name__=='__main__':
    unittest.main()

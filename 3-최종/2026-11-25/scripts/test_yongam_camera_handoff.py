"""빠른 좌회전 뒤 옆 차로의 점선으로 조향이 바뀌는 실제 실패 재현."""
import unittest
from yongam_camera_lane import steering_observation_allowed

CFG=dict(max_steering_offset_m=.8,max_steering_heading_deg=8.)

class CameraHandoff(unittest.TestCase):
    def test_adjacent_lane_fit_from_failed_run_is_rejected(self):
        self.assertFalse(steering_observation_allowed(dict(lane_center_offset_m=2.933,heading_error_deg=-13.628),CFG))

    def test_remaining_turn_angle_is_rejected(self):
        self.assertFalse(steering_observation_allowed(dict(lane_center_offset_m=.1,heading_error_deg=13.5),CFG))

    def test_aligned_current_lane_is_accepted(self):
        self.assertTrue(steering_observation_allowed(dict(lane_center_offset_m=.15,heading_error_deg=1.2),CFG))

    def test_missing_line_cannot_control(self):
        self.assertFalse(steering_observation_allowed({},CFG))

    def test_old_configuration_preserves_previous_fit_acceptance(self):
        self.assertTrue(steering_observation_allowed(dict(lane_center_offset_m=2.933,heading_error_deg=-13.628),{}))

if __name__=='__main__':unittest.main()

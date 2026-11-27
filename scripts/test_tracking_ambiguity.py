
import unittest

from tracking_ambiguity import is_ambiguous


class TrackingAmbiguityTest(unittest.TestCase):

    def test_close_candidates_are_ambiguous(self):
        self.assertTrue(is_ambiguous([1.20, 1.25]))

    def test_far_candidates_are_not_ambiguous(self):
        self.assertFalse(is_ambiguous([1.20, 3.00]))

    def test_single_candidate_is_not_ambiguous(self):
        self.assertFalse(is_ambiguous([1.20]))

    def test_empty_candidates_are_not_ambiguous(self):
        self.assertFalse(is_ambiguous([]))

    def test_custom_margin(self):
        self.assertTrue(
            is_ambiguous([1.0, 1.4], margin_m=0.5)
        )

    def test_negative_distance_raises_error(self):
        with self.assertRaises(ValueError):
            is_ambiguous([1.0, -0.5])


if __name__ == "__main__":
    unittest.main()


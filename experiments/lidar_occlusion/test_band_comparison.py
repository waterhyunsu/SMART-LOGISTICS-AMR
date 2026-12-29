"""거리 밴드 비교의 경계, 집계 단위와 원본 보존 검사."""
import unittest

from .band_comparison import compare, published_target_bounds, target_overlap
from .occlusion import Scan


class BandComparisonTest(unittest.TestCase):
    def test_distinct_bands_same_frame_and_below_minimum(self):
        scan = Scan(0, 120, 1, (.164, .165, .192, .189, .214), minimum=.20)
        rows = compare([scan])['comparisons']
        self.assertEqual(rows['outer_0']['all']['residual_points'], 3)
        self.assertEqual(rows['outer_0']['all']['residual_frames'], 1)
        self.assertEqual(rows['outer_1']['rear_left_120_121']['farther_added'], 1)
        self.assertEqual(rows['outer_5']['all']['residual_points'], 2)
        self.assertEqual(rows['symmetric_2']['all']['closer_added'], 0)
        self.assertEqual(rows['symmetric_3']['rear_left_122_124']['closer_added'], 1)
        self.assertEqual(rows['symmetric_5']['all']['residual_points'], 1)
        self.assertEqual(scan.ranges, (.164, .165, .192, .189, .214))

    def test_unmatched_angle_and_raw_limits(self):
        scan = Scan(0, 301, 1, (.155, .165, .166, .300, .301, 0, float('nan')))
        rows = compare([scan])['comparisons']
        self.assertEqual(rows['outer_1']['other']['residual_points'], 1)
        self.assertEqual(rows['outer_1']['all']['raw_points'], 4)
        self.assertEqual(rows['outer_1']['all']['residual_points'], 2)
        self.assertEqual(rows['outer_0']['all']['residual_points'], 3)

    def test_published_distances(self):
        for overlaps in published_target_bounds().values():
            self.assertFalse(any(overlaps.values()))

    def test_same_bearing_target_and_partial_loss(self):
        scans = [Scan(0, -56, 4, (.75, 0)), Scan(0, -56, 4, (.75, .75))]
        for distance in (None, 250):
            result = target_overlap(scans, .75, replay_mm=distance)
            self.assertEqual(result['points'], 3)
            self.assertEqual(result['symmetric_5']['overlap_points'], 0)
        result = target_overlap(scans, .75, replay_mm=154)
        self.assertEqual(result['outer_5']['overlap_points'], 0)
        self.assertEqual(result['symmetric_1'], {'overlap_points': 2, 'lost_frames': 1})

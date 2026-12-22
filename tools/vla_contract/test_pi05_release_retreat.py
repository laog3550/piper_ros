"""纯几何测试：工具线段退出，不能用单点位移代替完整工具分离。"""
import unittest

import numpy as np

from pi05_release_retreat import segment_distance, retreat_distance


class RetreatTests(unittest.TestCase):
    def test_parallel_crossing_degenerate_and_disjoint_segments(self):
        axis = np.array([[0., 0., 0.], [100., 0., 0.]])
        self.assertAlmostEqual(segment_distance(axis, axis + [0, 80, 0]), 80.)
        self.assertAlmostEqual(segment_distance(axis, [[50, -50, 0], [50, 50, 0]]), 0.)
        self.assertAlmostEqual(segment_distance(axis, [[110, 0, 0], [120, 0, 0]]), 10.)
        self.assertAlmostEqual(segment_distance(axis, [[50, 3, 4], [50, 3, 4]]), 5.)
        self.assertAlmostEqual(segment_distance(axis, axis[::-1]), 0.)

    def test_far_tip_with_overlapping_tool_or_lagging_feedback_is_not_clear(self):
        original = np.array([[0., 0., 0.], [135.8, 0., 0.]])
        rotated = np.array([[0., 0., 0.], [0., 135.8, 0.]])
        self.assertGreater(np.linalg.norm(original[1] - rotated[1]), 100.)
        self.assertEqual(segment_distance(original, rotated), 0.)
        away = original + [0, 150, 0]
        self.assertEqual(retreat_distance([original, original], [original, away]), 0.)
        self.assertAlmostEqual(retreat_distance([original, original], [away, away]), 150.)

    def test_invalid_geometry_is_refused(self):
        for invalid in ([0., 0., 0.], [[0, 0, 0], [0, float('nan'), 0]]):
            with self.assertRaises(ValueError):segment_distance(invalid, np.zeros((2, 3)))


if __name__ == '__main__':unittest.main()

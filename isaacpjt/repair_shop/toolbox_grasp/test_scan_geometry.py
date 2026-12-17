import math
import unittest

import numpy as np

from scan_geometry import approach_goal, choose_target, project_mask_center, suppress_cross_class


class ScanGeometryTest(unittest.TestCase):
    def test_project_and_choose(self):
        mask = np.ones((10, 10), dtype=bool)
        depth = np.full((10, 10), 2.0)
        depth[0, :] = np.nan
        world = project_mask_center(mask, depth, 100, 100, 4.5, 4.5, np.eye(3), [1, 2, 3])
        np.testing.assert_allclose(world, [1, 1.99, 1], atol=0.011)
        candidates = [{'class': 'toolbox_A', 'confidence': 0.9, 'world': [3, 0, 0.5]},
                      {'class': 'toolbox_A', 'confidence': 0.9, 'world': [1, 0, 0.5]},
                      {'class': 'toolbox_B', 'confidence': 0.9, 'world': [0, 0, 0.5]}]
        self.assertEqual(choose_target(candidates, 'toolbox_A', [0, 0])['world'][0], 1)
        np.testing.assert_allclose(approach_goal([1, 2, 0], -math.pi / 2, .8), [1, 2.8, -math.pi / 2])

    def test_false_detections_filtered(self):
        floor = {'class': 'toolbox_A', 'confidence': 0.9, 'world': [0.5, 0, 0.003]}      # 바닥 근처
        weak = {'class': 'toolbox_A', 'confidence': 0.16, 'world': [0.6, 0, 0.58]}       # 낮은 신뢰도
        real = {'class': 'toolbox_A', 'confidence': 0.74, 'world': [5, 0, 0.58]}
        self.assertIs(choose_target([floor, weak, real], 'toolbox_A', [0, 0]), real)
        with self.assertRaises(ValueError):
            choose_target([floor, weak], 'toolbox_A', [0, 0])

    def test_missing_depth_and_target_fail(self):
        with self.assertRaises(ValueError):
            project_mask_center(np.ones((5, 5)), np.zeros((5, 5)), 10, 10, 2, 2, np.eye(3), [0, 0, 0])
        with self.assertRaises(ValueError):
            choose_target([], 'toolbox_A', [0, 0])

    def test_suppress_cross_class_keeps_higher_confidence(self):
        dets = [{'class': 'toolbox_B', 'confidence': 0.92, 'world': [1.79, 5.57, 0.69]},
                {'class': 'toolbox_A', 'confidence': 0.63, 'world': [1.80, 5.57, 0.69]},
                {'class': 'toolbox_A', 'confidence': 0.97, 'world': [1.99, 5.57, 0.66]}]
        kept = suppress_cross_class(dets)
        self.assertEqual([d['class'] for d in kept], ['toolbox_A', 'toolbox_B'])


if __name__ == '__main__':
    unittest.main()

"""CPU 전용: 합성 깊이로 트레이 점유 격자와 빈 자리 계획을 확인한다 (물리 검증 아님)."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from worker_tray_layout import ITEM_GAP_M, WORKER_TRAY_BOUNDS, mark_placed, occupancy_from_depth, plan_slot

SURFACE = 0.45
CAM_Z = 2.0
# 위에서 아래로 보는 카메라: 카메라 +z(전방) = world -z, +x = world +x, +y(아래) = world +y
ROT = np.array([[1, 0, 0], [0, 1, 0], [0, 0, -1]], float)


def top_depth(boxes, fx=300.0, w=640, h=480):
    cam = np.array([1.5, 5.6, CAM_Z])
    v, u = np.mgrid[0:h, 0:w]
    # 각 픽셀의 광선과 높이 평면의 교점으로 깊이를 만든다 (가장 높은 면이 이긴다)
    depth = np.full((h, w), CAM_Z - SURFACE)
    for (x0, x1, y0, y1, top) in boxes:
        d = CAM_Z - top
        wx = cam[0] + (u - (w - 1) / 2) * d / fx
        wy = cam[1] + (v - (h - 1) / 2) * d / fx
        hit = (wx >= x0) & (wx <= x1) & (wy >= y0) & (wy <= y1)
        depth[hit] = np.minimum(depth[hit], d)
    return depth, cam


class TrayLayoutTest(unittest.TestCase):
    def test_empty_tray_places_near_reference(self):
        depth, cam = top_depth([])
        occ, seen = occupancy_from_depth(depth, cam, ROT, 300.0, 300.0, surface_z_m=SURFACE)
        self.assertFalse(occ.any())
        slot = plan_slot(occ, seen, (0.32, 0.11), reference_xy=(0.9, 5.2))
        self.assertIsNotNone(slot)
        self.assertLess(slot.x_m, 1.2)

    def test_avoids_existing_box(self):
        depth, cam = top_depth([(0.9, 1.3, 5.2, 5.6, SURFACE + 0.25)])
        occ, seen = occupancy_from_depth(depth, cam, ROT, 300.0, 300.0, surface_z_m=SURFACE)
        self.assertTrue(occ.any())
        slot = plan_slot(occ, seen, (0.32, 0.11), reference_xy=(0.9, 5.2))
        x_min = slot.x_m - slot.size_x_m / 2
        y_min = slot.y_m - slot.size_y_m / 2
        overlap = (x_min < 1.3) and (slot.x_m + slot.size_x_m / 2 > 0.9) and \
                  (y_min < 5.6) and (slot.y_m + slot.size_y_m / 2 > 5.2)
        self.assertFalse(overlap)

    def test_unseen_cells_blocked_and_full_tray_returns_none(self):
        depth, cam = top_depth([(0.9, 2.1, 5.2, 6.0, SURFACE + 0.1)])
        occ, seen = occupancy_from_depth(depth, cam, ROT, 300.0, 300.0, surface_z_m=SURFACE)
        self.assertIsNone(plan_slot(occ, seen, (0.32, 0.11)))
        depth2, cam2 = top_depth([])
        occ2, seen2 = occupancy_from_depth(depth2, cam2, ROT, 300.0, 300.0, surface_z_m=SURFACE)
        seen2[:, :] = False
        self.assertIsNone(plan_slot(occ2, seen2, (0.32, 0.11)))

    def test_reach_radius_limits_candidates(self):
        occ = np.zeros((120, 80), bool)
        seen = np.ones_like(occ)
        occ[:, :] = True
        occ[70:119, 30:79] = False            # 먼 구석만 비어 있음 (물품 사이 여유 ITEM_GAP_M 를 빼도 들어갈 크기)
        self.assertIsNone(plan_slot(occ, seen, (0.1, 0.1), reference_xy=(0.9, 5.2), reach_radius_m=0.5))
        self.assertIsNotNone(plan_slot(occ, seen, (0.1, 0.1), reference_xy=(0.9, 5.2)))

    def test_sequential_placement_no_overlap(self):
        occ = np.zeros((120, 80), bool)
        seen = np.ones_like(occ)
        slots = []
        for fp in [(0.32, 0.11), (0.32, 0.11), (0.26, 0.34), (0.24, 0.18)]:
            s = plan_slot(occ, seen, fp, reference_xy=(0.9, 5.2))
            self.assertIsNotNone(s)
            for o in slots:
                gap_x = abs(s.x_m - o.x_m) - (s.size_x_m + o.size_x_m) / 2
                gap_y = abs(s.y_m - o.y_m) - (s.size_y_m + o.size_y_m) / 2
                self.assertGreaterEqual(max(gap_x, gap_y), ITEM_GAP_M - 1e-6)
            slots.append(s)
            occ = mark_placed(occ, s)


if __name__ == '__main__':
    unittest.main()

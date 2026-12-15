"""CPU-only planning and synthetic-depth checks; no claim of physics validation."""
import sys
import unittest
from collections import deque
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from multi_box_plan import CAPACITY, WORKER_TRAY_BOUNDS, compact_layout, plan_batches, plan_compaction, plan_worker_tray_slots
from tray_scan import scan_tray

class TestBatchPlanning(unittest.TestCase):
    def test_minimal_round_trips(self):
        for large in range(8):
            for small in range(8):
                batches = plan_batches(large, small)
                self.assertEqual(sum(b.count('L') for b in batches), large)
                self.assertEqual(sum(b.count('S') for b in batches), small)
                q = deque([(0, 0, 0)])
                seen = {(0, 0)}
                while q:
                    l, s, trips = q.popleft()
                    if (l, s) == (large, small):
                        self.assertEqual(len(batches), trips)
                        break
                    for template in CAPACITY:
                        nxt = (min(large, l + template.count('L')), min(small, s + template.count('S')))
                        if nxt not in seen:
                            seen.add(nxt)
                            q.append((*nxt, trips + 1))
                for batch in batches:
                    placements = compact_layout([(str(i), kind) for i, kind in enumerate(batch)])
                    for a, b in zip(placements, placements[1:]):
                        self.assertLessEqual(a.center_y_m+a.y_size_m/2, b.center_y_m-b.y_size_m/2+1e-9)

    def test_mixed_load_and_rescan(self):
        self.assertEqual(plan_batches(2, 4), [['L','S','S'],['L','S','S']])
        plan = plan_compaction([{'id':'l1','kind':'L','x_m':-.44,'y_m':.1}], ('s1','S'))
        self.assertFalse(plan['ready_to_insert'])
        self.assertTrue(plan['rescan_required_after_each_move'])
        self.assertEqual(plan['moves'][0]['id'], 'l1')

    def test_invalid_capacity_rejected(self):
        with self.assertRaises(ValueError): compact_layout([('a','L'),('b','L'),('c','S')])
        with self.assertRaises(ValueError): plan_batches(-1, 1)


    def test_existing_same_kind_not_displaced_by_incoming(self):
        plan = plan_compaction(
            [{'id': 'scan-1', 'kind': 'L', 'x_m': -.443, 'y_m': -.186},
             {'id': 'scan-2', 'kind': 'S', 'x_m': -.439, 'y_m': .075}],
            ('incoming-0-2', 'S'),
            position_tolerance_m=0.015,
        )
        self.assertTrue(plan['ready_to_insert'])
        self.assertEqual(plan['moves'], [])
        self.assertGreater(plan['incoming'].center_y_m, 0.20)

    def test_worker_tray_slots_non_overlapping(self):
        batches = plan_batches(2, 4)
        slots_by_trip = plan_worker_tray_slots(batches)
        flat = [s for trip in slots_by_trip for s in trip]
        self.assertEqual(len(flat), 6)
        x_min, x_max, y_min, y_max = WORKER_TRAY_BOUNDS
        for s in flat:
            self.assertGreaterEqual(s.center_x_m - s.x_size_m / 2, x_min)
            self.assertLessEqual(s.center_x_m + s.x_size_m / 2, x_max)
            self.assertGreaterEqual(s.center_y_m - s.y_size_m / 2, y_min)
            self.assertLessEqual(s.center_y_m + s.y_size_m / 2, y_max)
        for i, a in enumerate(flat):
            for b in flat[i + 1:]:
                sep_x = abs(a.center_x_m - b.center_x_m) - (a.x_size_m + b.x_size_m) / 2
                sep_y = abs(a.center_y_m - b.center_y_m) - (a.y_size_m + b.y_size_m) / 2
                self.assertTrue(sep_x > 0.01 or sep_y > 0.01)

class TestSyntheticTrayScan(unittest.TestCase):
    def test_mixed_boxes_depth_only(self):
        h,w,fx=403,640,320.
        yy,xx=np.indices((h,w)); cam=np.array([-.44,0.,1.7])
        depth=np.full((h,w),1.5,dtype=np.float32)
        for box in compact_layout([('L1','L'),('S1','S'),('S2','S')]):
            height=.30 if box.kind=='L' else .15
            d=cam[2]-(.2+height)
            x=cam[0]+(xx-(w-1)/2)*d/fx
            y=cam[1]-(yy-(h-1)/2)*d/fx
            depth[(abs(x-box.center_x_m)<=box.x_size_m/2)&(abs(y-box.center_y_m)<=box.y_size_m/2)] = d
        found=scan_tray(depth,cam,np.eye(3),fx,fx,np.zeros(3),np.eye(3),.2)
        self.assertEqual([d['kind'] for d in found],['L','S','S'])
        self.assertTrue(all(d['size_error_m'] < .025 for d in found))

if __name__ == '__main__': unittest.main()

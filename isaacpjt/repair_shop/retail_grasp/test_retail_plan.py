import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import retail_plan as rp  # noqa: E402


def visible_points(center, yaw, dims, cam, n=60, noise=0.0, rng=None):
    """직사각형 둘레 중 카메라를 향한 변의 점."""
    a, b = dims
    eu = np.array([math.cos(yaw), math.sin(yaw)])
    ev = np.array([-eu[1], eu[0]])
    pts = []
    for nrm, ln, other, half in ((eu, b, ev, a / 2), (-eu, b, ev, a / 2), (ev, a, eu, b / 2), (-ev, a, eu, b / 2)):
        mid = np.asarray(center) + nrm * half
        if np.dot(nrm, np.asarray(cam) - mid) <= 0:
            continue
        for t in np.linspace(-ln / 2, ln / 2, n):
            pts.append(mid + other * t)
    P = np.array(pts)
    if noise and rng is not None:
        P = P + rng.normal(0, noise, P.shape)
    return P


class FitTest(unittest.TestCase):
    def test_fit_recovers_pose_for_canister(self):
        rng = np.random.default_rng(0)
        dims = (0.159, 0.081)
        cam = np.array([12.3, -7.0])
        for yaw_deg in (0, 20, 45, 70, 90, 135):
            center = np.array([12.5, -8.7])
            P = visible_points(center, math.radians(yaw_deg), dims, cam, noise=0.002, rng=rng)
            fit = rp.fit_footprint(P, cam, dims)
            dy = (math.degrees(fit['yaw_long']) - yaw_deg + 90) % 180 - 90
            err = np.linalg.norm(fit['center'] - center)
            if yaw_deg in (0, 90):
                # 한 변만 보이면 yaw 는 맞지만 깊이 방향 중심은 사전 지식(뒤쪽)에 의존
                self.assertLess(abs(dy), 6.0, yaw_deg)
                self.assertLess(err, 0.05, yaw_deg)
            else:
                self.assertLess(abs(dy), 8.0, (yaw_deg, dy))
                self.assertLess(err, 0.03, (yaw_deg, err))

    def test_too_few_points(self):
        with self.assertRaises(ValueError):
            rp.fit_footprint(np.zeros((3, 2)), [0, 0], (0.1, 0.05))


class PlanTest(unittest.TestCase):
    cfg = rp.load_config()

    def test_dims_from_assets(self):
        L, W, H = rp.item_dims('engine_oil')
        self.assertAlmostEqual((L, W, H), (0.159, 0.081, 0.258), places=3)
        self.assertAlmostEqual(rp.item_dims('bulb_box'), (0.100, 0.100, 0.100), places=3)

    def test_grasp_closes_across_short_side(self):
        plan = rp.grasp_plan('engine_oil', 0.0, open_width_m=0.14, cfg=self.cfg)
        self.assertAlmostEqual(plan['closing_yaw'], math.pi / 2)
        self.assertAlmostEqual(plan['width_m'], 0.081)
        self.assertLess(plan['grasp_h_m'], plan['item_h_m'] - 0.03)

    def test_bulb_box_100mm_needs_124mm_opening(self):
        # 100 mm + 양쪽 12 mm 여유 = 124 mm. 2 mm 평면 캡의 실제 순개구 124.5 mm 로 통과한다.
        with self.assertRaises(ValueError) as cm:
            rp.grasp_plan('bulb_box', 0.0, open_width_m=0.123, cfg=self.cfg)
        self.assertIn('item_wider_than_gripper_opening', str(cm.exception))
        plan = rp.grasp_plan('bulb_box', 0.0, open_width_m=0.1245, cfg=self.cfg)
        self.assertAlmostEqual(plan['width_m'], 0.100)
        self.assertAlmostEqual(plan['closing_yaw'], math.pi / 2)

    def test_ceiling_check(self):
        ok, info = rp.ceiling_check(0.258, 0.16, 0.74, 0.20, self.cfg)
        self.assertTrue(ok, info)
        ok, info = rp.ceiling_check(0.258, 0.16, 0.74, 0.30, self.cfg)
        self.assertFalse(ok, info)
        self.assertTrue(rp.ceiling_check(0.258, 0.16, None, 0.9, self.cfg)[0])

    def test_capsule_box_clearance(self):
        lo, hi = [0, 0, 0.74], [4, 0.42, 0.86]
        # 판 아래 25 cm 에 수평으로 놓인 반지름 5 cm 캡슐 → 간격 0.74 - 0.5 - 0.05 ≈ 0.19
        self.assertAlmostEqual(rp.capsule_box_clearance([([1, 0.2, 0.5], [2, 0.2, 0.5], 0.05)], lo, hi), 0.19, places=2)
        # 판 속으로 파고든 캡슐 → 음수
        self.assertLess(rp.capsule_box_clearance([([1, 0.2, 0.7], [2, 0.2, 0.9], 0.05)], lo, hi), 0)
        # 판 앞 가장자리 밖(y>0.42) 8 cm 떨어진 캡슐 → 반지름 5 cm 를 빼고 3 cm
        self.assertAlmostEqual(rp.capsule_box_clearance([([1, 0.50, 0.8], [2, 0.50, 0.8], 0.05)], lo, hi), 0.03, places=2)

    def test_joint_path_limits(self):
        qs = np.deg2rad([[0] * 6, [90, 0, 0, 0, 0, 0], [180, 0, 0, 0, 0, 0]])
        self.assertTrue(rp.joint_path_report(qs, 200)[0])
        qs = np.deg2rad([[0] * 6, [180, 0, 0, 0, 0, 0], [-170, 0, 0, 0, 0, 0]])
        self.assertFalse(rp.joint_path_report(qs, 200)[0])

    def test_choose_detection(self):
        dets = [{'class': 'engine_oil', 'confidence': 0.9, 'world': [12.5, -8.6, 0.3]},
                {'class': 'engine_oil', 'confidence': 0.9, 'world': [13.0, -8.6, 0.3]},
                {'class': 'engine_oil', 'confidence': 0.2, 'world': [12.3, -8.6, 0.3]},
                {'class': 'washer_fluid', 'confidence': 0.9, 'world': [12.3, -8.6, 0.3]}]
        self.assertEqual(rp.choose_detection(dets, 'engine_oil', [12.3, -7.9])['world'][0], 12.5)
        with self.assertRaises(ValueError):
            rp.choose_detection(dets, 'bulb_box', [12.3, -7.9])

    def test_prim_rules(self):
        names = ['EngineOil_L0_C4_Front', 'EngineOil_L1_C5_Rear', 'Box_0_0', 'Box_0_0_Depth3', 'WasherFluid_L0_C6_Front']
        found = rp.find_item_prims(names, 'engine_oil', self.cfg)
        self.assertEqual(set(found), {'EngineOil_L0_C4_Front', 'EngineOil_L1_C5_Rear'})
        self.assertEqual(set(rp.find_item_prims(names, 'bulb_box', self.cfg)), {'Box_0_0', 'Box_0_0_Depth3'})

    def test_base_frame(self):
        x, y = rp.to_base_frame([1.0, 2.0, 0], [0, 0], math.pi / 2)
        self.assertAlmostEqual(x, 2.0)
        self.assertAlmostEqual(y, -1.0)


    def test_rear_row_only_when_front_empty(self):
        robot = [12.5, -7.0]
        near = {'class': 'bulb_box', 'confidence': 0.9, 'world': [12.5, -8.60, 0.40]}
        far_oil = {'class': 'engine_oil', 'confidence': 0.9, 'world': [12.5, -8.93, 0.40]}
        side_oil = {'class': 'engine_oil', 'confidence': 0.9, 'world': [13.2, -8.93, 0.40]}
        up_oil = {'class': 'engine_oil', 'confidence': 0.9, 'world': [12.5, -8.93, 1.10]}
        # 같은 열 앞에 다른 종류가 있으면 뒷줄은 가려짐
        self.assertIs(rp.choose_detection([near, far_oil, side_oil], 'engine_oil', robot), side_oil)
        # 다른 층의 앞줄은 가리지 않는다
        self.assertIs(rp.choose_detection([near, up_oil], 'engine_oil', robot), up_oil)
        # 앞줄이 비면 뒷줄을 잡는다
        self.assertIs(rp.choose_detection([far_oil], 'engine_oil', robot), far_oil)
        with self.assertRaises(ValueError):
            rp.choose_detection([near, far_oil], 'engine_oil', robot)


    def test_fit_tray_item(self):
        rng = np.random.default_rng(3)
        for yaw_deg in (0, 30, 80, 135):
            th = math.radians(yaw_deg)
            e, n = np.array([math.cos(th), math.sin(th)]), np.array([-math.sin(th), math.cos(th)])
            c = np.array([-0.4, 0.1])
            uv = rng.uniform([-0.0795, -0.0405], [0.0795, 0.0405], (600, 2))
            xy = c + uv[:, :1] * e + uv[:, 1:] * n
            z = rng.uniform(0.02, 0.26, (600, 1))
            pts = np.hstack([xy + rng.normal(0, 0.001, xy.shape), z + 0.5])
            floor = np.hstack([rng.uniform(c - 0.2, c + 0.2, (300, 2)), np.full((300, 1), 0.5)])
            fit = rp.fit_tray_item(np.vstack([pts, floor]), 0.5, c, (0.15, 0.15))
            self.assertLess(np.linalg.norm(fit['center_xy'] - c), 0.01)
            d = abs(((fit['yaw_long'] - th) + math.pi / 2) % math.pi - math.pi / 2)
            self.assertLess(math.degrees(d), 3.0)
            self.assertAlmostEqual(fit['top_z'], 0.76, delta=0.02)


    def test_nearest_equivalent(self):
        lim = np.array([[-6.4, 6.4]] * 6)
        home = np.deg2rad([0, -95, 130, 55, 90, 0])
        q = np.deg2rad([14, -84, -140, -72, 222, 300])
        t = rp.nearest_equivalent(home, q, lim)
        self.assertLessEqual(float(np.max(np.abs(t - q))), math.pi + 1e-6)
        self.assertTrue(np.allclose(np.sin(t), np.sin(home)) and np.allclose(np.cos(t), np.cos(home)))


    def test_best_home_flips_wrist(self):
        lim = np.array([[-6.4, 6.4]] * 6)
        home = np.deg2rad([0, -95, 130, 55, 90, 0])
        q = np.deg2rad([70, -90, 120, -60, -145, 100])
        t = rp.best_home(home, q, lim)
        self.assertLess(float(np.max(np.abs(t - q))), math.radians(200))


    def test_fit_footprint_narrow_front_face_no_90deg_flip(self):
        # 65x105 mm 워셔액 앞면(65 mm)만 보일 때 105 mm 긴 변과 90° 뒤집히지 않아야 한다
        L, W = 0.105, 0.065
        gt_c = np.array([13.48, -8.86])
        cam = np.array([12.3, -5.9])
        rng = np.random.default_rng(1)
        xs = np.linspace(-W / 2, W / 2, 50)
        pts = np.column_stack([gt_c[0] + xs, np.full_like(xs, gt_c[1] + L / 2)]) + rng.normal(0, 0.002, (50, 2))
        fit = rp.fit_footprint(pts, cam, (L, W))
        ang_err = abs(((math.degrees(fit['yaw_long']) - 90.0 + 90.0) % 180.0) - 90.0)
        self.assertLess(ang_err, 5.0)
        self.assertLess(float(np.linalg.norm(fit['center'] - gt_c)), 0.012)


if __name__ == '__main__':
    unittest.main()

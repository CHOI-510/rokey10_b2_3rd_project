"""CPU-only regression checks for demo and launcher result handling."""
import json
import os
import shutil
from pathlib import Path
import subprocess
import sys
import tempfile
from contextlib import nullcontext
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

import coop_bumper_demo as demo


HERE = Path(__file__).resolve().parent


class ExecutionTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.result = self.root / 'result.json'
        self.env = os.environ.copy()
        self.env.pop('COOP_RUN_OUT', None)
        self.env.pop('COOP_RUN_ID', None)
        self.env.pop('EXPERIMENT_RUN_DIR', None)

    def check_result(self, process, code, verdict, reason=None):
        print(f'{self._testMethodName}: exit={process.returncode}', flush=True)
        if run_dir := os.environ.get('EXPERIMENT_RUN_DIR'):
            evidence = Path(run_dir) / 'artifacts' / self._testMethodName
            evidence.mkdir(parents=True, exist_ok=True)
            (evidence / 'process.stdout.log').write_text(process.stdout)
            (evidence / 'process.stderr.log').write_text(process.stderr)
            for name in ('result.json', 'stdout.log', 'stderr.log'):
                source = self.result.parent / name
                if source.is_file():
                    shutil.copyfile(source, evidence / name)
        self.assertEqual(process.returncode, code, process.stderr)
        result = json.loads(self.result.read_text())
        self.assertEqual(result['verdict'], verdict)
        if reason:
            self.assertIn(reason, result['reason'])
        return result

    def direct(self, *args, harness=None):
        command = [sys.executable]
        command += [str(HERE / 'coop_bumper_demo.py')] if harness is None else ['-c', harness]
        return subprocess.run(
            [*command, '--headless', '--out', str(self.root), *args],
            cwd=HERE, env=self.env, capture_output=True, text=True, check=False,
        )

    def mock_demo(self, body):
        return self.direct(harness=f"""
import sys
import coop_bumper_demo as demo

demo.initialize_simulation = lambda: None
def fail_close():
    raise RuntimeError('recorder close')

def run_demo(result, resources):
    {body}

demo.run_demo = run_demo
sys.exit(demo.main())
""")

    def test_pass(self):
        process = self.mock_demo("result.update(verdict='PASS', reason='ok')")
        self.check_result(process, 0, 'PASS')

    def test_fail(self):
        process = self.mock_demo("result.update(verdict='FAIL', reason='seg_recognition_failed')")
        self.check_result(process, 1, 'FAIL', 'seg_recognition_failed')

    def test_exception_after_pass(self):
        process = self.mock_demo("result.update(verdict='PASS'); raise RuntimeError('injected')")
        self.check_result(process, 1, 'FAIL', 'RuntimeError:injected')
        self.assertIn('Traceback', process.stderr)

    def test_shutdown_exception(self):
        process = self.mock_demo(
            "result.update(verdict='PASS'); "
            "resources.callback(fail_close)"
        )
        self.check_result(process, 1, 'FAIL', 'recorder close')

    def test_missing_weights(self):
        self.env.update(COBOT3_SEG13_WEIGHTS=str(self.root / 'missing.pt'), COBOT3_SEG13_PYTHON=sys.executable)
        process = self.direct('--pose-source', 'seg')
        self.check_result(process, 1, 'FAIL', 'seg13 weights not found')
        self.assertIn('Traceback', process.stderr)

    def test_bad_input_replaces_previous_pass(self):
        self.result.write_text('{"verdict":"PASS"}')
        process = self.direct('--pose-soruce', 'seg')
        self.check_result(process, 2, 'FAIL', 'argument_processing_exit')
        self.assertIn('unrecognized arguments', process.stderr)

    def test_nonfinite_input(self):
        process = self.direct('--station-yaw-deg', 'nan')
        self.check_result(process, 2, 'FAIL')
        self.assertIn('requires finite values', process.stderr)

    def test_final_approach_failure_stops_before_grasp(self):
        import numpy as np
        import yaml

        xy, xyz, q = np.zeros(2), np.zeros(3), np.zeros(6)
        robots = []
        for name in ('robot1_leader', 'robot2_follower'):
            robot = Mock()
            robot.name = name
            robots.append(robot)
            robot.finger_open_rad, robot.finger_close_rad = 0.0, 0.65
            robot.base_pose_xy_yaw.return_value = (xy, 0.0, xyz)
            robot.tcp_pose_world.return_value = (xyz, np.eye(3), None)
            robot.get_arm_q.return_value = q
            robot.get_finger_rad.return_value = robot.base_tilt_deg.return_value = 0.0
        scan_driver = Mock()
        scan_driver.compute.return_value = ([0, 0, 0, 0], True, 0.0, 0.0)
        final_driver = Mock()
        final_driver.compute.return_value = ([1, 1, 1, 1], False, 1.0, 0.0)
        audit = type('Audit', (), {
            '__init__': lambda self, *args: None,
            'summary': lambda self: {'contacts': [], 'unexpected': [], 'callback_errors': 0},
        })
        hardware = Mock(raise_arm_mount=Mock(return_value={}), apply_rubber_pads=Mock(return_value={}),
                        attach_rubber_caps=Mock(return_value={}), deinstance_link_visuals=Mock(return_value=0),
                        configure_mimic_joints=Mock(return_value=0))
        points = np.zeros((100, 3))
        obs = dict(rgb=None, mask_pred=None, detected_class='front_bumper', conf=0.9,
                   mask_iou=0.8, pred_pixels=100, gt_pixels=100, points_world=points)
        plan = Mock(side_effect=AssertionError('grasp planner must not run'))
        fallback = Mock(side_effect=AssertionError('fallback grasp planner must not run'))
        runtime = dict(
            np=np, yaml=yaml, _TRAVEL_Q=q, wrap_angle=lambda angle: angle,
            omni=Mock(), Usd=SimpleNamespace(EditContext=lambda *_: nullcontext()),
            UsdPhysics=Mock(), PhysxSchema=Mock(), World=Mock(return_value=Mock(get_physics_dt=lambda: 0.1)),
            robot_hardware=hardware, physics_collision=SimpleNamespace(CollisionAudit=audit, configure_physics=Mock()),
            prepare_dual_robot_stage=Mock(), build_dual_post_stand=Mock(), build_receiving_bumper_stand=Mock(),
            spawn_front_bumper=Mock(return_value={'rb_path': '/bumper', 'required_robots_customdata': 2}),
            configure_robot_drives=Mock(), CoopRobotHandle=Mock(side_effect=robots), SceneRecorder=Mock(),
            world_pose=lambda _: (xyz, [1, 0, 0, 0]), MecanumFormationDriver=Mock(side_effect=[scan_driver] * 2 + [final_driver] * 2),
            capture_wrist_rgbd_and_seg=Mock(return_value=obs), seg_bridge=Mock(), Image=Mock(),
            load_cad_bumper_vertices=Mock(return_value=points),
            register_cad_to_seg_points=Mock(return_value=(points, xyz, 0.0)),
            compute_adaptive_flank_goals=Mock(return_value=([1, 0, 0], [2, 0, 0])),
            compute_optimal_wing_grasp=plan, compute_optimal_dual_grasp=fallback,
            initialize_simulation=Mock(), make_gif=Mock(),
        )
        for robot in robots:
            robot.choose_unobstructed_obs_q.return_value = q
        self.result.write_text('{"verdict":"PASS"}')
        argv = ['coop_bumper_demo.py', '--headless', '--out', str(self.root), '--final-approach-seconds', '0.1']
        with patch.multiple(demo, create=True, **runtime), patch.object(sys, 'argv', argv), patch.object(demo.signal, 'signal'):
            code = demo.main()

        plan.assert_not_called()
        fallback.assert_not_called()
        self.assertEqual(code, 1)
        result = json.loads(self.result.read_text())
        self.assertEqual((result['verdict'], result['reason']), ('FAIL', 'final_approach_not_arrived'))
        self.assertTrue(result['approach']['arrived_scan'])
        self.assertFalse(result['approach']['arrived'])
        self.assertEqual(result['grasp_plan'], {})
        self.assertEqual(result['lift_metrics'], {})
        self.assertEqual(result['wheel_zero_targets_sent'], {robot.name: True for robot in robots})
        for robot in robots:
            self.assertEqual(robot.set_finger_rad.call_args_list, [call(0.0), call(0.0)])
            robot.set_wheel_rates.assert_any_call([1, 1, 1, 1])
            self.assertEqual(robot.set_wheel_rates.call_args, call([0, 0, 0, 0]))

    def test_both_wheel_stops_attempted(self):
        lead = Mock(name='leader')
        follow = Mock(name='follower')
        lead.name, follow.name = 'leader', 'follower'
        lead.set_wheel_rates.side_effect = RuntimeError('injected wheel write error')
        result = {'verdict': 'PASS', 'reason': 'ok'}
        with patch.object(demo.traceback, 'print_exc') as report_error:
            demo.stop_wheels(result, lead, follow)
        lead.set_wheel_rates.assert_called_once_with([0, 0, 0, 0])
        follow.set_wheel_rates.assert_called_once_with([0, 0, 0, 0])
        report_error.assert_called_once()
        self.assertEqual(result['verdict'], 'FAIL')
        self.assertEqual(result['wheel_zero_targets_sent'], {'leader': False, 'follower': True})

    def launcher(self, script):
        launcher = self.root / 'python.sh'
        launcher.write_text('#!/usr/bin/env bash\n' + script + '\n')
        launcher.chmod(0o755)
        self.result = self.root / 'artifacts' / 'result.json'
        self.env.update(EXPERIMENT_RUN_DIR=str(self.root), ISAAC=str(self.root))
        return subprocess.run(
            ['bash', str(HERE / 'run_case.sh')], env=self.env,
            capture_output=True, text=True, check=False,
        )

    def test_launcher_pass(self):
        process = self.launcher(
            """printf '{"verdict":"PASS","run_id":"%s"}' "$COOP_RUN_ID" > "$COOP_RUN_OUT/result.json" """
        )
        self.check_result(process, 0, 'PASS')

    def test_launcher_exit_code_and_stale_pass(self):
        self.result = self.root / 'artifacts' / 'result.json'
        self.result.parent.mkdir()
        self.result.write_text('{"verdict":"PASS","run_id":"old"}')
        process = self.launcher('test ! -e "$COOP_RUN_OUT/result.json" || exit 99; exit 37')
        result = self.check_result(process, 37, 'FAIL', 'launcher_exit:37')
        self.assertNotEqual(result['run_id'], 'old')
        self.assertEqual(result['launcher_exit_code'], 37)

    def test_launcher_preserves_demo_failure_reason(self):
        process = self.launcher(
            """printf '{"verdict":"FAIL","reason":"seg_recognition_failed","run_id":"%s"}' \
"$COOP_RUN_ID" > "$COOP_RUN_OUT/result.json"; exit 1"""
        )
        self.check_result(process, 1, 'FAIL', 'seg_recognition_failed')

    def test_launcher_zero_without_current_pass(self):
        process = self.launcher(
            """printf '{"verdict":"PASS","run_id":"old"}' > "$COOP_RUN_OUT/result.json" """
        )
        self.check_result(process, 1, 'FAIL', 'missing_current_pass')

    def test_repo_default_front_bumper_asset(self):
        repo_assets = demo.REPO_ROOT / 'facility/repair_equipment' / 'asset'
        self.assertTrue((repo_assets / 'Front_Bumper.usd').is_file())
        self.assertTrue((repo_assets / 'Sonata_Maintenance_V5.usda').is_file())
        with patch.dict(os.environ, {}, clear=True):
            self.assertEqual(Path(demo._default_assets_dir()), repo_assets)
        with patch.dict(os.environ, {'COBOT3_SEG13_ASSET': str(self.root)}, clear=True):   # 다른 폴더의 범퍼를 쓰지 않는다
            self.assertEqual(Path(demo._default_assets_dir()), repo_assets)

    def test_seg_bridge_default_weights_resolution(self):
        import seg_bridge
        repo_w = self.root / 'best.pt'
        repo_w.write_bytes(b'stub')
        self.assertEqual(seg_bridge.resolve_default_weights(env={}, repo_weights=repo_w), str(repo_w))
        custom_w = str(self.root / 'override.pt')
        self.assertEqual(
            seg_bridge.resolve_default_weights(env={'COBOT3_SEG13_WEIGHTS': custom_w}, repo_weights=repo_w),
            custom_w,
        )


if __name__ == '__main__':
    unittest.main()

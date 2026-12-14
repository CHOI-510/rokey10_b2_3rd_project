"""CPU-only regression checks for demo and launcher result handling."""
import json
import os
import shutil
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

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


if __name__ == '__main__':
    unittest.main()

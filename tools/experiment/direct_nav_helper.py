#!/usr/bin/env python3
"""시험 하네스 · 가짜 Detect/직결 주행 · 통합 합격 근거 아님.

관리자 GUI 단독 테스트용 무드리프트 PhysX 주행(/<rid>/move_to, /<rid>/amcl_pose) + FakeDetect 서버."""
import argparse
import signal
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from run_gpu_scenarios import _start_physx_direct_nav_and_fake_vision  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--robots', default='robot1,robot2')
    args = ap.parse_args()
    robot_ids = [r.strip() for r in args.robots.split(',') if r.strip()]
    rclpy_mod, node, ex = _start_physx_direct_nav_and_fake_vision(robot_ids)
    stop = False

    def _on_sig(_s, _f):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)
    print(f'[direct_nav_helper] 준비 완료: robots={robot_ids} (/<rid>/move_to · /<rid>/amcl_pose · /vision/detect)', flush=True)
    try:
        while not stop and rclpy_mod.ok():
            time.sleep(0.2)
    finally:
        rclpy_mod.try_shutdown()
        ex.shutdown(timeout_sec=2.0)
        node.destroy_node()


if __name__ == '__main__':
    main()

"""Keep the Jazzy Detect process outside Isaac's Python environment."""

from pathlib import Path
import json
import os
import signal
import subprocess
import tempfile
import time

import yaml


def capture(node, client, detect_type, item):
    import math
    import rclpy

    if not client.wait_for_service(timeout_sec=15.0):
        raise RuntimeError('Detect service unavailable')
    future = client.call_async(detect_type.Request(robot_id='robot1', item=item))
    rclpy.spin_until_future_complete(node, future, timeout_sec=100.0)
    if not future.done():
        raise RuntimeError('Detect timed out')
    response = future.result()
    if not response.success or response.pose.header.frame_id != 'robot1/base_link':
        raise RuntimeError('Detect failed or returned wrong frame')
    stamped = response.pose
    stamp_ns = stamped.header.stamp.sec * 10**9 + stamped.header.stamp.nanosec
    if stamp_ns <= 0:
        raise RuntimeError('Detect pose missing capture stamp')
    p, q = stamped.pose.position, stamped.pose.orientation
    values = [p.x, p.y, p.z, math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))]
    if not all(math.isfinite(v) for v in values):
        raise RuntimeError('Detect returned invalid pose')
    return values


def _stop(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=8.0)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=8.0)


def run(argv, plan, root):
    import rclpy
    from repair_common.names import DETECT, DETECT_WORKBENCH_TOOLBOX
    from repair_interfaces.srv import Detect

    groups = yaml.safe_load((root / 'repair_common/config/vision/models.yaml').read_text())['groups']
    for stage in yaml.safe_load(plan.read_text())['stages']:
        if stage['skill'] not in ('front_recognize', 'workbench_recognize'):
            continue
        group = next((group for group in groups.values() if stage['item'] in group['classes']), None)
        if group is None or not Path(os.getenv(group['env'], '')).is_file():
            print(f'MODEL MISSING: {stage["item"]}', flush=True)
            return 2
    rclpy.init()
    node = rclpy.create_node('repair_standalone_detect')
    client = node.create_client(Detect, DETECT)
    workbench = node.create_client(Detect, DETECT_WORKBENCH_TOOLBOX)
    vision = simulator = None
    try:
        with tempfile.TemporaryDirectory(prefix='repair-live-') as directory:
            path = Path(directory)
            vision = subprocess.Popen(['ros2', 'launch', 'repair_bringup', 'pc_c.launch.py', 'device:=cpu'],
                                      start_new_session=True)
            simulator = subprocess.Popen([*argv, '--live-exchange', directory], start_new_session=True)
            request, result = path / 'request.json', path / 'result.json'
            while simulator.poll() is None:
                if vision.poll() is not None:
                    raise RuntimeError('Detect launcher exited')
                if request.exists():
                    data = json.loads(request.read_text())
                    request.unlink()
                    reply = {'id': data['id']}
                    try:
                        reply['pose_base'] = capture(node, workbench if data.get('workbench') else client, Detect, data['item'])
                    except RuntimeError as exc:
                        reply['error'] = str(exc)
                    temporary = result.with_suffix('.tmp')
                    temporary.write_text(json.dumps(reply))
                    temporary.replace(result)
                else:
                    time.sleep(0.05)
            return simulator.returncode
    finally:
        _stop(simulator)
        _stop(vision)
        node.destroy_node()
        rclpy.try_shutdown()

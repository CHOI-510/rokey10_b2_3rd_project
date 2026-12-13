"""Real robot_localization EKF + DriveGate: /clock reversal must trigger EKF reset.

Phases (each is a fresh DriveGate against a live process set):
  recover   real ekf_node serves ``reset``; the gate must request it, report the
            blocked reason while waiting, and stop reporting it after the ack.
  no_service no ``reset`` server; the gate must stay blocked (service unavailable).
  fail      a ``reset`` server that never answers; the gate must time out, stay blocked, retry.
Prints a JSON summary; exit 0 only if every phase passes.
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer
from ament_index_python.packages import get_package_prefix

from repair_navigation.drive_gate import DriveGate

EKF_NODE = os.path.join(get_package_prefix('robot_localization'), 'lib/robot_localization/ekf_node')


def stamp(sec):
    message = Clock()
    message.clock.sec, message.clock.nanosec = int(sec), int((sec % 1) * 1e9)
    return message


def run_phase(phase, ns, timeout):
    process = None
    if phase == 'recover':
        process = subprocess.Popen(
            [EKF_NODE, '--ros-args', '-r',
             f'__ns:=/{ns}', '-r', '__node:=ekf', '-p', 'use_sim_time:=true',
             '-p', 'two_d_mode:=true', '-p', 'frequency:=30.0',
             '-p', 'odom0:=wheel/odom', '-p', 'odom0_config:=[false,false,false,false,false,false,'
             'true,true,false,false,false,true,false,false,false]'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    node = Node('reset_probe', namespace=ns,
                parameter_overrides=[rclpy.parameter.Parameter(
                    'use_sim_time', rclpy.Parameter.Type.BOOL, True),
                    rclpy.parameter.Parameter(
                        'sensor_wheel_names', rclpy.Parameter.Type.STRING_ARRAY, ['w']),
                    rclpy.parameter.Parameter('ekf_reset_timeout_sec',
                                              rclpy.Parameter.Type.DOUBLE, timeout)])
    calls = SimpleNamespace(n=0)
    if phase == 'fail':
        def fail(_request, _response):
            calls.n += 1
            raise RuntimeError('injected reset failure')
        node.create_service(Empty, 'reset', fail)
    clock = node.create_publisher(Clock, '/clock', 10)
    mode = node.create_publisher(String, 'drive_mode', 10)
    gate = DriveGate(node, Buffer(), True)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    seen = []

    def pump(sec, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            clock.publish(stamp(sec))
            mode.publish(String(data='sensor:probe'))
            try:
                executor.spin_once(timeout_sec=0.05)
            except RuntimeError as error:   # injected server fault: no response is sent
                if 'injected' not in str(error):
                    raise
            with gate.lock:
                reason = gate._check()
            if reason and reason not in seen:
                seen.append(reason)
            sec += 0.05
        return sec

    sec = pump(10.0, 1.0)
    gate.begin()
    gate.end()
    seen.clear()
    sec = pump(1.0, 0.5)                # clock jumps 10 s -> 1 s
    pump(sec, timeout + 2.0 if phase != 'recover' else 3.0)
    with gate.lock:
        final = gate._check()
        needed = gate.reset_needed
    executor.shutdown()
    node.destroy_node()
    if process:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
    if phase == 'recover':
        ok = not needed and 'waiting for EKF reset' in seen and final != 'waiting for EKF reset'
    elif phase == 'no_service':
        ok = needed and final == 'EKF reset service unavailable'
    else:
        ok = needed and calls.n >= 2 and final in ('EKF reset timeout', 'waiting for EKF reset')
    return {'phase': phase, 'ok': ok, 'reasons_seen': seen, 'final_reason': final,
            'reset_still_needed': needed, 'reset_calls_served': calls.n}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=1.5)
    args = parser.parse_args()
    results = []
    for index, phase in enumerate(('recover', 'no_service', 'fail')):
        rclpy.init(args=[])
        try:
            results.append(run_phase(phase, f'robot{index + 1}', args.timeout))
        finally:
            rclpy.shutdown()
    print(json.dumps({'results': results, 'pass': all(r['ok'] for r in results)}, indent=2))
    return 0 if all(r['ok'] for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())

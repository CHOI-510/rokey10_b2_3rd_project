#!/usr/bin/env bash
set -eo pipefail
git diff --check
python3 -m pytest -q robotics/repair_navigation/test/test_drive_gate.py
timeout 25s python3 tools/experiment/check_drive_gate_bench.py robotics/repair_navigation/repair_navigation/drive_gate.py action
python3 - <<'PY'
import rclpy
from repair_navigation.move_to_server import MoveToServer

rclpy.init(args=['--ros-args', '-r', '__ns:=/robot1',
                 '-p', 'sensor_odom:=true', '-p', 'isolated_local_escape:=true',
                 '-p', 'isolated_escape_body_bounds:=[-0.52,-0.42,0.52,0.42]'])
node = None
try:
    node = MoveToServer()
    subscriptions = {s.topic_name for s in node.subscriptions}
    publishers = {p.topic_name for p in node.publishers}
    assert {'/robot1/cmd_vel_monitored', '/robot1/cmd_vel_escape_monitored',
            '/robot1/collision_monitor_state', '/robot1/scan'} <= subscriptions
    assert {'/robot1/cmd_vel', '/robot1/cmd_vel_escape'} <= publishers
    assert node._local_escape.gate is node._gate
    assert node._local_escape.nav is node.nav
    try:
        node._local_escape._require_monitor_connections()
    except RuntimeError as err:
        assert 'requires both collision monitors' in str(err)
    else:
        raise AssertionError('Missing monitors must block the opt-in approach')
    print('Live ROS node: escape topics and shared gate/Nav2 client verified; missing monitors rejected')
finally:
    if node is not None:
        node.destroy_node()
    rclpy.shutdown()
PY

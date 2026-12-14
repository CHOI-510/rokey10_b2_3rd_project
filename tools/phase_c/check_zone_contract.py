#!/usr/bin/env python3
"""Exercise pinned adapter handlers with an actual A01 zone snapshot and test doubles."""
import ast
import json
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock


def method(source, class_name, method_name, globals_):
    tree = ast.parse(source)
    cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == class_name)
    function = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == method_name)
    exec(compile(ast.Module(body=[function], type_ignores=[]), class_name, 'exec'), globals_)
    return globals_[method_name]


def main():
    rmf = sys.argv[1]
    root = Path(__file__).resolve().parents[2]
    io = SimpleNamespace(
        _zones=None, _zone_msg=SimpleNamespace, _zone_pub=Mock(),
        _reservations=SimpleNamespace(zone_snapshot=lambda: {'forklift_area': 'forklift'}),
    )
    source = (root / 'repair_control/repair_control/rmf_backend.py').read_text()
    method(source, 'RmfIo', '_publish_zones', {'json': json, 'time': time})(io)
    snapshot = io._zone_pub.publish.call_args.args[0]

    for rev, accepts in [('f04d7ec', True), ('b5cb25b', False)]:
        source = subprocess.check_output(
            ['git', '-C', rmf, 'show', f'{rev}:repair_rmf/adapter.py'], text=True)
        logger = Mock()
        adapter = SimpleNamespace(
            zone_lanes=Mock(), lane_ack=Mock(), get_logger=lambda: logger)
        adapter.zone_lanes.apply.return_value = [0, 1]
        receive = method(source, 'FleetAdapter', 'on_zone_locks',
                         {'json': json, 'String': SimpleNamespace})
        receive(adapter, snapshot)
        if accepts:
            adapter.zone_lanes.apply.assert_called_once_with(['forklift_area'])
            ack = json.loads(adapter.lane_ack.publish.call_args.args[0].data)
            assert ack == {'seq': json.loads(snapshot.data)['seq'], 'closed': [0, 1]}
            print(f'{rev}: A01 zone snapshot accepted and acknowledged')
        else:
            adapter.zone_lanes.apply.assert_not_called()
            adapter.lane_ack.publish.assert_not_called()
            logger.error.assert_called_once()
            print(f'{rev}: A01 zone snapshot rejected; no lane change or acknowledgment')


if __name__ == '__main__':
    main()

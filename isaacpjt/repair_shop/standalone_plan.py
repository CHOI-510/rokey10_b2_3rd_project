"""Replay physical skill stages in the production simulator without ROS application nodes."""

from collections import deque
import json
import math
from pathlib import Path
import time

import yaml

OPERATIONS = frozenset({
    'retail_pick', 'retail_place', 'front_scan', 'toolbox_approach', 'grasp', 'tray_load', 'tray_retrieve', 'workbench_place', 'workbench_deposit',
    'home', 'stow', 'recovery', 'front_recognize', 'workbench_recognize', 'workbench_pick', 'precision_observe', 'precision_recognize', 'near_align', 'workbench_retrieve',
})


def read_plan(path, config, *, live=False):
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict) or set(data) - {'start_at', 'stages', 'fixture'} or 'start_at' not in data or not data.get('stages'):
        raise ValueError('plan requires start_at and at least one stage')
    if fixture := data.get('fixture'):
        if (not isinstance(fixture, dict) or set(fixture) != {'item', 'world_xyz_m', 'yaw_rad'}
                or fixture['item'] not in config['items']
                or not isinstance(fixture['world_xyz_m'], list) or len(fixture['world_xyz_m']) != 3
                or not all(type(x) in (int, float) and math.isfinite(x)
                           for x in (*fixture['world_xyz_m'], fixture['yaw_rad']))):
            raise ValueError('fixture requires a registered item and explicit world XYZ/yaw')
    observed = set()
    for stage in data['stages']:
        if not isinstance(stage, dict) or set(stage) - {'skill', 'item', 'preset', 'pose_base'}:
            raise ValueError('unknown standalone stage field')
        skill = stage.get('skill')
        if skill not in OPERATIONS:
            raise ValueError(f'unknown standalone skill: {skill}')
        if skill in ('front_recognize', 'workbench_recognize'):
            if not live or stage.get('item') not in config['items']:
                raise ValueError('live recognition requires --live and a registered item')
            if skill == 'workbench_recognize' and stage['item'] not in ('toolbox_A', 'toolbox_B'):
                raise ValueError('workbench_recognize requires a toolbox')
            observed.add(stage['item'])
        if skill in ('retail_pick', 'retail_place') and (live or data.get('fixture')):
            raise ValueError('retail replay requires the authored scene and a measured top pose')
        if skill == 'retail_pick' and stage.get('item') not in ('engine_oil', 'washer_fluid', 'bulb_box'):
            raise ValueError('retail replay supports engine oil and washer fluid')
        if skill in ('retail_pick', 'toolbox_approach', 'workbench_pick', 'grasp', 'precision_observe', 'precision_recognize', 'near_align', 'workbench_retrieve'):
            item = stage.get('item')
            if item not in config['items']:
                raise ValueError(f'unknown item: {item}')
            if skill == 'toolbox_approach' and (item not in ('toolbox_A', 'toolbox_B')
                                                or data['start_at'] != 'toolbox_scan'):
                raise ValueError('toolbox_approach requires a toolbox and start_at: toolbox_scan')
            pose = stage.get('pose_base')
            if live and pose is not None:
                raise ValueError('Live mode cannot use recorded pose_base')
            if live and item not in observed:
                raise ValueError('Live motion requires a preceding front_recognize for this item')
            if not live and (not isinstance(pose, list) or len(pose) != 4
                    or not all(type(x) in (int, float) and math.isfinite(x) for x in pose)):
                raise ValueError('grasp requires recorded pose_base [x, y, z, yaw] in m, rad')
        if skill in ('retail_place', 'workbench_place', 'workbench_deposit') and stage.get('preset') not in config['place_targets']:
            raise ValueError('workbench_place requires a registered preset')
    return data


class StandalonePlan:
    def __init__(self, stages, exchange=None):
        self.remaining = deque(enumerate(stages, 1))
        self.current = None
        self.exchange = Path(exchange) if exchange else None
        self.poses = {}
        self.request_id = None
        self.request_item = None
        self.deadline = time.monotonic() + 600.0

    def step(self, arm):
        if time.monotonic() >= self.deadline:
            arm.cancel()
            raise RuntimeError('standalone plan timed out')
        if self.current:
            name = self.current
            if name in ('front_recognize', 'workbench_recognize'):
                path = self.exchange / 'result.json'
                if not path.is_file():
                    return False
                reply = json.loads(path.read_text())
                path.unlink()
                ok = reply.get('id') == self.request_id and 'pose_base' in reply
                reason = reply.get('error', 'live_pose' if ok else 'result mismatch')
                if ok:
                    self.poses[self.request_item] = reply['pose_base']
            elif name == 'front_scan':
                camera = arm.toolbox_camera
                if camera.last_scan_result is None:
                    return False
                ok = camera.last_scan_result == 'done' and camera.last_scan_captured
                reason = 'rgbd_captured' if ok else 'capture_or_home_failed'
            else:
                outcome = arm.result()
                if outcome is None:
                    return False
                ok, reason = outcome
            print(f'[standalone] {name} {"PASS" if ok else "FAIL"} {reason}', flush=True)
            if not ok:
                raise RuntimeError(f'{name}: {reason}')
            self.current = None
        if not self.remaining:
            return True
        if arm.homing:
            return False

        index, stage = self.remaining.popleft()
        self.current = stage['skill']
        cid = f'local-{index}'
        if self.current in ('front_recognize', 'workbench_recognize'):
            self.request_id, self.request_item = cid, stage['item']
            temporary = self.exchange / 'request.tmp'
            temporary.write_text(json.dumps({'id': cid, 'item': self.request_item,
                                             'workbench': self.current == 'workbench_recognize'}))
            temporary.replace(self.exchange / 'request.json')
        elif self.current == 'front_scan':
            arm.toolbox_camera.request_local_scan(cid)
        else:
            argument = stage.get('item') or stage.get('preset', '')
            operation = {'workbench_retrieve': 'grasp', 'workbench_deposit': 'place', 'workbench_pick': 'pick'}.get(
                self.current, self.current)
            arm.start((cid, operation, argument, stage.get('pose_base') or self.poses.get(argument)))
        return False

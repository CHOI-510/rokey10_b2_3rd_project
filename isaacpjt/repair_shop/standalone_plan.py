"""Replay physical skill stages in the production simulator without ROS application nodes."""

from collections import deque
import math
from pathlib import Path
import time

import yaml

OPERATIONS = frozenset({
    'front_scan', 'grasp', 'tray_load', 'tray_retrieve', 'workbench_place',
    'home', 'stow', 'recovery',
})


def read_plan(path, config):
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict) or set(data) != {'start_at', 'stages'} or not data['stages']:
        raise ValueError('plan requires start_at and at least one stage')
    for stage in data['stages']:
        if not isinstance(stage, dict) or set(stage) - {'skill', 'item', 'preset', 'pose_base'}:
            raise ValueError('unknown standalone stage field')
        skill = stage.get('skill')
        if skill not in OPERATIONS:
            raise ValueError(f'unknown standalone skill: {skill}')
        if skill == 'grasp':
            item = stage.get('item')
            if item not in config['items']:
                raise ValueError(f'unknown item: {item}')
            pose = stage.get('pose_base')
            if (not isinstance(pose, list) or len(pose) != 4
                    or not all(type(x) in (int, float) and math.isfinite(x) for x in pose)):
                raise ValueError('grasp requires recorded pose_base [x, y, z, yaw] in m, rad')
        if skill == 'workbench_place' and stage.get('preset') not in config['place_targets']:
            raise ValueError('workbench_place requires a registered preset')
    return data


class StandalonePlan:
    def __init__(self, stages):
        self.remaining = deque(enumerate(stages, 1))
        self.current = None
        self.deadline = time.monotonic() + 600.0

    def step(self, arm):
        if time.monotonic() >= self.deadline:
            arm.cancel()
            raise RuntimeError('standalone plan timed out')
        if self.current:
            name = self.current
            if name == 'front_scan':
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
        if self.current == 'front_scan':
            arm.toolbox_camera.request_local_scan(cid)
        else:
            argument = stage.get('item') or stage.get('preset', '')
            arm.start((cid, self.current, argument, stage.get('pose_base')))
        return False

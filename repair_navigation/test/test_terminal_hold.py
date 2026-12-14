"""Replay the third Isaac return at the terminal alignment polling cadence."""
import bisect
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from repair_navigation import terminal_alignment as alignment


def settle(monkeypatch, sample):
    now = 0.0
    server = alignment.TerminalAlignment.__new__(alignment.TerminalAlignment)

    def read():
        stamp, odom_sample, point = sample(now)
        server.odom = (*odom_sample, point or (-15.5, -7.7, 1.570796))
        return SimpleNamespace(nanoseconds=stamp)

    def pose():
        p = sample(now)[2]
        if p is None:
            raise RuntimeError("Terminal pose TF is stale")
        return p

    def sleep(seconds):
        nonlocal now
        now += seconds

    server.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=read),
                                  get_logger=lambda: SimpleNamespace(info=lambda _: None))
    server.estimated_pose = pose
    server.terminal_timeout_sim = 0
    server.publisher = SimpleNamespace(publish=lambda _: None)
    monkeypatch.setattr(alignment, 'time', SimpleNamespace(monotonic=lambda: now, sleep=sleep))
    monkeypatch.setattr(alignment.rclpy, 'ok', lambda: True)
    target = SimpleNamespace(position=SimpleNamespace(x=-15.5, y=-7.7),
                             orientation=SimpleNamespace(x=0, y=0, z=math.sin(1.570796 / 2),
                                                         w=math.cos(1.570796 / 2)))
    server.settle(SimpleNamespace(is_cancel_requested=False), target)
    return now


def odom(now, stamp, speed, turn):
    twist = SimpleNamespace(linear=SimpleNamespace(x=speed, y=0), angular=SimpleNamespace(z=turn))
    return now, stamp, twist


def test_replayed_return_fails_continuous_stop(monkeypatch):
    root = Path(os.environ.get('L1_RUNTIME', '~/repair_rmf_ws/runtime')).expanduser()
    start = 1797138724.764
    source = root / 'l1-judge/l1-20261213-140809/timeline.jsonl'
    if not source.is_file():
        pytest.skip("Original Isaac timeline is required for this replay")
    rows = [json.loads(line) for line in source.read_text().splitlines()]
    poses = [r for r in rows if r['k'] == 'map_pose']
    velocities = [r for r in rows if r['k'] == 'odom']
    pose_times = [r['t'] for r in poses]
    odom_times = [r['t'] for r in velocities]

    def sample(now):
        t = start + now
        i = bisect.bisect_right(pose_times, t) - 1
        j = bisect.bisect_right(odom_times, t) - 1
        latest, following = poses[i:i + 2]
        ratio = (t - latest['t']) / (following['t'] - latest['t'])
        sim = latest['d']['sim_clock'] + ratio * (following['d']['sim_clock'] - latest['d']['sim_clock'])
        stamp = round(sim * 1e9)
        speed, turn = velocities[j]['d'][:2]
        # The recorder kept velocity and receive time, no header stamp.
        return stamp, odom(velocities[j]['t'] - start, stamp, speed, turn), latest['d']['pose']

    with pytest.raises(RuntimeError, match=r'Terminal pose timed out: .*angular stop blocks=[1-9]'):
        settle(monkeypatch, sample)


def test_brief_stale_tf_restarts_hold(monkeypatch):
    def sample(now):
        stamp = round(now * 1e9)
        pose = None if .7 <= now < .8 else (-15.5, -7.7, 1.570796)
        return stamp, odom(now, stamp, 0, 0), pose

    assert 1.8 <= settle(monkeypatch, sample) < 1.9

import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent))
from archive import Recorder, lock_domain
from judge import correlate, evaluate, minimum_distance, read, reservations, simultaneous_motion


def row(kind, t, source='test', **data):
    return dict(kind=kind, at_ns=t, data=data, source=source)


def pose(robot, t, x, y=0, **fields):
    return row('pose', t, 'tf_odom', **dict(dict(robot=robot, valid=True, frame='map', xy=[x, y],
                                                 yaw=0, linear=0, angular=0, move_to=True, tf_ns=t, odom_ns=t),
                                            **fields))


def test_continuous_minimum_between_observations():
    a = [pose('a', 0, -1), pose('a', 10, 1)]
    b = [pose('b', 0, 1), pose('b', 10, -1)]
    assert minimum_distance(a, b, 0, 10, 10) == (0, 5, 10)
    assert minimum_distance(a, b, 0, 10, 9) == (None, None, 0)
    a.insert(1, pose('a', 5, 0, valid=False))
    assert minimum_distance(a, b, 0, 10, 10) == (None, None, 0)


def test_simultaneous_motion_counts_only_contiguous_fresh_speed_samples():
    a = [pose('a', t, t, linear=0.1) for t in (0, 10, 20)]
    b = [pose('b', t, -t, angular=0.2) for t in (5, 15, 25)]
    assert simultaneous_motion(a, b, 0, 20, 10) == (15, 15)
    b[2]['data'].pop('angular')
    assert simultaneous_motion(a, b, 0, 20, 10) == (10, 10)
    assert simultaneous_motion(a, b, 0, 20, 9) == (None, 0)


def test_scope_lock_dedup_and_manifest(tmp_path, monkeypatch):
    monkeypatch.setenv('L2_LOCK_DIR', str(tmp_path))
    with lock_domain():
        with pytest.raises(ValueError, match='already has a recorder'):
            lock_domain()
    with lock_domain(), Recorder(tmp_path / 'new', 'test', {}) as rec:
        rec.add('traffic', 11, source='rmf', type='NegotiationNotice', conflict_version=1)
        rec.add('traffic', 12, source='rmf', conflict_version=1, type='NegotiationNotice')
        rec.add('adapter', 13, source='adapter', event='ACTION_RESULT')
        rec.add('adapter', 13, source='adapter', event='ACTION_RESULT')
        rec.add('adapter', 14, source='adapter', event='ACTION_RESULT')
    directory = tmp_path / 'new'
    manifest, rows = read(directory)
    assert [r['at_ns'] for r in rows] == [11, 13, 14]
    with pytest.raises(FileExistsError), Recorder(directory, 'test', {}):
        pass
    with (directory / 'events.jsonl').open('a') as stream:
        stream.write(json.dumps(rows[-1] | dict(run_id='old', seq=3)) + '\n')
    with pytest.raises(ValueError, match='identity'):
        read(directory)


def test_correlation_never_guesses_overlapping_uuid():
    a, b = 'a' * 32, 'b' * 32
    data = dict(robot='robot1', booking='book')
    accepts = [row('adapter', 1 + i, **data, event='GOAL_ACCEPTED', detail='uuid=' + uuid)
               for i, uuid in enumerate((a, b))]
    ambiguous = row('adapter', 3, **data, event='ACTION_RESULT', detail='status=5 success=False')
    actions, errors = correlate(accepts + [ambiguous])
    assert errors and all('status' not in action for action in actions.values())
    exact = row('adapter', 3, **data, event='ACTION_RESULT', detail=f'uuid={b} status=5 success=False')
    native = row('action_status', 4, robot='robot1', action='/robot1/move_to', uuid=a, status=5)
    actions, errors = correlate(accepts + [exact, native])
    assert not errors and actions[a]['terminal_source'] == 'action_uuid'
    assert actions[b]['terminal_source'] == 'adapter_uuid'


@pytest.mark.parametrize('release,expected', [(5, 'FAIL'), (9, 'FAIL'), (11, 'PASS'), (None, 'UNVERIFIED')])
def test_cancel_reservation_order(release, expected):
    identity = dict(booking='book', robot='robot1', uuid='a'*32)
    poses = {'robot1': [pose('robot1', t, 1) for t in range(6, 15)]}
    action = dict(identity, accepted_ns=1, terminal_ns=6, status=5, task_terminal_ns=6, task_status='canceled')
    rows = [row('cancel_request', 4, booking='book', request_id='cancel'),
            row('api_response', 5, request_id='cancel', success=True)]
    rows.extend(row('controller', t, **identity, reservation='destination', held=release is None or t < release)
                for t in range(3, 12))
    config = dict(gap_ns=2, still_ns=4, reservations=['destination'])
    result, = reservations(sorted(rows, key=lambda r: r['at_ns']), {'a'*32: action}, poses, config)
    assert result['status'] == expected


def test_preflight_independent_and_stale_sensor():
    now = 3_000_000_000
    rows = []
    for i in (1, 2):
        robot = f'robot{i}'
        rows.append(row('participant', 10, fleet='repair', robot=robot, participant=i))
        rows.extend(pose(robot, t, i * 4) for t in (now - 220_000_000, now - 120_000_000))
        rows.extend(row('fleet', now - delay, robot=robot, map='L1', status='idle', xy=[i*4, 0],
                        stamp=stamp, commission={'direct_tasks': True})
                    for delay, stamp in ((1_100_000_000, 1), (100_000_000, 2)))
    rows.append(pose('robot2', now, 8, valid=False, reason='odom_stale'))
    config = dict(robots={'robot1': .67, 'robot2': .67}, fleet='repair', level='L1', clearance_m=.1,
                  gap_ns=250_000_000, still_ns=1_000_000_000, yield_ns=300_000_000,
                  require=[], reservations=[])
    manifest = dict(config=config, mode='live', run_id='test')
    result = evaluate(manifest, sorted(rows, key=lambda r: r['at_ns']))
    assert result['robots']['robot1']['status'] == 'PASS'
    assert result['robots']['robot2']['status'] == 'UNVERIFIED'
    assert result['verdict'] == 'UNVERIFIED'


@pytest.mark.parametrize('distance,verdict', [(4.0, 'PASS'), (1.0, 'FAIL')])
def test_combined_verdict_for_synchronized_pair(distance, verdict):
    start = 3_000_000_000
    rows = []
    for index, (robot, x) in enumerate((('robot1', 0.0), ('robot2', distance))):
        booking, uuid = f'booking-{index}', f'{index}' * 32
        rows.append(row('participant', 1, fleet='repair', robot=robot, participant=index))
        rows.extend(pose(robot, stamp, x) for stamp in range(start - 300_000_000, start + 600_000_000, 50_000_000))
        rows.extend(row('fleet', start - t, robot=robot, map='L1', status='idle', xy=[x, 0],
                        stamp=stamp, commission={'direct_tasks': True})
                    for t, stamp in ((1_200_000_000, 1), (200_000_000, 2)))
        rows.append(row('adapter', start, robot=robot, booking=booking, event='GOAL_ACCEPTED',
                        detail=f'uuid={uuid}'))
        rows.append(row('adapter', start + 400_000_000, robot=robot, booking=booking,
                        event='ACTION_RESULT', detail=f'uuid={uuid} status=4 success=True'))
        rows.append(row('task', start + 500_000_000, robot=robot, booking=booking, status='completed'))
    rows.append(row('capture_complete', start + 600_000_000))
    config = dict(robots={'robot1': .67, 'robot2': .67}, fleet='repair', level='L1', clearance_m=.1,
                  gap_ns=250_000_000, still_ns=1_000_000_000, yield_ns=300_000_000, require=[], reservations=[])
    result = evaluate(dict(config=config, mode='live', run_id='test'),
                      sorted(rows, key=lambda r: r['at_ns']))
    assert result['verdict'] == verdict
    assert result['pairs']['robot1/robot2']['coverage'] == 1


def test_first_booking_cuts_before_matching_working_sample():
    from judge import preflight_results
    robot = 'robot1'
    base = 4_000_000_000
    config = dict(level='L1', gap_ns=250_000_000)
    ready = [
        dict(kind='pose', source='tf_odom', at_ns=base+t,
             data=dict(robot=robot, valid=True, move_to=True, xy=[0, 0], tf_ns=t, odom_ns=t))
        for t in (-100_000_000, -50_000_000, 50_000_000)
    ]
    fleet = [
        row('fleet', base+t, robot=robot, map='L1', xy=[0, 0], stamp=stamp,
            status=status, task_id=booking, commission={'direct_tasks': True})
        for stamp, (t, status, booking) in enumerate([
            (-1_000_000_000, 'idle', ''), (-150_000_000, 'idle', ''),
            (20_000_000, 'working', 'booking')])
    ]
    actions = {'uuid': dict(robot=robot, booking='booking', accepted_ns=base+100_000_000)}
    result = preflight_results(fleet, {robot: ready}, {robot: 7}, config, actions)
    assert result[robot]['status'] == 'PASS'
    fleet[-1]['data']['task_id'] = 'different-booking'
    assert preflight_results(fleet, {robot: ready}, {robot: 7}, config, actions)[robot]['status'] == 'UNVERIFIED'


def test_command_fence_checks_robot_schedule_revision_and_uuid():
    from judge import authority
    goal = '0' * 32
    action = dict(robot='robot1', booking='b', plan=(42, 2), uuid=goal, accepted_ns=20)
    grant = dict(robot='robot1', booking='b', goal_uuid=goal, kind='authorize',
                 command_sequence=1, set_revision=2, plan=42, participant=7, schedule_id='s', session='a')
    rows = [row('schedule_identity', 1, uuid='s'), row('l2_command', 10, command=grant)]
    assert authority(rows, {goal: action}, {'robot1': 7})[0] == 'PASS'
    assert action['segment_id'] == 1 and action['plan_revision'] == 2
    grant['set_revision'] = 1
    assert authority(rows, {goal: action}, {'robot1': 7})[0] == 'FAIL'

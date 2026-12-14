"""Evaluate a scoped, immutable L2 recording."""
from collections import Counter, defaultdict
from itertools import combinations
import json
import math
import re

from archive import SCHEMA

TERMINAL = {'completed', 'failed', 'canceled', 'killed'}


def read(directory):
    with (directory / 'manifest.json').open() as stream:
        manifest = json.load(stream)
    if manifest['schema'] != SCHEMA:
        raise ValueError('unexpected manifest schema')
    rows = []
    with (directory / 'events.jsonl').open() as stream:
        for line in stream:
            row = json.loads(line)
            if (row['schema'], row['run_id'], row['seq']) != (SCHEMA, manifest['run_id'], len(rows)):
                raise ValueError('trace identity or sequence mismatch')
            rows.append(row)
    return manifest, sorted(rows, key=lambda row: (row['at_ns'], row['seq']))


def overlapping_pose_segments(first, second, start, end, gap):
    i = j = 0

    while i + 1 < len(first) and j + 1 < len(second):
        a, b = first[i:i + 2]
        c, d = second[j:j + 2]
        left = max(a['at_ns'], c['at_ns'], start)
        right = min(b['at_ns'], d['at_ns'], end)
        if (left < right
                and all(row['data'].get('valid') and row['data'].get('frame') == 'map'
                        for row in (a, b, c, d))
                and max(b['at_ns'] - a['at_ns'], d['at_ns'] - c['at_ns']) <= gap):
            yield a, b, c, d, left, right
        if b['at_ns'] <= d['at_ns']:
            i += 1
        else:
            j += 1

def minimum_distance(first, second, start, end, gap):
    """Minimize relative linear motion on each overlapping segment."""
    minimum, minimum_at, covered = None, None, 0

    def xy(a, b, t):
        ratio = (t - a['at_ns']) / (b['at_ns'] - a['at_ns'])
        return [x + ratio * (y - x) for x, y in zip(a['data']['xy'], b['data']['xy'])]

    for a, b, c, d, left, right in overlapping_pose_segments(first, second, start, end, gap):
        pos = [x - y for x, y in zip(xy(a, b, left), xy(c, d, left))]
        delta = [x - y - p for x, y, p in zip(xy(a, b, right), xy(c, d, right), pos)]
        squared = sum(x*x for x in delta)
        ratio = max(0., min(1., -sum(x*y for x, y in zip(pos, delta)) / squared)) if squared else 0.
        distance = math.hypot(*(x + ratio*y for x, y in zip(pos, delta)))
        if minimum is None or distance < minimum:
            minimum, minimum_at = distance, left + round(ratio * (right - left))
        covered += right - left
    return minimum, minimum_at, covered


def simultaneous_motion(first, second, start, end, gap):
    """Observed wall-time lower estimate, with no interpolation across missing speed samples."""
    moving_ns, observed_ns = 0, 0
    for a, b, c, d, left, right in overlapping_pose_segments(first, second, start, end, gap):
        data = [row['data'] for row in (a, b, c, d)]
        if all(type(sample.get(key)) in (int, float) and math.isfinite(sample[key])
               for sample in data for key in ('linear', 'angular')):
            observed_ns += right - left
            if all(sample['linear'] > .03 or sample['angular'] > .06 for sample in data):
                moving_ns += right - left
    return (moving_ns if observed_ns else None), observed_ns


def correlate(rows):
    actions, active, plans, errors = {}, defaultdict(set), {}, []
    status = {}
    tasks = {}
    action_logs = [r for r in rows if r['kind'] == 'adapter']
    for row in rows:
        d, t = row['data'], row['at_ns']
        if row['kind'] == 'action_status' and d['status'] in (4, 5, 6):
            key = (d['robot'], d['uuid'], d['action'])
            old = status.setdefault(key, (t, d['status']))
            if old[1] != d['status']:
                errors.append(f'contradictory action status {key}')
        if row['kind'] in ('task', 'historical_task') and d['status'] in TERMINAL:
            old = tasks.setdefault(d['booking'], (t, d['status'], d.get('robot')))
            if old[1] != d['status']:
                errors.append(f'contradictory terminal task {d["booking"]}')
    owners = {}
    for row in action_logs:
        d, t = row['data'], row['at_ns']
        robot, booking, detail = d['robot'], d['booking'], d['detail']
        key = (robot, booking)
        if owners.setdefault(booking, robot) != robot:
            errors.append(f'booking assigned to several robots {booking}')
        if d['event'] == 'APPROVED_MOVE':
            if match := re.match(r'plan=(\d+) set=(\d+)', detail):
                plans[key] = tuple(map(int, match.groups()))
        elif d['event'] == 'GOAL_ACCEPTED':
            match = re.search(r'uuid=([0-9a-f]{32})(?:\s|$)', detail)
            if not match:
                errors.append(f'invalid acceptance {key}')
                continue
            goal = match[1]
            if goal in actions:
                errors.append(f'UUID reused {goal}')
                continue
            actions[goal] = dict(robot=robot, booking=booking, uuid=goal,
                                 action=f'/{robot}/move_to', accepted_ns=t, plan=plans.get(key))
            active[key].add(goal)
        elif d['event'] == 'ACTION_RESULT':
            match = re.search(r'status=([456]) success=(True|False)', detail)
            explicit = re.search(r'uuid=([0-9a-f]{32})(?:\s|$)', detail)
            candidates = active[key] & {explicit[1]} if explicit else active[key]
            if len(candidates) != 1 or not match:
                errors.append(f'uncorrelated terminal Action {key}')
                continue
            goal = next(iter(candidates))
            active[key].remove(goal)
            actions[goal].update(terminal_ns=t, status=int(match[1]), success=match[2] == 'True',
                                 terminal_source='adapter_uuid' if explicit else 'unique_inflight_adapter')
    for goal, action in actions.items():
        native = status.get((action['robot'], goal, action['action']))
        if native and native[0] >= action['accepted_ns']:
            if action.get('status', native[1]) != native[1]:
                errors.append(f'adapter and native status differ {goal}')
            if 'terminal_ns' not in action:
                action.update(terminal_ns=native[0], status=native[1], terminal_source='action_uuid')
        task = tasks.get(action['booking'])
        if task and task[2] not in (None, action['robot']):
            errors.append(f'task robot differs from action robot {goal}')
        if task and task[0] >= action['accepted_ns']:
            action.update(task_terminal_ns=task[0], task_status=task[1])
    return actions, errors


def negotiations(rows, participants):
    events = [r['data'] for r in rows if r['kind'] == 'traffic']
    plans = {(d['data']['participant'], d['data']['itinerary_version'], d['data']['plan'])
             for d in events if d['type'] == 'ItinerarySet'}
    rounds = defaultdict(list)
    for d in events:
        if 'conflict_version' in d:
            rounds[d['conflict_version']].append(d)
    agreements = []
    for version, events in rounds.items():
        involved = {pid for d in events if d['type'] == 'NegotiationNotice' for pid in d['participants']}
        tables = [d['table'] for d in events if d['type'] == 'NegotiationConclusion' and d['resolved']]
        acks = {(a['participant'], a['itinerary_version']) for d in events if d['type'] == 'NegotiationAck'
                for a in d['acknowledgments'] if a['updating']}
        # A proposal plan and the plan later installed can have different IDs.
        revisions = sorted(p for p in plans if p[:2] in acks and p[0] in involved)
        if (len(involved & participants) >= 2 and tables and involved <= {p[0] for p in revisions}):
            agreements.append(dict(conflict_version=version, participants=sorted(involved),
                                   selected_tables=tables, revisions=revisions))
    return agreements


def reservations(rows, actions, poses, config):
    """Require independent controller snapshots through fresh stationary confirmation."""
    checks = []
    controls = [r for r in rows if r['kind'] == 'controller']
    responses = {r['data']['request_id']: r for r in rows if r['kind'] == 'api_response'}
    for request in (r for r in rows if r['kind'] == 'cancel_request'):
        d, start = request['data'], request['at_ns']
        booking = d['booking']
        candidates = [a for a in actions.values() if a['booking'] == booking and a['accepted_ns'] <= start
                      and a.get('terminal_ns', start) >= start]
        result = dict(booking=booking, request_id=d['request_id'], status='UNVERIFIED')
        checks.append(result)
        if len(candidates) != 1:
            continue
        action = candidates[0]
        robot, uuid = action['robot'], action['uuid']
        result.update(robot=robot, uuid=uuid)
        relevant = [r for r in controls if (r['data']['robot'], r['data']['booking'], r['data']['uuid'])
                    == (robot, booking, uuid)]
        result['reservations'] = []
        groups = group_reservations(relevant)
        for reservation in sorted(set(groups) | set(config['reservations'])):
            snapshots = groups[reservation]
            check = dict(reservation=reservation, status='UNVERIFIED')
            result['reservations'].append(check)
            held = [r for r in snapshots if r['data']['held']]
            released = next((r['at_ns'] for r in snapshots if not r['data']['held'] and r['at_ns'] >= start), None)
            # A premature release is a failure even if an acknowledgment is missing.
            terminal = action.get('terminal_ns')
            task_terminal = action.get('task_terminal_ns')
            ack = responses.get(d['request_id'])
            if ack and not ack['data']['success']:
                check.update(status='FAIL', reason='cancel API rejected')
                continue
            if action.get('status') not in (None, 5) or action.get('task_status') not in (None, 'canceled', 'killed'):
                check.update(status='FAIL', reason='unexpected terminal state')
                continue
            if released is not None and (terminal is None or task_terminal is None
                                         or released < max(terminal, task_terminal)):
                check.update(status='FAIL', reason='release before terminal confirmation')
                continue
            if released is not None and ack and ack['at_ns'] > released:
                check.update(status='FAIL', reason='release before cancel acknowledgment')
                continue
            if terminal is None or task_terminal is None or not ack or ack['at_ns'] < start:
                continue
            stopped = still_time(poses[robot], max(terminal, task_terminal), released, config)
            if released is not None and stopped is None:
                check.update(reason='stop before release unverified')
                later_stop = still_time(poses[robot], max(terminal, task_terminal), None, config)
                if later_stop is not None and later_stop > released:
                    check.update(status='FAIL', reason='release before stationary confirmation')
                continue
            if stopped is None or released is None:
                continue
            native = {}
            for event in rows:
                status = event['data']
                if (event['kind'] == 'action_status' and status['robot'] == robot
                        and event['at_ns'] <= released):
                    native[status['action'], status['uuid']] = status['status']
            if any(value in (1, 2, 3) for value in native.values()):
                check.update(status='FAIL', reason='Action active at reservation release')
                continue
            if any(a['robot'] == robot and start < a['accepted_ns'] <= released for a in actions.values()):
                check.update(status='FAIL', reason='follow-up goal before reservation release')
                continue
            bounds = [r['at_ns'] for r in held if start - config['gap_ns'] <= r['at_ns'] <= stopped]
            if (bounds and bounds[0] <= start and stopped - bounds[-1] <= config['gap_ns']
                    and all(b-a <= config['gap_ns'] for a, b in zip(bounds, bounds[1:]))
                    and start <= ack['at_ns'] <= released):
                check.update(status='PASS', stop_ns=stopped, release_ns=released, ack_ns=ack['at_ns'])
        statuses = {r['status'] for r in result.get('reservations', [])}
        result['status'] = ('FAIL' if 'FAIL' in statuses else 'PASS'
                            if statuses == {'PASS'} and config['reservations'] else 'UNVERIFIED')
    return checks


def group_reservations(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[row['data']['reservation']].append(row)
    return groups


def still_time(samples, start, end, config):
    first = previous = None
    for row in samples:
        t, data = row['at_ns'], row['data']
        if t < start or (end is not None and t >= end):
            continue
        if (not data['valid'] or data.get('linear', math.inf) > 0.02
                or data.get('angular', math.inf) > 0.05 or row['source'] != 'tf_odom'):
            first = previous = None
            continue
        if (first is None or t - previous > config['gap_ns']
                or math.dist(data['xy'], first['data']['xy']) > 0.02
                or abs(math.remainder(data['yaw'] - first['data']['yaw'], math.tau)) > 0.05):
            first = row
        previous = t
        if t - first['at_ns'] >= config['still_ns']:
            return t
    return None


def preflight_results(rows, poses, participants, config, actions):
    preflight = {}
    preflight_end = max((samples[-1]['at_ns'] for samples in poses.values() if samples), default=0) + 1
    for robot, samples in poses.items():
        first = min((a for a in actions.values() if a['robot'] == robot),
                    key=lambda a: a['accepted_ns'], default=None)
        cutoff = first['accepted_ns'] if first else preflight_end
        if first:
            # The booking may change Fleet to working before the first Action.
            # Cut at the first positively matched booking observation for this robot.
            booking = first['booking']
            cutoff = min([cutoff] + [
                r['at_ns'] for r in rows
                if r['data'].get('robot') == robot and (
                    (r['kind'] == 'task' and r['data'].get('booking') == booking
                     and r['data'].get('status') not in TERMINAL)
                    or (r['kind'] == 'fleet' and r['data'].get('task_id') == booking)
                    or (r['kind'] == 'direct_request' and r['data'].get('booking') == booking))])
        ready = [row for row in samples if cutoff - 2_000_000_000 <= row['at_ns'] < cutoff
                 and row['source'] == 'tf_odom' and row['data']['valid'] and row['data']['move_to']]
        fleets = [r for r in rows if r['kind'] == 'fleet' and r['data']['robot'] == robot
                  and cutoff - 3_500_000_000 <= r['at_ns'] < cutoff and r['data']['map'] == config['level']]
        latest = next((r for r in reversed(samples) if r['at_ns'] < cutoff), None)
        registered = participants.get(robot)
        fresh = False
        enrolled = False
        for one, two in zip(ready, ready[1:]):
            a, b = one['data'], two['data']
            if (two['at_ns'] - one['at_ns'] > config['gap_ns']
                    or b['tf_ns'] <= a['tf_ns'] or b['odom_ns'] <= a['odom_ns']):
                continue
            fresh = True
            enrolled |= any(a['data']['status'] == 'idle' and b['data']['status'] == 'idle'
                            and not a['data'].get('task_id') and not b['data'].get('task_id')
                            and 0 <= b['at_ns'] - a['at_ns'] <= 3_000_000_000
                            and abs(b['at_ns'] - two['at_ns']) <= 1_000_000_000
                            and b['data']['stamp'] > a['data']['stamp']
                            and b['data']['commission'].get('direct_tasks') is True
                            and math.dist(b['data']['xy'], two['data']['xy']) <= 0.05
                            for a, b in zip(fleets, fleets[1:]))
        fresh = bool(fresh and latest and latest['data']['valid']
                     and cutoff - latest['at_ns'] <= config['gap_ns'])
        enrolled = bool(enrolled and fleets and fleets[-1]['data']['status'] == 'idle'
                        and not fleets[-1]['data'].get('task_id')
                        and cutoff - fleets[-1]['at_ns'] <= 1_500_000_000)
        preflight[robot] = dict(participant=registered, cutoff_ns=cutoff,
                                first_booking=first['booking'] if first else None,
                                tf_odom_fresh=fresh, fleet_updates=enrolled,
                                status='PASS' if registered is not None and fresh and enrolled else 'UNVERIFIED')
    return preflight


def authority(rows, actions, participants):
    grants = {}
    errors = []
    revoked = {}
    schedules = [r for r in rows if r['kind'] == 'schedule_identity']
    for row in rows:
        if row['kind'] != 'l2_command':
            continue
        cmd = row['data']['command']
        uuid = cmd['goal_uuid']
        if cmd['kind'] == 'revoke':
            revoked[uuid] = row['at_ns']
            continue
        prior = grants.setdefault(uuid, row)
        if prior['data']['command'] != cmd:
            errors.append(f'authorization changed for {uuid}')
    correlated = []
    sequences = {}
    for a in sorted(actions.values(), key=lambda item: item['accepted_ns']):
        row = grants.get(a['uuid'])
        if not row:
            continue
        d = row['data']['command']
        key = (d['robot'], d['session'], d['schedule_id'])
        plan = (d['plan'], d['set_revision'])
        segment = d['command_sequence']
        prior = sequences.get(key, (0, -1))
        schedule = next((r['data']['uuid'] for r in reversed(schedules)
                         if r['at_ns'] <= a['accepted_ns']), None)
        if (d['robot'] != a['robot'] or d['booking'] != a['booking']
                or a['plan'] != plan or d['participant'] != participants.get(a['robot'])
                or segment <= prior[0] or plan[1] < prior[1]
                or (schedule is not None and schedule != d['schedule_id'])
                or revoked.get(a['uuid'], math.inf) < a['accepted_ns']):
            errors.append(f'wrong or retired authority for {a["uuid"]}')
        sequences[key] = (segment, plan[1])
        a.update(segment_id=segment, plan_revision=plan[1], schedule_id=d['schedule_id'])
        if schedule is not None:
            correlated.append(a['uuid'])
    return ('FAIL' if errors else 'PASS' if actions and len(correlated) == len(actions)
            else 'UNVERIFIED'), errors


def evaluate(manifest, rows):
    config = manifest['config']
    names = config['robots']
    actions, errors = correlate(rows)
    poses = {robot: [r for r in rows if r['kind'] == 'pose' and r['data']['robot'] == robot]
             for robot in names}
    participants = {}
    for row in (r for r in rows if r['kind'] == 'participant'):
        data = row['data']
        if data['fleet'] == config['fleet'] and data['robot'] in names:
            owner = participants.setdefault(data['robot'], data['participant'])
            if owner != data['participant']:
                errors.append(f'participant changed for {data["robot"]}')
    if len(set(participants.values())) != len(participants):
        errors.append('participant shared across robots')
    if any(r['kind'] == 'capture_error' for r in rows):
        errors.extend(r['data']['reason'] for r in rows if r['kind'] == 'capture_error')
    first_action = min((a['accepted_ns'] for a in actions.values()), default=math.inf)
    preflight = preflight_results(rows, poses, participants, config, actions)
    pair_results = {}
    matched = {(a['robot'], a['booking'], a['uuid']) for a in actions.values()}
    end = max([a.get('terminal_ns', a['accepted_ns']) for a in actions.values()] +
              [r['at_ns'] for r in rows if r['kind'] == 'controller' and not r['data']['held']
               and (r['data']['robot'], r['data']['booking'], r['data']['uuid']) in matched], default=0)
    for robot, samples in poses.items():
        preflight[robot]['capture_samples'] = len(samples)
        preflight[robot]['stale_reasons'] = dict(Counter(r['data']['reason'] for r in samples
                                                       if not r['data']['valid']))
        preflight[robot]['fleet_statuses'] = dict(Counter(r['data']['status'] for r in rows
                                                         if r['kind'] == 'fleet' and r['data']['robot'] == robot))
    for first, second in combinations(names, 2):
        threshold = names[first] + names[second] + config['clearance_m']
        minimum, at, covered = minimum_distance(poses[first], poses[second], first_action, end, config['gap_ns'])
        overlap, observed = simultaneous_motion(poses[first], poses[second], first_action, end, config['gap_ns'])
        ratio = covered / (end - first_action) if end > first_action else 0
        status = ('FAIL' if minimum is not None and minimum < threshold
                  else 'PASS' if ratio == 1 else 'UNVERIFIED')
        pair_results[f'{first}/{second}'] = dict(minimum_m=minimum, minimum_at_ns=at,
                                                threshold_m=threshold, margin_m=None if minimum is None else minimum - threshold,
                                                footprint_gap_m=None if minimum is None else minimum - names[first] - names[second],
                                                simultaneous_motion_wall_s=None if overlap is None else overlap / 1e9,
                                                speed_coverage=observed / (end - first_action) if end > first_action else 0,
                                                coverage=ratio, status=status)
    agreements = negotiations(rows, set(participants.values()))
    yields = [r['data'] | {'end_ns': r['at_ns']} for r in rows
              if r['kind'] == 'yield' and r['data']['robot'] in names]
    planned = {}
    for row in (r for r in rows if r['kind'] == 'diagnostic'):
        d, ns = row['data'], row['at_ns']
        match = re.match(r'RMF_PLANNED_(WAIT|RESUME) participant=(\d+) plan=(\d+)', d['message'])
        if not match or participants.get(d['robot']) != int(match[2]):
            continue
        key = (d['robot'], int(match[2]), int(match[3]))
        if match[1] == 'WAIT':
            planned[key] = ns
        elif key in planned:
            start = planned.pop(key)
            samples = [r for r in poses[d['robot']] if start <= r['at_ns'] <= ns]
            valid = (len(samples) >= 2 and all(r['data']['valid'] for r in samples)
                     and max(b-a for a, b in zip([start] + [r['at_ns'] for r in samples],
                                                 [r['at_ns'] for r in samples] + [ns])) <= config['gap_ns']
                     and all(math.dist(r['data']['xy'], samples[0]['data']['xy']) <= 0.02 for r in samples))
            yields.append(dict(robot=key[0], participant=key[1], plan=key[2], start_ns=start,
                               end_ns=ns, stationary_sampled=valid))
    revisions = {(pid, plan, rev) for a in agreements for pid, rev, plan in a['revisions']}
    for action in actions.values():
        approved = action['plan'] and (participants.get(action['robot']), *action['plan']) in revisions
        action['approval_basis'] = 'negotiation_confirmed' if approved else 'unverified'
    replacements = []
    for robot in names:
        moves = [a for a in actions.values() if a['robot'] == robot]
        for old, new in zip(moves, moves[1:]):
            if old.get('terminal_ns', math.inf) > new['accepted_ns']:
                errors.append(f'Action accepted before prior Action terminal {old["uuid"]}')
            if old['booking'] != new['booking'] or not new['plan'] or old['plan'] == new['plan']:
                continue
            resumed = any(r['kind'] == 'adapter' and r['data']['event'] == 'REPLAN_RESUME'
                          and r['data']['booking'] == old['booking'] and r['data']['robot'] == robot
                          and old.get('terminal_ns', math.inf) < r['at_ns'] < new['accepted_ns'] for r in rows)
            if old.get('status') == 5 and resumed and (participants.get(robot), *new['plan']) in revisions:
                replacements.append(dict(robot=robot, booking=old['booking'], old_uuid=old['uuid'],
                                         new_uuid=new['uuid'], plan=new['plan']))
    cancels = reservations(rows, actions, poses, config)
    authority_status, authority_errors = authority(rows, actions, participants)
    errors.extend(authority_errors)
    contacts = [r for r in rows if r['kind'] == 'physical_contact']
    for a in actions.values():
        samples = poses.get(a['robot'], [])
        start, end = a['accepted_ns'], a.get('terminal_ns')
        moving = [r['at_ns'] for r in samples if end and start <= r['at_ns'] <= end
                  and r['data'].get('valid') and (r['data'].get('linear', 0) > .03
                                                or r['data'].get('angular', 0) > .06)]
        a['motion_first_sample_ns'] = min(moving, default=None)
        a['motion_last_sample_ns'] = max(moving, default=None)
        if end:
            next_start = min((other['accepted_ns'] for other in actions.values()
                              if other['robot'] == a['robot'] and other['accepted_ns'] > end),
                             default=math.inf)
            a['stationary_confirmed_ns'] = still_time(samples, end, next_start, config)
    capture_end = max((r['at_ns'] for r in rows if r['kind'] == 'capture_complete'), default=0)
    progress_limit = config.get('progress_deadline_ns')
    completed = {r['data']['booking'] for r in rows if r['kind'] == 'task'
                 and r['data']['status'] in TERMINAL}
    dispatches = [r for r in rows if r['kind'] == 'direct_request']
    overdue = sorted({r['data']['booking'] for r in dispatches
                      if progress_limit and capture_end - r['at_ns'] >= progress_limit
                      and r['data']['booking'] not in completed})
    if overdue:
        errors.append(f'booking terminal deadline exceeded: {overdue}')

    # A positive contact is decisive. Coverage must come from a separate physical test.
    collision = any(r['data']['collision'] for r in contacts) if contacts else None
    action_pass = (set(names) == {a['robot'] for a in actions.values()}
                   and all((a.get('status') == 5 or (a.get('status') == 4 and a.get('success') is True))
                           and a.get('task_status') in ('completed', 'canceled', 'killed')
                           for a in actions.values()))
    gates = {
        'authority': authority_status,
        'progress': 'FAIL' if overdue else 'PASS' if dispatches and
        all(r['data']['booking'] in completed for r in dispatches) else 'UNVERIFIED',
        'physical_contact': 'FAIL' if collision else 'UNVERIFIED',
        'preflight': combine(r['status'] for r in preflight.values()),
        'separation': combine(r['status'] for r in pair_results.values()),
        'correlation': 'FAIL' if errors or any(a.get('status') == 6 or (a.get('status') == 4 and a.get('success') is False)
                                               for a in actions.values())
        else 'PASS' if action_pass else 'UNVERIFIED',
        'negotiation': 'PASS' if agreements else 'UNVERIFIED',
        'yield': 'PASS' if any(r.get('stationary_sampled') is True and r['end_ns'] - r['start_ns'] >= config['yield_ns']
                               and any((r['participant'], r['plan']) == (pid, plan)
                                       for pid, plan, _ in revisions) for r in yields) else 'UNVERIFIED',
        'replan': 'PASS' if replacements else 'UNVERIFIED',
        'cancel': combine(r['status'] for r in cancels),
        'capture_complete': 'PASS' if any(r['kind'] == 'capture_complete' for r in rows) else 'UNVERIFIED',
    }
    required = {'preflight', 'separation', 'correlation', 'capture_complete', *config['require']}
    verdict = combine([gates[name] for name in required] + [status for status in gates.values() if status == 'FAIL'])
    return dict(run_id=manifest['run_id'], evidence_mode=manifest['mode'], verdict=verdict, gates=gates,
                environment=config.get('environment', 'unspecified'), measured_collision=collision if collision else None,
                required=sorted(required), robots=preflight, pairs=pair_results, actions=list(actions.values()),
                errors=errors, agreements=agreements, yields=yields, replacements=replacements, cancels=cancels)


def combine(statuses):
    statuses = set(statuses)
    return 'FAIL' if 'FAIL' in statuses else 'PASS' if statuses == {'PASS'} else 'UNVERIFIED'

"""Single-writer evidence and a normalizer for the A02 ROS event contract."""
import fcntl
import hashlib
import json
import os
import re
import time
import uuid
from pathlib import Path

SCHEMA = 'repair_rmf.l2.v1'
TRAFFIC = {
    'negotiation_notice': 'NegotiationNotice', 'negotiation_proposal': 'NegotiationProposal',
    'negotiation_rejection': 'NegotiationRejection', 'negotiation_forfeit': 'NegotiationForfeit',
    'negotiation_ack': 'NegotiationAck', 'negotiation_conclusion': 'NegotiationConclusion',
    'itinerary_set': 'ItinerarySet', 'itinerary_delay': 'ItineraryDelay', 'itinerary_clear': 'ItineraryClear',
}
LOG = re.compile(r'\[(\d+)\.(\d{9})\] \[([^\]]+)\]: (.*)')
PARTICIPANT = re.compile(r'Registered participant \[(\d+)\] named \[([^\]]+)\] owned by \[([^\]]+)\]')
ADAPTER = re.compile(r'(?:^|\.)repair_rmf_bridge\.([\w-]+)$')
EVENT = re.compile(r'(GOAL_ACCEPTED|ACTION_RESULT|APPROVED_MOVE|REPLAN_RESUME) task=(\S+)(.*)')
UUID = re.compile(r'[0-9a-f]{32}')


class Recorder:
    def __init__(self, directory, mode, config):
        self.directory, self.mode, self.config = directory, mode, config
        self.run_id = uuid.uuid4().hex
        self.seen = set()
        self.stream_count = 0

    def __enter__(self):
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=False)
        with (self.directory / 'manifest.json').open('x') as stream:
            json.dump(dict(schema=SCHEMA, run_id=self.run_id, mode=self.mode, config=self.config), stream)
        self.stream = (self.directory / 'events.jsonl').open('x', buffering=1)
        return self

    def __exit__(self, *_):
        self.stream.close()

    def add(self, kind, at_ns=None, *, source, **data):
        at_ns = time.time_ns() if at_ns is None else at_ns
        key = json.dumps((kind, source, at_ns if kind == 'adapter' else None, data), sort_keys=True, allow_nan=False)
        # Snapshot, ROS status arrays and RMF retransmissions carry their own identity.
        # Separate timestamped observations can establish reservation/pose continuity.
        if kind in {'traffic', 'action_status', 'adapter', 'participant', 'task', 'cancel_request',
                    'api_response', 'controller', 'l2_command', 'schedule_identity', 'direct_request'}:
            if key in self.seen:
                return
            self.seen.add(key)
        row = dict(schema=SCHEMA, run_id=self.run_id, seq=self.stream_count, at_ns=at_ns,
                   kind=kind, source=source, data=data)
        self.stream.write(json.dumps(row, allow_nan=False) + '\n')
        self.stream_count += 1



def lock_domain():
    """The lock is shared by sessions using the same domain and lock directory."""
    root = Path(os.environ.get('L2_LOCK_DIR', f'/tmp/repair-rmf-l2-{os.getuid()}'))
    root.mkdir(mode=0o700, parents=True, exist_ok=True)
    fd = os.open(root / 'domain-164.lock', os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    stream = os.fdopen(fd, 'r+')
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        stream.close()
        raise ValueError('domain 164 already has a recorder on this lock directory') from None
    return stream


def adapter_log(rec, logger, message, ns):
    participant = PARTICIPANT.fullmatch(message)
    match = ADAPTER.search(logger)
    if participant and logger.startswith('rmf_traffic_schedule_node_'):
        pid, robot, fleet = participant.groups()
        rec.add('participant', ns, source='schedule', participant=int(pid), robot=robot, fleet=fleet)
    elif match:
        robot = match[1]
        event = EVENT.fullmatch(message)
        if event:
            kind, booking, detail = event.groups()
            rec.add('adapter', ns, source='adapter', robot=robot, event=kind,
                    booking=booking, detail=detail.strip())
        elif message.startswith(('RMF_PLANNED_WAIT', 'RMF_PLANNED_RESUME', 'POSE_STATUS',
                                 'TF_POSE', 'REGISTERED')):
            rec.add('diagnostic', ns, source='adapter', robot=robot, message=message)


def import_a02(rec, directory):
    files = {name: (directory / name).read_bytes()
             for name in ('observations.json', 'result.json', 'launch.log')}
    rec.add('provenance', source='a02_import', scenario=directory.name,
            sha256={name: hashlib.sha256(content).hexdigest() for name, content in files.items()})
    observations = json.loads(files['observations.json'])
    result = json.loads(files['result.json'])
    log_lines = files['launch.log'].decode().splitlines()
    logs = [m for line in log_lines if (m := LOG.search(line))]
    if not logs:
        raise ValueError('A02 launch log has no timestamped records')
    begin, end = min(int(m[1] + m[2]) for m in logs), max(int(m[1] + m[2]) for m in logs)
    # Bundle only a single A02 invocation. Reused booking names cannot join another run.
    if result.get('run_id', directory.name) != directory.name:
        raise ValueError('A02 result run_id differs from the selected directory')
    requested = result.get('requested_unix_s')
    anchor = round(requested * 10**9) if requested is not None else result.get('trigger', {}).get('wall_ns')
    if anchor is None or not begin <= anchor <= end:
        raise ValueError('A02 summary anchor outside launch interval')
    logged_goals = {(match[3].rsplit('.', 1)[-1], booking, uuid)
                    for match in logs if ADAPTER.search(match[3])
                    for booking, uuid in re.findall(r'^GOAL_ACCEPTED task=(\S+) uuid=([0-9a-f]{32})', match[4])}
    for result_row in result.get('robots', []):
        expected = {(result_row['robot'], result_row['task_id'], goal)
                    for goal in result_row['action_goal_uuids']}
        if not expected or not expected <= logged_goals:
            raise ValueError('A02 result does not match launch Action UUIDs')
    for match in logs:
        adapter_log(rec, match[3], match[4], int(match[1] + match[2]))
    for group in ('negotiation', 'itinerary'):
        for row in observations[group]:
            stamp = row['received_ns']
            if not begin <= stamp <= end:
                raise ValueError('A02 traffic record outside launch interval')
            rec.add('traffic', stamp, source='rmf', **{k: v for k, v in row.items() if k != 'received_ns'})
    for robot, samples in observations['pose'].items():
        for stamp, x, y in samples:
            if not begin <= stamp <= end:
                raise ValueError('A02 pose record outside launch interval')
            rec.add('pose', stamp, source='a02_amcl', robot=robot, valid=True, xy=[x, y], frame='map')
    rows = result.get('robots')
    if rows is None:
        bookings = {}
        for match in logs:
            adapter = ADAPTER.search(match[3])
            event = EVENT.fullmatch(match[4])
            if adapter and event and event[1] == 'GOAL_ACCEPTED':
                bookings.setdefault(adapter[1], set()).add(event[2])
        rows = [{'robot': robot, 'task_id': next(iter(bookings[robot])), 'terminal': status}
                for robot, status in result.get('robot_terminals', {}).items()
                if len(bookings.get(robot, ())) == 1]
    for row in rows:
        rec.add('historical_task', end, source='a02_result', robot=row['robot'],
                booking=row['task_id'], status=row['terminal'])
    for row in observations['rmf_traffic_waits']:
        if row.get('end_s') is not None:
            start, stop = round(row['start_s'] * 1e9), round(row['end_s'] * 1e9)
            if not begin <= start <= stop <= end:
                raise ValueError('A02 wait outside launch interval')
            rec.add('yield', stop, source='a02_adapter', robot=row['robot'], start_ns=start)
    rec.add('capture_complete', source='a02_import')

"""Passive ROS/WebSocket capture. Only the ROS thread writes evidence."""
import json
import math
import os
from pathlib import Path
from queue import Empty, Queue
import re
import socket
import sqlite3
from threading import Thread
import time

from archive import TRAFFIC, UUID, adapter_log
from judge import evaluate, read

WAIT = re.compile(r'\[([^/]+)/([^\]]+)\] (done )?waiting for traffic')


def live(rec, seconds, port):
    from contextlib import ExitStack

    import rclpy
    from action_msgs.msg import GoalStatusArray
    from rcl_interfaces.msg import Log
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from repair_interfaces.action import MoveTo
    from rmf_task_msgs.msg import ApiRequest, ApiResponse
    import rmf_traffic_msgs.msg as traffic
    from rosidl_runtime_py.convert import message_to_ordereddict
    from std_msgs.msg import String
    import uvicorn

    from repair_rmf.tf_pose import attach

    inbox = Queue()
    token = '/' + rec.run_id

    async def websocket(scope, receive, send):
        if scope['type'] != 'websocket':
            return
        await receive()
        if scope['path'] != token:
            await send({'type': 'websocket.close', 'code': 1008})
            return
        await send({'type': 'websocket.accept'})
        while True:
            message = await receive()
            if message['type'] == 'websocket.disconnect':
                return
            try:
                update = json.loads(message.get('text') or message['bytes'])
            except (ValueError, KeyError):
                inbox.put((time.time_ns(), None))
            else:
                inbox.put((time.time_ns(), update))

    config = rec.config
    waits = {}
    controller_samples = {}
    accepted = {}
    db_sample_id = 0
    db_path = config.get('control_db')

    def sample_control_db():
        nonlocal db_sample_id
        if not db_path or not accepted:
            return
        from contextlib import closing
        try:
            with closing(sqlite3.connect(Path(db_path).as_uri() + '?mode=ro', uri=True, timeout=.02)) as db:
                for (robot, booking, token) in accepted:
                    rows = db.execute(
                        'SELECT task_id, released_at FROM rmf_requests WHERE robot_id=? AND booking_id=?',
                        (robot, booking)).fetchall()
                    if len(rows) != 1:
                        continue
                    task_id, released = rows[0]
                    db_sample_id += 1
                    rec.add('controller', source='control_sqlite', robot=robot, booking=booking,
                            uuid=token, task_id=task_id, reservation='rmf_request',
                            held=released is None, sample_id=db_sample_id)
        except sqlite3.Error:
            # Missing or locked SQLite provides no release evidence.
            return
    qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    start_ns = time.time_ns()

    def stamp(msg):
        return msg.sec * 10**9 + msg.nanosec

    def logs(msg):
        ns = stamp(msg.stamp)
        if ns < start_ns:
            return
        adapter_log(rec, msg.name, msg.msg, ns)
        match = re.search(r'repair_rmf_bridge\.([\w-]+)$', msg.name)
        goal = re.fullmatch(r'GOAL_ACCEPTED task=(\S+) uuid=([0-9a-f]{32})', msg.msg)
        if match and goal and match[1] in config['robots']:
            accepted[match[1], goal[1], goal[2]] = True
        match = WAIT.match(msg.msg) if msg.name == 'repair_fleet_adapter' else None
        if not match or match[1] != config['fleet'] or match[2] not in config['robots']:
            return
        robot = match[2]
        if match[3] and robot in waits:
            rec.add('yield', ns, source='rmf_adapter', robot=robot, start_ns=waits.pop(robot))
        elif not match[3]:
            waits.setdefault(robot, ns)

    def controller(msg):
        try:
            data = json.loads(msg.data)
            if data.get('run_id') != rec.run_id:
                return
            if (data['robot'] not in config['robots'] or not UUID.fullmatch(data['uuid'])
                    or not data['booking'] or not data['reservation'] or type(data['held']) is not bool
                    or type(data['sample_id']) is not int or data['sample_id'] < 0):
                raise ValueError('invalid controller snapshot')
            key = (data['robot'], data['booking'], data['uuid'], data['reservation'])
            sample = (data['sample_id'], data['held'])
            previous = controller_samples.get(key)
            if previous and sample[0] <= previous[0]:
                if sample[0] == previous[0] and sample[1] != previous[1]:
                    raise ValueError('conflicting reservation snapshots')
                return
            controller_samples[key] = sample
            rec.add('controller', source='controller', robot=data['robot'], uuid=data['uuid'],
                    booking=data['booking'], reservation=data['reservation'], held=data['held'],
                    sample_id=data['sample_id'])
        except (ValueError, TypeError, KeyError):
            rec.add('capture_error', source='controller', reason='invalid snapshot')

    def api(msg, response):
        try:
            data = json.loads(msg.json_msg)
            if not isinstance(data, dict):
                raise ValueError('expected object')
            if response and type(data.get('success')) is bool:
                rec.add('api_response', source='task_api', request_id=msg.request_id, success=data['success'])
            elif not response and data.get('type') == 'robot_task_request' and data.get('fleet') == config['fleet']:
                rec.add('direct_request', source='task_api', robot=data['robot'], booking=msg.request_id)
            elif not response and data.get('type') == 'cancel_task_request':
                rec.add('cancel_request', source='task_api', request_id=msg.request_id, booking=data['task_id'])
        except (KeyError, ValueError, TypeError):
            rec.add('capture_error', source='task_api', reason='invalid payload')

    def traffic_record(msg, name):
        data = json.loads(json.dumps(message_to_ordereddict(msg), default=list))
        fields = {'data': data} if name.startswith('Itinerary') else data
        rec.add('traffic', source='rmf', type=name, **fields)

    def action_status(msg, robot, action):
        for goal in msg.status_list:
            rec.add('action_status', source='ros_action', robot=robot, action=action,
                    uuid=bytes(goal.goal_info.goal_id.uuid).hex(), status=goal.status,
                    accepted_stamp_ns=stamp(goal.goal_info.stamp))

    def drain():
        while True:
            try:
                ns, update = inbox.get_nowait()
            except Empty:
                return
            try:
                kind, data = update['type'], update['data']
                if kind == 'fleet_state_update' and data['name'] == config['fleet']:
                    for robot, entry in data['robots'].items():
                        if robot not in config['robots']:
                            continue
                        loc = entry.get('location') or {}
                        if loc.get('map') and all(type(loc.get(k)) in (int, float) for k in ('x', 'y')):
                            rec.add('fleet', ns, source='websocket', robot=robot, status=entry['status'],
                                    map=loc['map'], stamp=entry['unix_millis_time'], task_id=entry.get('task_id'),
                                    xy=[loc['x'], loc['y']], commission=entry.get('commission') or {})
                elif kind == 'task_state_update':
                    assignment = data.get('assigned_to') or {}
                    rec.add('task', ns, source='websocket', booking=data['booking']['id'],
                            status=data['status'], robot=assignment.get('name'))
            except (AttributeError, KeyError, TypeError, ValueError):
                rec.add('capture_error', source='websocket', reason='invalid fleet/task record')

    with ExitStack() as cleanup:
        rclpy.init(args=[])
        cleanup.callback(rclpy.try_shutdown)
        node = rclpy.create_node('a04_l2_validation_recorder')
        cleanup.callback(node.destroy_node)
        states = {robot: attach(node, robot, require_odom=True) for robot in config['robots']}
        moves = {}
        for robot in states:
            moves[robot] = ActionClient(node, MoveTo, f'/{robot}/move_to')
            for name in ('move_to', 'navigate_to_pose', 'l2_follow_path_fake', 'follow_path'):
                action = f'/{robot}/{name}'
                node.create_subscription(GoalStatusArray, action + '/_action/status',
                                         lambda msg, r=robot, a=action: action_status(msg, r, a), qos)
            def command(msg, rid=robot):
                try:
                    data = json.loads(msg.data)
                    if data['version'] != 1 or data['robot'] != rid or not UUID.fullmatch(data['goal_uuid']):
                        raise ValueError('invalid command identity')
                    rec.add('l2_command', source='adapter_wire', command=data)
                except (KeyError, ValueError, TypeError):
                    rec.add('capture_error', source='adapter_wire', reason=f'invalid command for {rid}')
            node.create_subscription(String, f'/{robot}/l2_command', command, 50)
        node.create_subscription(traffic.ScheduleIdentity, '/rmf_traffic/schedule_startup',
                                 lambda m: rec.add('schedule_identity', source='schedule', uuid=m.node_uuid), qos)
        def contact(msg):
            try:
                data = json.loads(msg.data)
                if data.get('run_id') != rec.run_id:
                    return
                pair = data['robots']
                if (len(pair) != 2 or len(set(pair)) != 2 or not set(pair) <= set(states)
                        or type(data['collision']) is not bool or data['clock'] not in ('sim', 'wall')
                        or type(data['stamp_ns']) is not int or not data['sensor']):
                    raise ValueError('invalid contact observation')
                rec.add('physical_contact', source='contact_monitor', robots=pair, collision=data['collision'],
                        clock=data['clock'], stamp_ns=data['stamp_ns'], sensor=data['sensor'])
            except (TypeError, ValueError, KeyError):
                rec.add('capture_error', source='contact_monitor', reason='invalid contact observation')
        node.create_subscription(String, '/l2_validation/contacts', contact, 100)
        node.create_subscription(Log, '/rosout', logs, 100)
        node.create_subscription(String, '/l2_validation/reservations', controller, 100)
        # Volatile request streams avoid replaying a previous controller history.
        node.create_subscription(ApiRequest, '/task_api_requests', lambda m: api(m, False), 100)
        node.create_subscription(ApiResponse, '/task_api_responses', lambda m: api(m, True), 100)
        for topic, cls in TRAFFIC.items():
            node.create_subscription(getattr(traffic, cls), f'/rmf_traffic/{topic}',
                                     lambda msg, name=cls: traffic_record(msg, name), 100)

        listener = cleanup.enter_context(socket.socket())
        listener.bind(('127.0.0.1', port))
        server = uvicorn.Server(uvicorn.Config(websocket, interface='asgi3', ws='wsproto', lifespan='off'))
        thread = Thread(target=server.run, kwargs={'sockets': [listener]}, daemon=True)
        thread.start()

        def stop():
            if not thread.is_alive():
                return
            server.should_exit = True
            thread.join(5)
            if thread.is_alive():
                raise RuntimeError('WebSocket listener did not stop')

        cleanup.callback(stop)
        expires = time.monotonic() + seconds
        while not server.started:
            if not thread.is_alive() or time.monotonic() >= expires:
                raise RuntimeError('WebSocket listener did not start')
            time.sleep(0.01)
        uri = f'ws://127.0.0.1:{listener.getsockname()[1]}{token}'
        (rec.directory / 'server_uri.txt').write_text(uri + '\n')
        print(uri, flush=True)
        next_tick = 0
        last_clock = None
        last_stamps = {}
        next_preflight = 0
        first_dispatch_seen = False
        while time.monotonic() < expires and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            drain()
            if time.monotonic() >= next_tick:
                next_tick = time.monotonic() + 0.05
                sample_control_db()
                clock_count = node.count_publishers('/clock')
                ns = time.time_ns()
                clock = next(iter(states.values())).clock
                if clock is not None and last_clock is not None and clock < last_clock:
                    rec.add('capture_error', ns, source='clock', reason='clock reset')
                last_clock = clock
                for robot, state in states.items():
                    reason = state.stale_reason() or ('' if clock_count == 1 else 'clock_publisher_count')
                    if not reason and not all(map(math.isfinite, (*state.pose, *state.speed))):
                        reason = 'nonfinite_pose_or_odom'
                    measurements = {}
                    stamps = (state.stamp, state.odom_stamp)
                    last = last_stamps.get(robot)
                    if not reason and last and (stamps[0] <= last[0] or stamps[1] <= last[1]):
                        continue
                    last_stamps[robot] = stamps if not reason else None
                    if not reason:
                        x, y, yaw = state.pose
                        measurements.update(xy=[x, y], yaw=yaw, linear=state.speed[0], angular=state.speed[1],
                                            tf_ns=round(state.stamp * 1e9), odom_ns=round(state.odom_stamp * 1e9))
                    rec.add('pose', ns, source='tf_odom', robot=robot, valid=not reason, reason=reason, frame='map',
                            move_to=moves[robot].server_is_ready(), **measurements)
            if not first_dispatch_seen and time.monotonic() >= next_preflight:
                next_preflight = time.monotonic() + 0.5
                result = evaluate(*read(rec.directory))
                status = result['gates']['preflight']
                first_dispatch_seen = bool(result['actions'])
                if first_dispatch_seen or result['errors']:
                    status = 'UNVERIFIED'
                ready = dict(run_id=rec.run_id, observed_ns=time.time_ns(), verdict=status, robots=result['robots'])
                pending = rec.directory / '.preflight.tmp'
                pending.write_text(json.dumps(ready) + '\n')
                pending.replace(rec.directory / 'preflight.json')
        if not rclpy.ok():
            raise RuntimeError('ROS shutdown before recording completed')
        stop()
        drain()
        rec.add('capture_complete', source='recorder')


def guard(directory):
    expected = {'ROS_DOMAIN_ID': '164', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
                'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp', 'CUDA_VISIBLE_DEVICES': ''}
    if any(os.environ.get(k) != v for k, v in expected.items()):
        raise ValueError('source the isolated L2 env.sh before recording')
    if os.environ.get('ROS_STATIC_PEERS') or os.environ.get('ROS_LOCALHOST_ONLY'):
        raise ValueError('unexpected discovery overrides')
    ros_home = os.environ.get('ROS_HOME')
    if not ros_home or Path(ros_home).resolve() != Path(str(directory) + '.ros') or not Path(ros_home).is_dir():
        raise ValueError('ROS_HOME must be the dedicated sibling RUN_DIR.ros')
    profile = Path(__file__).resolve().parents[2] / 'config' / 'fastdds_loopback.xml'
    if os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE') != str(profile):
        raise ValueError('missing loopback transport profile')

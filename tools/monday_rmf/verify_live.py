"""Exercise partitioned CPU Fake MoveTo and durable Direct request permits through Jazzy RMF."""
import json
import math
import os
import re
import signal
import sqlite3
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from repair_interfaces.msg import SystemStatus
from repair_interfaces.srv import Summon
from rmf_task_msgs.msg import ApiRequest, ApiResponse
from std_msgs.msg import String

OUT = Path(sys.argv[1])
DB = OUT / 'control.db'
ROOT = Path(__file__).resolve().parent
BOUNDS = {'robot1': [-15.8, -10.6, -15.2, -7.4], 'robot2': [-12.8, -10.6, -12.2, -7.4]}
PLACES = {'charge_A': (-15.5, -7.7), 'charge_B': (-12.5, -7.7),
          'charge_C': (-15.5, -10.3), 'charge_D': (-12.5, -10.3)}
procs = []
rclpy.init()
node = rclpy.create_node('monday_rmf_verifier')
qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
poses, active, robots, tasks, requests = {}, {}, {}, {}, {}
goals = set()
responses = {}
overlap = []


def launch(log, *cmd):
    with (OUT / log).open('w') as stream:
        proc = subprocess.Popen(cmd, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
    procs.append(proc)
    return proc


def stop(proc, sig):
    if proc.poll() is None:
        os.killpg(proc.pid, sig)
        try:
            proc.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=5)


def status(rid, msg):
    active[rid] = any(s.status in (1, 2, 3) for s in msg.status_list)
    goals.update((rid, bytes(s.goal_info.goal_id.uuid).hex()) for s in msg.status_list)
    if all(active.get(robot) for robot in BOUNDS):
        overlap.append(time.monotonic())


for rid in BOUNDS:
    node.create_subscription(GoalStatusArray, f'/{rid}/move_to/_action/status',
                             lambda msg, robot=rid: status(robot, msg), qos)
    node.create_subscription(PoseWithCovarianceStamped, f'/{rid}/amcl_pose',
                             lambda msg, robot=rid: poses.update({
                                 robot: (msg.pose.pose.position.x, msg.pose.pose.position.y)}), 10)
node.create_subscription(SystemStatus, '/control/status',
                         lambda msg: robots.update({r.robot_id: r for r in msg.robots}), 10)
node.create_subscription(String, '/repair_rmf/task_states',
                         lambda msg: tasks.update({(d := json.loads(msg.data))['booking']['id']: d['status']}), qos)
node.create_subscription(ApiRequest, '/task_api_requests',
                         lambda msg: requests.setdefault(msg.request_id, msg.json_msg), qos)
node.create_subscription(ApiResponse, '/task_api_responses',
                         lambda msg: responses.setdefault(msg.request_id, []).append(json.loads(msg.json_msg)), qos)
summon = node.create_client(Summon, '/robot/summon')


def wait(predicate, description, timeout=35):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return
    raise TimeoutError(description)


def send(robot, place):
    future = summon.call_async(Summon.Request(robot_id=robot, location=place))
    wait(future.done, 'summon receipt')
    assert future.result().accepted, future.result().message


def at(robot, place):
    return robot in poses and math.dist(poses[robot], PLACES[place]) < 0.03 and not active.get(robot)


def core(tag):
    scheduler = launch(f'schedule-{tag}.log', 'ros2', 'run', 'rmf_traffic_ros2', 'rmf_traffic_schedule')
    relay = launch(f'relay-{tag}.log', 'ros2', 'run', 'repair_rmf', 'task_state_relay')
    log = f'adapter-{tag}.log'
    adapter = launch(log, 'ros2', 'run', 'repair_rmf', 'adapter', '--ros-args',
                     '-p', f'graph_file:={ROOT}/fake2.graph.yaml', '-p', f'fleet_file:={ROOT}/fake2.fleet.yaml',
                     '-p', 'server_uri:=ws://127.0.0.1:7878/_internal', '-p', f'ownership_db:={DB}',
                     '-p', 'require_move_permit:=true', '-p', 'allow_concurrent_motion:=true',
                     '-p', 'goal_timeout_sec:=30.0', '-p', 'robots:=robot1,robot2')
    wait(lambda: all(f'DIRECT_TASKS enabled robot={r}' in (OUT / log).read_text() for r in BOUNDS),
         f'{tag} adapter enrollment')
    return (adapter, relay, scheduler), log


def row(destination):
    with sqlite3.connect(f'{DB.as_uri()}?mode=ro', uri=True) as conn:
        return conn.execute(
            'SELECT r.wire_request_id,r.released_at,p.consumed_at FROM rmf_requests r '
            'JOIN rmf_execution_grants p USING(wire_request_id) WHERE r.destination=? ORDER BY r.rowid DESC',
            (destination,)).fetchone()


def replay(stage, wire, payload, log, reason, require_adapter):
    before = set(goals)
    text = (OUT / log).read_text()
    refusals = text.count(f'REFUSED task={wire} robot=robot1 {reason}')
    navigations = text.count('NAVIGATE task=')
    start_pose = poses['robot1']
    api = node.create_publisher(ApiRequest, '/task_api_requests', qos)
    def refused():
        return (OUT / log).read_text().count(f'REFUSED task={wire} robot=robot1 {reason}') > refusals

    try:
        wait(lambda: api.get_subscription_count() > 1, 'Direct API subscription')
        before_responses = len(responses.get(wire, []))
        started = time.monotonic()
        api.publish(ApiRequest(request_id=wire, json_msg=payload))
        settled = started + 6
        wait(lambda: time.monotonic() >= settled, 'observe replay')
        observed_responses = responses.get(wire, [])[before_responses:]
        assert refused() or (not require_adapter and observed_responses), (stage, observed_responses)
    finally:
        node.destroy_publisher(api)
    count = len(goals - before)
    displacement = math.dist(poses['robot1'], start_pose)
    assert count == 0 and displacement < 0.03 and (OUT / log).read_text().count('NAVIGATE task=') == navigations
    print(json.dumps(dict(stage=stage, new_goal_uuids=count, displacement_m=displacement,
                          elapsed_wall_s=time.monotonic() - started, adapter_refusal=refused(),
                          responses=observed_responses)), flush=True)


def overlap_from_log(log, wires):
    text = (OUT / log).read_text()
    def stamp(event, wire):
        match = re.search(rf'\[(\d+\.\d+)\].* {event} task={re.escape(wire)} ', text)
        assert match, (event, wire)
        return float(match[1])

    return min(stamp('ACTION_RESULT', wire) for wire in wires) - max(
        stamp('GOAL_ACCEPTED', wire) for wire in wires)


try:
    launch('robots.log', 'ros2', 'launch', 'repair_bringup', 'pc_a.launch.py',
           'use_fake:=true', 'robots:=robot1,robot2')
    ctl = launch('control.log', 'ros2', 'launch', 'repair_bringup', 'pc_b.launch.py',
                 'gui:=false', 'robots:=robot1,robot2', 'move_backend:=rmf', f'db_path:={DB}',
                 'rmf_transit_mode:=partitioned_fake', f'rmf_fake_partitions:={json.dumps(BOUNDS)}')
    children, log = core('first')
    wait(lambda: summon.service_is_ready() and all(
        r in robots and robots[r].state != robots[r].OFFLINE and r in poses for r in BOUNDS), 'control ready')
    send('robot1', 'charge_C')
    send('robot2', 'charge_D')
    wait(lambda: overlap, 'two active goals in disjoint partitions')
    wait(lambda: at('robot1', 'charge_C') and at('robot2', 'charge_D')
         and row('charge_C')[1] is not None and row('charge_D')[1] is not None, 'both arrive and release')
    duration = overlap_from_log(log, [row('charge_C')[0], row('charge_D')[0]])
    assert duration > 0.5
    print(json.dumps(dict(stage='concurrent', overlap_status_samples=len(overlap),
                          action_overlap_wall_s=duration, poses=poses)), flush=True)

    send('robot1', 'charge_A')
    wait(lambda: active.get('robot1') and row('charge_A') and row('charge_A')[2] is not None,
         'original move permit consumed')
    wire, released, consumed = row('charge_A')
    assert released is None
    wait(lambda: wire in requests, 'captured original Direct')
    stop(ctl, signal.SIGKILL)
    wait(lambda: math.dist(poses['robot1'], PLACES['charge_C']) > 0.5, 'move away from both endpoints')
    enrollment = 'DIRECT_TASKS enabled robot=robot1'
    enrollments = (OUT / log).read_text().count(enrollment)
    cancel = node.create_publisher(ApiRequest, '/task_api_requests', qos)
    wait(lambda: cancel.get_subscription_count() > 1, 'cancel API subscription')
    cancel.publish(ApiRequest(request_id=f'cancel-{wire}',
                              json_msg=json.dumps({'type': 'cancel_task_request', 'task_id': wire})))
    wait(lambda: not active.get('robot1') and tasks.get(wire) == 'canceled',
         'original canceled without releasing its ledger row')
    node.destroy_publisher(cancel)
    assert math.dist(poses['robot1'], PLACES['charge_A']) > 0.2
    assert row('charge_A') == (wire, None, consumed)
    wait(lambda: (OUT / log).read_text().count(enrollment) > enrollments,
         'robot re-commissioned after original stop')
    replay('same_adapter_open_wire', wire, requests[wire], log, 'no_unused_move_permit', True)
    altered = json.loads(requests[wire])
    activity = altered['request']['description']['phases'][0]['activity']
    activity['description']['one_of'][0]['waypoint'] = 'charge_C'
    replay('same_adapter_changed_body', wire, json.dumps(altered), log, 'no_unused_move_permit', False)
    for child in children:
        stop(child, signal.SIGKILL)
    _, log = core('restarted')
    replay('restarted_adapter_open_wire', wire, requests[wire], log, 'not_owned_by_control', True)
    assert row('charge_A') == (wire, None, consumed)
finally:
    for child in reversed(procs):
        stop(child, signal.SIGINT)
    node.destroy_node()
    rclpy.try_shutdown()

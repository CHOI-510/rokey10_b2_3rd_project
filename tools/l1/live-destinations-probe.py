import asyncio
import json
import math
import sys
import time
import urllib.request
from pathlib import Path

import rclpy
import websockets
from repair_bringup.l1_preflight import Preflight
from repair_common.rmf_graph import load
from repair_interfaces.msg import SystemStatus
from repair_interfaces.srv import Summon
from std_srvs.srv import SetBool

run = Path(sys.argv[1])
cfg = load(run / 'common/locations.yaml')
locations = cfg['locations']
allowed = set(json.loads((run/'graph/manifest.json').read_text())['live_allowlist'])
rclpy.init()
node = rclpy.create_node('l1_destination_probe')
checks = Preflight(node, 'robot1', True, load(run/'common/rmf_policy.yaml'))
robot = None
started = time.monotonic()


def update(msg):
    global robot
    robot = next((item for item in msg.robots if item.robot_id == 'robot1'), None)


node.create_subscription(SystemStatus, '/control/status', update, 10)


def record(place, result, **details):
    print(json.dumps(dict(place=place, result=result, wall_s=time.monotonic()-started,
                          pose_m_m_rad=checks.tf.get(), **details)), flush=True)


def wait(condition, seconds):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.05)
        if condition():
            return True
    return False


def call(client, request):
    future = client.call_async(request)
    if not wait(future.done, 10):
        raise TimeoutError(client.srv_name)
    return future.result()


async def tablet(place):
    async with websockets.connect('ws://127.0.0.1:19090', open_timeout=4) as ws:
        await ws.send(json.dumps({'op':'call_service', 'service':'/robot/summon', 'id':place,
                                  'args': {'robot_id':'robot1', 'location':place}}))
        while True:
            msg = json.loads(await ws.recv())
            if msg.get('op') == 'service_response' and msg.get('id') == place:
                if not msg.get('result'):
                    raise RuntimeError(msg)
                return msg['values']


def stationary():
    since, origin = None, None
    def settled():
        nonlocal since, origin
        pose = checks.tf.get()
        if checks.active or pose is None or checks.tf.moving():
            since, origin = None, None
            return False
        if since is None:
            since, origin = time.monotonic(), pose
        return time.monotonic() - since >= 1.5 and math.dist(origin[:2],pose[:2]) < .03
    return wait(settled, 20)


try:
    checks.wait(True, run/'infrastructure.log', lambda: None, 20)
    assert stationary()
    with urllib.request.urlopen('http://127.0.0.1:18080/config.json', timeout=8) as response:
        assert json.load(response)['locations']['locations'] == locations
    for place in sorted(locations.keys() - allowed):
        answer = call(checks.summon, Summon.Request(robot_id='robot1', location=place))
        if answer.accepted:
            raise RuntimeError(f'unsafe waypoint accepted: {place}')
        record(place, 'BLOCKED', message=answer.message)
    remaining = allowed - {'charge_A'}
    failures = 0
    for index in range(len(remaining)):
        pose = checks.tf.get()
        if pose is None:
            raise RuntimeError('pose unavailable before request')
        def distance(name):
            return math.dist(pose[:2], (locations[name]['x'], locations[name]['y']))
        place = min(remaining, key=lambda name: (distance(name), name))
        remaining.remove(place)
        channel = 'tablet_rosbridge' if index % 2 == 0 else 'control_ros_service'
        start = time.monotonic()
        if channel == 'tablet_rosbridge':
            answer = asyncio.run(asyncio.wait_for(tablet(place), 10))
        else:
            answer = call(checks.summon, Summon.Request(robot_id='robot1', location=place))
            answer = {'accepted':answer.accepted, 'message':answer.message}
        if not answer['accepted']:
            record(place, 'FAIL', channel=channel, message=answer['message'])
            failures += 1
            continue
        wait(lambda: checks.active or (robot is not None and robot.state == robot.MOVING), 10)
        complete = wait(lambda: robot is not None and not checks.active and
                        (robot.state == robot.FAILED or (robot.location == place and
                         robot.state in (robot.CHARGING, robot.WAITING))), 200)
        if not complete:
            call(checks.estop, SetBool.Request(data=True))
        stopped = stationary()
        actual = checks.tf.get()
        target = locations[place]
        error_m = math.dist(actual[:2], (target['x'],target['y'])) if actual else None
        error_yaw = abs(math.remainder(actual[2]-target['yaw'], math.tau)) if actual else None
        passed = (complete and stopped and robot.location == place and robot.state != robot.FAILED
                  and error_m is not None and error_m < .15 and error_yaw < .15)
        record(place, 'PASS' if passed else 'FAIL', channel=channel, complete=complete,
               stationary=stopped, robot_location=robot.location if robot else None,
               robot_state=robot.state if robot else None, error_m=error_m, error_yaw_rad=error_yaw,
               elapsed_wall_s=time.monotonic()-start)
        failures += not passed
        if not complete or not stopped:
            call(checks.estop, SetBool.Request(data=True))
            for untested in sorted(remaining):
                record(untested, 'NOT TESTED', message='previous goal did not finish safely')
            break
    sys.exit(bool(failures))
finally:
    node.destroy_node()
    rclpy.try_shutdown()

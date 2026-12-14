import json
import math
import sys
import time
from pathlib import Path
import rclpy
from repair_bringup.l1_preflight import Preflight
from repair_common.rmf_graph import load
from repair_interfaces.msg import SystemStatus
from repair_interfaces.srv import Summon
from std_srvs.srv import SetBool

run = Path(sys.argv[1])
locations = load(run / 'common/locations.yaml')['locations']
rclpy.init()
node = rclpy.create_node('l1_live_probe')
checks = Preflight(node, 'robot1', True, load(run / 'common/rmf_policy.yaml'))
status = None

def update(msg):
    global status
    status = msg

node.create_subscription(SystemStatus, '/control/status', update, 10)
start = time.monotonic()

def record(case, **details):
    print(json.dumps(dict(case=case, wall_s=time.monotonic()-start,
                          pose_m_m_rad=checks.tf.get(), active=checks.active, **details)), flush=True)

def wait(condition, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
        if condition():
            return True
    return False

def call(client, request):
    future = client.call_async(request)
    if not wait(future.done, 10):
        raise TimeoutError(client.srv_name)
    return future.result()

def stationary(seconds=1.5):
    since = None
    origin = None
    def condition():
        nonlocal since, origin
        pose = checks.tf.get()
        if checks.active or not pose or checks.tf.moving():
            since = origin = None
            return False
        if since is None:
            since, origin = time.monotonic(), pose
        return time.monotonic()-since >= seconds and math.dist(pose[:2], origin[:2]) < .03
    return wait(condition, 20)

def summon(place):
    answer = call(checks.summon, Summon.Request(robot_id='robot1', location=place))
    record('summon', place=place, accepted=answer.accepted, message=answer.message)
    return answer.accepted

def drive(place):
    if not summon(place):
        return False
    wait(lambda: checks.active or (status and status.robots[0].state == 1), 10)
    wanted = locations[place]
    def finished():
        if not status or checks.active or checks.tf.get() is None:
            return False
        robot = status.robots[0]
        return robot.state == robot.FAILED or (robot.location == place and robot.state in (robot.CHARGING, robot.WAITING))
    if not wait(finished, 220):
        call(checks.estop, SetBool.Request(data=True))
        record('timeout', place=place, stationary=stationary())
        raise TimeoutError(place)
    stopped = stationary()
    pose = checks.tf.get()
    robot = status.robots[0]
    ok = bool(stopped and pose and robot.location == place and robot.state != robot.FAILED
              and math.dist(pose[:2], (wanted['x'], wanted['y'])) < .15
              and abs(math.remainder(pose[2]-wanted['yaw'], math.tau)) < .15)
    record('arrival', place=place, passed=ok, state=robot.state, stationary=stopped)
    if not stopped:
        call(checks.estop, SetBool.Request(data=True))
        raise RuntimeError('stop unconfirmed')
    return ok

try:
    checks.wait(True, run / 'infrastructure.log', lambda: None, seconds=15)
    if not stationary():
        raise RuntimeError('initial stop unconfirmed')
    origin = checks.tf.get()
    home = locations['charge_A']
    assert math.dist(origin[:2], (home['x'], home['y'])) < .15, 'Start robot1 at Common charge_A'
    assert summon('charge_B')
    assert wait(lambda: checks.active and checks.tf.get() is not None
                and math.dist(origin[:2], checks.tf.get()[:2]) > .1, 70)
    assert call(checks.estop, SetBool.Request(data=True)).success
    assert stationary()
    held = checks.tf.get()
    assert wait(lambda: any('이동 예약 해제' in entry.message for entry in status.events), 15)
    record('cancel_stop_release', passed=True)
    assert call(checks.estop, SetBool.Request(data=False)).success
    assert not wait(lambda: checks.active or checks.tf.moving(), 3)
    assert stationary()
    record('no_resume', drift_m=math.dist(held[:2], checks.tf.get()[:2]))
    assert drive('charge_A')
finally:
    node.destroy_node()
    rclpy.try_shutdown()
